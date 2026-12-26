use anyhow::{Result, ensure};
use flight::hil::{Loop, Reply, Sample};
use mavlink::peek_reader::PeekReader;
use mavlink::{MavHeader, common::*};
use std::{
    env,
    ffi::CString,
    sync::{Arc, mpsc},
    thread,
    time::{Duration, Instant},
};
use std::{
    io::{Read, Write},
    os::unix::net::UnixStream,
};
fn node_socket() -> Result<Option<UnixStream>> {
    let Some(path) = env::var_os("RON_PX4_SOCKET") else {
        return Ok(None);
    };
    let s = UnixStream::connect(path)?;
    s.set_read_timeout(Some(Duration::from_millis(100)))?;
    s.set_write_timeout(Some(Duration::from_millis(12)))?;
    Ok(Some(s))
}
enum Transport {
    Serial(Link),
    Node(UnixStream),
}
mod benchmark;
mod scenarios;
mod scheduling;
mod view;
unsafe extern "C" {
    fn load_plant(path: *const std::ffi::c_char) -> i32;
    fn reset_plant(lean: f64);
    fn cg_offset() -> f64;
    fn measure(v: *mut f64);
    fn advance(r: f64, l: f64, reach: f64, push: f64);
    fn scene(v: *mut f64);
}
type Link = Box<dyn serialport::SerialPort>;

#[derive(Clone, Copy)]
struct Arrival {
    profile: [i64; 5],
    reply: Reply,
    at: Instant,
    background: Option<(Instant, u32)>,
}

fn hil_baud(value: Option<&str>) -> Result<u32> {
    match value {
        Some("921600") => Ok(921600),
        Some("1500000") => Ok(1500000),
        None | Some("2000000") => Ok(2000000),
        _ => anyhow::bail!("unsupported RON_HIL_BAUD"),
    }
}

fn process_cpu() -> std::io::Result<Duration> {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: clock_gettime writes one timespec to the provided storage.
    if unsafe { libc::clock_gettime(libc::CLOCK_PROCESS_CPUTIME_ID, &mut ts) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(Duration::new(ts.tv_sec as u64, ts.tv_nsec as u32))
}

struct Board {
    loads: mpsc::Receiver<u16>,
    quiet: bool,
    timed: bool,
    link: Transport,
    seq: u8,
    rx: mpsc::Receiver<Arrival>,
}
impl Board {
    fn open(timed: bool, policy: scheduling::Scheduling) -> Result<Self> {
        if let Some(socket) = node_socket()? {
            ensure!(
                !timed && env::var("RON_HIL_QUIET").as_deref() != Ok("1"),
                "node transport supports standard simulation records only"
            );
            let (_, loads) = mpsc::sync_channel(1);
            let (tx, rx) = mpsc::sync_channel(8);
            let mut reader = socket.try_clone()?;
            reader.set_read_timeout(None)?;
            thread::Builder::new()
                .name("node-rx".into())
                .spawn(move || {
                    let mut bytes = [0u8; 40];
                    while reader.read_exact(&mut bytes).is_ok() && bytes.starts_with(b"RHO1") {
                        // Same all-scalar ABI as the serial path.
                        let reply = unsafe { bytes.as_ptr().cast::<Reply>().read_unaligned() };
                        if tx
                            .try_send(Arrival {
                                reply,
                                at: Instant::now(),
                                profile: [0; 5],
                                background: None,
                            })
                            .is_err()
                        {
                            break;
                        }
                    }
                })?;
            return Ok(Self {
                link: Transport::Node(socket),
                loads,
                rx,
                seq: 0,
                timed: false,
                quiet: false,
            });
        }
        let setting = env::var_os("RON_HIL_BAUD");
        let baud = hil_baud(setting.as_ref().map(|v| v.to_str().unwrap_or("")))?;
        let mut link = serialport::new("/dev/ttyTHS3", baud)
            .flow_control(serialport::FlowControl::None)
            .timeout(Duration::from_millis(20))
            .open()?;
        ensure!(link.baud_rate()? == baud, "serial rate readback mismatch");
        let (load_tx, loads) = mpsc::sync_channel(64);
        // Block only the reader. Keep writes fail-fast if the UART queue is full.
        let reader = link.try_clone()?;
        link.set_timeout(Duration::ZERO)?;
        let (tx, rx) = mpsc::sync_channel(8);
        let (ready, started) = mpsc::sync_channel(1);
        thread::Builder::new()
            .name("hil-rx".into())
            .spawn(move || {
                let setup = policy.apply(true);
                let failed = setup.is_err();
                if ready.send(setup).is_err() || failed {
                    return;
                }
                let mut background = None;
                let mut read = PeekReader::new(std::io::BufReader::new(reader));
                loop {
                    let (h, msg) = match mavlink::read_v2_msg::<MavMessage, _>(&mut read) {
                        Ok(v) => v,
                        Err(mavlink::error::MessageReadError::Io(e))
                            if !matches!(
                                e.kind(),
                                std::io::ErrorKind::TimedOut
                                    | std::io::ErrorKind::Interrupted
                                    | std::io::ErrorKind::WouldBlock
                            ) =>
                        {
                            break;
                        }
                        Err(_) => continue,
                    };
                    if !matches!(&msg, MavMessage::TUNNEL(_)) {
                        background = Some((Instant::now(), mavlink::Message::message_id(&msg)));
                    }
                    if h.system_id != 1 || h.component_id != 1 {
                        continue;
                    }
                    if let MavMessage::SYS_STATUS(status) = &msg
                        && status.load <= 1000
                    {
                        let _ = load_tx.try_send(status.load);
                    }
                    if let MavMessage::TUNNEL(t) = msg {
                        if t.target_system != 254
                            || t.target_component != 191
                            || t.payload_length != if timed { 60 } else { 40 }
                            || &t.payload[..4] != b"RHO1"
                            || t.payload_type
                                != MavTunnelPayloadType::MAV_TUNNEL_PAYLOAD_TYPE_UNKNOWN
                        {
                            continue;
                        }
                        // Reply has only floats, integers and bytes, no padding or invalid bit patterns.
                        let r = unsafe { t.payload.as_ptr().cast::<Reply>().read_unaligned() };
                        if tx
                            .try_send(Arrival {
                                reply: r,
                                at: Instant::now(),
                                profile: decode_timing(&t.payload[40..t.payload_length as usize]),
                                background,
                            })
                            .is_err()
                        {
                            break;
                        }
                    }
                }
            })?;
        started.recv_timeout(Duration::from_secs(2))??;
        Ok(Self {
            loads,
            link: Transport::Serial(link),
            rx,
            seq: 0,
            timed,
            quiet: env::var("RON_HIL_QUIET").as_deref() == Ok("1"),
        })
    }
    fn send(&mut self, s: &Sample) -> Result<()> {
        let t = request_packet(s, self.timed, self.quiet);
        let link = match &mut self.link {
            Transport::Node(s) => {
                s.write_all(&t.payload[..52])?;
                return Ok(());
            }
            Transport::Serial(link) => link,
        };
        mavlink::write_v2_msg(
            link,
            MavHeader {
                system_id: 254,
                component_id: 191,
                sequence: self.seq,
            },
            &MavMessage::TUNNEL(t),
        )?;
        self.seq = self.seq.wrapping_add(1);
        Ok(())
    }
}
fn request_packet(s: &Sample, timed: bool, quiet: bool) -> TUNNEL_DATA {
    let mut t = TUNNEL_DATA {
        target_system: 1,
        target_component: 1,
        payload_length: 52,
        ..Default::default()
    };
    // Sample's all-scalar 52-byte layout is checked by the controller.
    unsafe {
        std::ptr::copy_nonoverlapping(
            std::ptr::from_ref(s).cast::<u8>(),
            t.payload.as_mut_ptr(),
            52,
        )
    };
    if quiet {
        t.payload[..4].copy_from_slice(b"RHQ1");
    }
    if timed {
        t.payload[52] = 1;
        t.payload_length = 53;
    }
    t
}

fn main() -> Result<()> {
    if env::args().nth(1).as_deref() == Some("virtual-px4") {
        return scenarios::virtual_px4();
    }
    if env::args().nth(1).as_deref() == Some("core") {
        return scenarios::core();
    }
    let args: Vec<_> = env::args().skip(1).collect();
    if matches!(
        args.first().map(String::as_str),
        Some("suite" | "hil-suite" | "hil-odom")
    ) {
        return scenarios::run(&args);
    }
    let (mode, mut bench) = match args.as_slice() {
        [mode] if matches!(mode.as_str(), "local" | "hil" | "check") => (mode.as_str(), None),
        [mode, n] if mode == "hil-bench" => ("hil", Some(benchmark::Benchmark::new(n.parse()?)?)),
        _ => anyhow::bail!("choose check, local, hil or hil-bench CYCLES"),
    };
    let path = CString::new(env::var("RON_MODEL")?)?;
    ensure!(unsafe { load_plant(path.as_ptr()) } != 0, "wrong Ron model");
    let policy = if mode == "hil" {
        scheduling::Scheduling::from_env()?
    } else {
        Default::default()
    };
    ensure!(
        bench.is_none() || env::var_os("RON_PX4_SOCKET").is_none(),
        "raw profiling requires the direct serial client"
    );
    let mut board = if mode == "hil" {
        Some(Board::open(
            env::var("RON_HIL_TIMING").as_deref() == Ok("1"),
            policy,
        )?)
    } else {
        None
    };
    let viewer = if mode == "check" {
        None
    } else {
        Some(view::start()?)
    };
    // Spawn viewer threads before changing the main thread's scheduler.
    if mode == "hil" {
        policy.apply(false)?;
    }
    let mut episode = 0;
    loop {
        let scenario = [
            "balance",
            "push",
            "reach",
            "reach + CG",
            "feedback loss",
            "tip",
        ][episode % 6];
        let mut controller = Loop::default();
        unsafe { reset_plant(0.025) };
        let mut applied = Reply::default();
        let mut peak = 0f64;
        let mut late = 0;
        let mut worst = 0u128;
        let mut trip = 0;
        let mut replies = 0;
        let mut missed = 0;
        let mut max_response = 0u128;
        let mut requests = Vec::with_capacity(2000);
        let mut trace = Vec::with_capacity(2000);
        let mut timing = Vec::with_capacity(2000);
        let mut v = [0.; 9];
        let cpu_start = process_cpu()?;
        let start = Instant::now();
        for n in 0..2000u32 {
            unsafe { measure(v.as_mut_ptr()) };
            ensure!(
                v.iter().all(|x| x.is_finite()) && (v[7] - n as f64 * 0.004).abs() < 0.00001,
                "unstable simulation"
            );
            if trip == 0 {
                peak = peak.max(v[0].abs())
            }
            let s = Sample {
                magic: *b"RHI1",
                seq: n,
                lean: v[0] as f32,
                rate: v[1] as f32,
                roll: v[2] as f32,
                roll_rate: v[3] as f32,
                yaw_rate: v[4] as f32,
                right: v[5] as f32,
                left: v[6] as f32,
                cg: if scenario == "reach + CG" {
                    unsafe { cg_offset() }.clamp(-0.1, 0.1) as f32
                } else {
                    0.
                },
                inhibit: u32::from(scenario == "feedback loss" && n == 650),
                ..Default::default()
            };
            requests.push(Instant::now());
            if let Some(b) = &mut board {
                b.send(&s)?;
                let sent = requests[n as usize];
                timing.push((
                    sent.duration_since(start)
                        .as_micros()
                        .saturating_sub(4000 * n as u128),
                    sent.elapsed().as_micros(),
                ));
            }
            for sub in 0..4 {
                let k = 4 * n + sub;
                let deadline = start + Duration::from_millis((k + 1) as u64);
                let mut next = if board.is_none() && sub == 0 {
                    Some(controller.update(&s))
                } else {
                    None
                };
                loop {
                    let r = if let Some(b) = &board {
                        match b.rx.try_recv() {
                            Ok(Arrival {
                                reply: r,
                                profile,
                                at,
                                background,
                            }) => {
                                ensure!(
                                    r.seq == replies && r.seq <= n,
                                    "wrong HIL sequence {} expected {}",
                                    r.seq,
                                    replies
                                );
                                let elapsed =
                                    at.saturating_duration_since(requests[r.seq as usize]);
                                let us = elapsed.as_micros();
                                if let Some(budget) = bench.as_mut() {
                                    budget.record(
                                        elapsed,
                                        at.saturating_duration_since(
                                            start + Duration::from_millis(4 * u64::from(r.seq)),
                                        ),
                                    );
                                }
                                max_response = max_response.max(us);
                                if elapsed > Duration::from_millis(4) {
                                    missed += 1
                                }
                                trace.push((r, us, background, profile, k));
                                r
                            }
                            Err(mpsc::TryRecvError::Empty) => break,
                            Err(mpsc::TryRecvError::Disconnected) => {
                                anyhow::bail!("HIL connection lost")
                            }
                        }
                    } else if let Some(r) = next.take() {
                        r
                    } else {
                        break;
                    };
                    ensure!(
                        r.right.abs() <= 8.
                            && r.left.abs() <= 8.
                            && (r.trip == 0 || (r.right == 0. && r.left == 0.)),
                        "invalid simulation torque"
                    );
                    applied = r;
                    replies += 1;
                    trip = r.trip;
                }
                ensure!(
                    n + 1 - replies <= 3,
                    "missing HIL response at {n}, received {replies}"
                );
                let push = match scenario {
                    "push" if (2000..2060).contains(&k) => 3.,
                    "tip" if (2000..2180).contains(&k) => 65.,
                    _ => 0.,
                };
                let reach = if scenario.starts_with("reach") {
                    0.35 * (1.
                        - (((k as f64 - 2000.) / 4000.).clamp(0., 1.) * std::f64::consts::TAU)
                            .cos())
                } else {
                    0.
                };
                unsafe { advance(applied.right as f64, applied.left as f64, reach, push) };
                if viewer.is_some() {
                    thread::sleep(deadline.saturating_duration_since(Instant::now()));
                }
            }
            if let Some(tx) = &viewer {
                let lag = start
                    .elapsed()
                    .as_micros()
                    .saturating_sub((n as u128 + 1) * 4000);
                worst = worst.max(lag);
                if lag >= 1000 {
                    late += 1
                }
                ensure!(lag < 100_000, "real-time overrun");
                if n % 6 == 0 {
                    let mut g = [0.; 110];
                    unsafe { scene(g.as_mut_ptr()) };
                    let _ = tx.try_send(view::Frame {
                        g,
                        v,
                        r: applied,
                        late,
                        worst,
                        scenario,
                        hardware: board.is_some(),
                        rt: v[7] / start.elapsed().as_secs_f64(),
                    });
                }
            }
            if trip != 0 && n > 1100 {
                break;
            }
        }
        if let Some(b) = &board {
            while (replies as usize) < requests.len() {
                let Arrival {
                    reply: r,
                    profile,
                    at,
                    background,
                } = b.rx.recv_timeout(Duration::from_millis(12))?;
                ensure!(r.seq == replies, "last HIL packet out of sequence");
                let elapsed = at.saturating_duration_since(requests[r.seq as usize]);
                let us = elapsed.as_micros();
                if let Some(budget) = bench.as_mut() {
                    budget.record(
                        elapsed,
                        at.saturating_duration_since(
                            start + Duration::from_millis(4 * u64::from(r.seq)),
                        ),
                    );
                }
                if elapsed > Duration::from_millis(4) {
                    missed += 1
                }
                max_response = max_response.max(us);
                trace.push((r, us, background, profile, 4 * requests.len() as u32));
                replies += 1;
            }
            if let Some(budget) = bench.as_mut() {
                budget.episode(trace.iter().map(|row| row.4), 4 * requests.len() as u32);
            }
            let wall = start.elapsed().as_secs_f64();
            let cpu = process_cpu()?.saturating_sub(cpu_start).as_secs_f64();
            let mut count = 0u32;
            let mut load = 0u32;
            for v in b.loads.try_iter() {
                load += u32::from(v);
                count += 1;
            }
            eprintln!(
                "CPU jetson_core_pct={:.3} px4_permille_sum={load} px4_samples={count}",
                100. * cpu / wall
            );
            use std::io::Write;
            let mut csv = std::io::BufWriter::new(std::fs::File::create(format!(
                "target/hil-{}.csv",
                episode % 6
            ))?);
            writeln!(
                csv,
                "seq,rx_us,apply_ms,right_nm,left_nm,trip,warnings,p,d,v,turn,send_lag_us,write_us,background_id,background_gap_us,px4_received_us32,px4_step_us,px4_queued_bytes,px4_prev_send_us,px4_handler_us"
            )?;
            for (r, us, background, [stamp, step, queued, prev, handler], k) in trace {
                let (id, gap) = background.map_or((-1, -1), |(at, id)| {
                    let received = requests[r.seq as usize] + Duration::from_micros(us as u64);
                    (
                        i64::from(id),
                        received.saturating_duration_since(at).as_micros() as i64,
                    )
                });
                writeln!(
                    csv,
                    "{},{us},{k},{},{},{},{},{},{},{},{},{},{},{id},{gap},{stamp},{step},{queued},{prev},{handler}",
                    r.seq,
                    r.right,
                    r.left,
                    r.trip,
                    r.warnings,
                    r.p,
                    r.d,
                    r.v,
                    r.turn,
                    timing[r.seq as usize].0,
                    timing[r.seq as usize].1
                )?;
            }
            csv.flush()?;
            println!("Pixhawk responses {replies} above_4ms {missed} max_us {max_response}");
        }
        println!(
            "{scenario} peak={peak:.4} final={:.5} x={:.3} trip={trip} slow_ticks={late} max_lag_us={worst}",
            v[0], v[8]
        );
        if mode == "check" || bench.is_some() {
            ensure!(
                match scenario {
                    "feedback loss" => trip == 2,
                    "tip" => trip == 3 || trip == 4,
                    _ => trip == 0 && v[0].abs() < 0.01,
                },
                "scenario failed: {scenario}"
            );
            if mode == "check" && episode == 5 {
                return Ok(());
            }
        }
        episode += 1;
        if bench.as_ref().is_some_and(|b| b.complete(episode)) {
            return bench.take().unwrap().finish();
        }
    }
}

// Received timestamps wrap modulo 2^32. Only queue depth and previous
// send duration use UINT32_MAX as an unavailable marker.
fn decode_timing(bytes: &[u8]) -> [i64; 5] {
    let mut fields = [-1; 5];
    if bytes.len() == 20 {
        for (i, chunk) in bytes.as_chunks::<4>().0.iter().enumerate() {
            let value = u32::from_le_bytes(*chunk);
            if value != u32::MAX || !matches!(i, 2 | 3) {
                fields[i] = i64::from(value);
            }
        }
    }
    fields
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn baud_is_explicit_and_bounded() {
        assert_eq!(hil_baud(None).unwrap(), 2000000);
        assert_eq!(hil_baud(Some("921600")).unwrap(), 921600);
        assert_eq!(hil_baud(Some("2000000")).unwrap(), 2000000);
        assert_eq!(hil_baud(Some("1500000")).unwrap(), 1500000);
        assert!(hil_baud(Some("0")).is_err());
    }
    #[test]
    fn quiet_uses_existing_packet_size_and_preserves_sensor_bytes() {
        let sample = Sample {
            magic: *b"RHI1",
            seq: 1234,
            lean: 0.3,
            inhibit: 1,
            ..Default::default()
        };
        for timed in [true, false] {
            let original = request_packet(&sample, timed, false);
            let quiet = request_packet(&sample, timed, true);
            assert_eq!(&original.payload[..4], b"RHI1");
            assert_eq!(&quiet.payload[..4], b"RHQ1");
            assert_eq!(original.payload[4..], quiet.payload[4..]);
            assert_eq!(original.payload_length, quiet.payload_length);
            assert_eq!(quiet.payload_length, 52 + u8::from(timed));
        }
    }
    #[test]
    fn timing_preserves_wrap_and_marks_missing_fields() {
        let bytes = [u32::MAX, 2, u32::MAX, u32::MAX, 11]
            .map(u32::to_le_bytes)
            .concat();
        assert_eq!(decode_timing(&bytes), [4294967295, 2, -1, -1, 11]);
        assert_eq!(decode_timing(&[]), [-1; 5]);
        assert_eq!(decode_timing(&bytes[..19]), [-1; 5]);
        let bytes = [3u32, 1, 256, 9, 8].map(u32::to_le_bytes).concat();
        assert_eq!(decode_timing(&bytes), [3, 1, 256, 9, 8]);
    }
}
