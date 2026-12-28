//! Repeatable virtual CAN tests. Both transports run the same PX4 bus adapter.
use super::*;
use std::f64::consts::{PI, TAU};

unsafe extern "C" {
    fn virtual_odometry(seq: u32, pitch: f32, yaw: f32, out: *mut f32) -> i32;
    fn virtual_step(packet: *mut u8);
    fn trajectory(v: *mut f64);
    fn reset_reference() -> i32;
    fn swap_reference();
    fn trap_wheel(side: i32, capture: i32) -> f64;
    fn brake(side: i32);
    fn side_push(force: f64);
    fn slick(side: i32);
}

enum Wire {
    Direct(Box<Direct>),
    Node(UnixStream),
}
impl Wire {
    fn open() -> Result<Self> {
        match node_socket()? {
            Some(s) => Ok(Self::Node(s)),
            None => Ok(Self::Direct(Box::new(Direct::open()?))),
        }
    }
    fn exchange(&mut self, t: TUNNEL_DATA) -> Result<TUNNEL_DATA> {
        match self {
            Self::Direct(d) => d.exchange(t),
            Self::Node(s) => {
                let reply = if t.payload_length == 96 { 116 } else { 56 };
                s.write_all(&t.payload[..t.payload_length as usize])?;
                let mut p = TUNNEL_DATA {
                    payload_length: reply,
                    ..Default::default()
                };
                s.read_exact(&mut p.payload[..reply as usize])?;
                Ok(p)
            }
        }
    }
}
struct Direct {
    read: PeekReader<Link>,
    write: Link,
    seq: u8,
}
impl Direct {
    fn open() -> Result<Self> {
        let baud = hil_baud(env::var("RON_HIL_BAUD").ok().as_deref())?;
        let write = serialport::new("/dev/ttyTHS3", baud)
            .flow_control(serialport::FlowControl::None)
            .timeout(Duration::from_millis(12))
            .open()?;
        ensure!(write.baud_rate()? == baud);
        Ok(Self {
            read: PeekReader::new(write.try_clone()?),
            write,
            seq: 0,
        })
    }
    fn exchange(&mut self, t: TUNNEL_DATA) -> Result<TUNNEL_DATA> {
        ensure!(
            t.payload[40..48] == [0; 8],
            "HIL steering requires PX4 manual control"
        );
        let start = Instant::now();
        mavlink::write_v2_msg(
            &mut self.write,
            MavHeader {
                system_id: 254,
                component_id: 191,
                sequence: self.seq,
            },
            &MavMessage::TUNNEL(t),
        )?;
        self.seq = self.seq.wrapping_add(1);
        while start.elapsed() < Duration::from_millis(20) {
            if let Ok((h, MavMessage::TUNNEL(p))) =
                mavlink::read_v2_msg::<MavMessage, _>(&mut self.read)
                && h.system_id == 1
                && h.component_id == 1
                && p.target_system == 254
                && p.target_component == 191
                && p.payload_type == MavTunnelPayloadType::MAV_TUNNEL_PAYLOAD_TYPE_UNKNOWN
                && p.payload_length == 56
                && &p.payload[..4] == b"RVO1"
            {
                return Ok(p);
            }
        }
        anyhow::bail!("no virtual bus response, stopping")
    }
}
fn put_frame(dst: &mut [u8], id: u16, data: [u8; 8]) {
    dst[..2].copy_from_slice(&id.to_le_bytes());
    dst[2..10].copy_from_slice(&data);
}
fn packet(s: &Sample, pos: &[f64; 5], case: &str) -> TUNNEL_DATA {
    let mut t = request_packet(s, false, false);
    t.payload_length = 92;
    let p = &mut t.payload;
    p[..4].copy_from_slice(b"RVC1");
    p[52..92].fill(255);
    for i in 0..2 {
        if case == "bus-loss" && (500..600).contains(&s.seq) {
            continue;
        }
        let selected = case.ends_with(if i == 0 { "right" } else { "left" });
        let inject = selected && (500..600).contains(&s.seq);
        let slot = &mut p[52 + i * 20..][..20];
        let id = (i as u16) << 5;
        if s.seq.is_multiple_of(25) && !(inject && case.starts_with("no-hb")) {
            let mut hb = [0; 8];
            hb[4] = 8;
            if inject && s.seq == 500 {
                if case.starts_with("fault") || case.starts_with("jam-fault") {
                    hb[0] = 0x40;
                }
                if case.starts_with("reset") {
                    hb[4] = 1;
                }
            }
            put_frame(slot, id + 1, hb);
        }
        if !(inject && case.starts_with("no-encoder")) {
            let mut enc = [0; 8];
            enc[..4].copy_from_slice(&(pos[3 + i] as f32).to_le_bytes());
            let velocity = if i == 0 { s.right } else { s.left };
            let sign = if case.starts_with("reversed") && selected && s.seq >= 500 {
                -1.
            } else {
                1.
            };
            enc[4..].copy_from_slice(&(sign * velocity).to_le_bytes());
            put_frame(&mut slot[10..], id + 9, enc);
        }
    }
    t
}
fn word(p: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(p[i..i + 4].try_into().unwrap())
}
const CASES: &[&str] = &[
    "fault-right",
    "fault-left",
    "no-hb-right",
    "no-hb-left",
    "no-encoder-right",
    "no-encoder-left",
    "reset-right",
    "reset-left",
    "jam-fault-right",
    "jam-fault-left",
    "slip-right",
    "slip-left",
    "arm-delay",
    "arm-drop",
    "turn-push",
    "push",
    "side-push",
    "bad-command",
    "kill",
    "bus-loss",
    "reversed-right",
    "reversed-left",
    "tip",
    "trap-right",
    "trap-left",
    "jam-right",
    "jam-left",
    "ramp",
    "reverse",
    "circle",
    "square",
];
pub fn run(args: &[String]) -> Result<()> {
    let path = CString::new(env::var("RON_MODEL")?)?;
    ensure!(unsafe { load_plant(path.as_ptr()) } != 0);
    ensure!(args.len() <= 2 && args.get(1).is_none_or(|x| CASES.contains(&x.as_str())));
    let hil_odom = args[0] == "hil-odom";
    let hil_case = |case: &str| {
        matches!(
            case,
            "fault-left" | "fault-right" | "kill" | "bus-loss" | "tip" | "arm-delay" | "arm-drop"
        )
    };
    ensure!(
        !hil_odom && (args[0] != "hil-suite" || args.get(1).is_none_or(|c| hil_case(c))),
        "scripted driving is offline only. HIL steering requires PX4 manual input"
    );
    let mut wire = if args[0] == "hil-suite" {
        Some(Wire::open()?)
    } else {
        None
    };
    let mut failed = 0;
    for &case in CASES {
        if args.get(1).is_some_and(|s| s != case) {
            continue;
        }
        if wire.is_some() && !hil_case(case) {
            eprintln!("{case} skipped (offline steering fixture)");
            continue;
        }
        if let Err(e) = episode(case, &mut wire, hil_odom) {
            eprintln!("{case} FAIL {e}");
            if wire.is_some() {
                return Err(e);
            }
            failed += 1;
        }
    }
    ensure!(failed == 0, "{failed} failed");
    Ok(())
}
fn episode(case: &str, wire: &mut Option<Wire>, hil_odom: bool) -> Result<()> {
    let fault_probe = wire.is_some()
        && matches!(
            case,
            "fault-left" | "fault-right" | "kill" | "bus-loss" | "tip"
        );
    unsafe {
        brake(-1);
        slick(-1);
        reset_plant(if fault_probe { 0.01 } else { 0.0 })
    };
    let mut prev = 0.;
    let mut heading = 0.;
    let mut last_target = 0.;
    let mut peak = 0f64;
    let mut xmax = 0f64;
    let mut ymax = 0f64;
    let mut pose = [0.; 5];
    let mut v = [0.; 9];
    let mut first = None;
    let mut latched = None;
    let mut excursion = 0f64;
    let mut trap_encoder = 0f64;
    let mut jam_speed = 0f64;
    let mut motion = false;
    let mut late = 0;
    let mut history = [0f32; 50];
    let mut alarm = None;
    ensure!(unsafe { reset_reference() } == 1);
    let mut reference = Loop::default();
    let mut divergence = 0f64;
    let mut slip = 0f64;
    let mut inconsistency = None;
    let mut ref_state = [0.; 9];
    let mut checkpoint = 0;
    let mut max_reverse = 0f64;
    let mut max_forward = 0f64;
    let count = match case {
        "arm-delay" | "arm-drop" => 2000,
        "circle" => 6000,
        "square" => 11000,
        "reverse" => 4000,
        "ramp" => 3000,
        _ => 1000,
    };
    let compare =
        (wire.is_none() || hil_odom) && matches!(case, "circle" | "square" | "reverse" | "ramp");
    let mut gyro_heading = 0.;
    let mut prev_rate = 0.;
    let mut sum_sq = 0.;
    let mut worst = 0f64;
    let mut yaw_error = 0f64;
    let mut distance = 0.;
    let mut last_xy = (0., 0.);
    for n in 0..count {
        let start = Instant::now();
        unsafe {
            measure(v.as_mut_ptr());
            trajectory(pose.as_mut_ptr())
        };
        ensure!(
            v.iter().chain(&pose).all(|x| x.is_finite()) && (v[7] - n as f64 * 0.004).abs() < 1e-5
        );
        heading += (pose[2] - prev + PI).rem_euclid(TAU) - PI;
        prev = pose[2];
        peak = peak.max(v[0].abs());
        xmax = xmax.max(pose[0]);
        ymax = ymax.max(pose[1]);
        let time = n as f64 * 0.004;
        let ramp = |start: f64, end: f64| (time - start).min(end - time).clamp(0., 1.);
        if case == "square" && n % 2500 == 1350 {
            let (x, y) = [(1., 0.), (1., 1.), (0., 1.), (0., 0.)][checkpoint];
            ensure!(
                (pose[0] - x).hypot(pose[1] - y) < 0.24
                    && (heading - checkpoint as f64 * PI / 2.).abs() < 0.15,
                "square corner {checkpoint}"
            );
            checkpoint += 1;
        }
        if case == "circle" && (375..=4375).contains(&n) && (n - 375) % 1000 == 0 {
            let a = checkpoint as f64 * PI / 2.;
            ensure!(
                (pose[0] - 1.15 * a.sin()).hypot(pose[1] - 1.15 * (1. - a.cos())) < 0.28
                    && (heading - a).abs() < 0.18,
                "circle quadrant {checkpoint} pose={pose:?} heading={heading}"
            );
            checkpoint += 1;
        }
        let speed_now = (v[5] - v[6]) * 0.5;
        max_reverse = max_reverse.min(speed_now);
        max_forward = max_forward.max(speed_now);
        let (speed, yaw) = match case {
            _ if fault_probe => (0., 0.),
            "arm-delay" | "arm-drop" => (0., 0.),
            "turn-push" => (0.25 * ramp(0.25, 3.5), 1.9 * ramp(0.5, 3.5)),
            "ramp" => (0.545 * ramp(0.25, 5.), 0.),
            "reverse" => (0.545 * (ramp(1., 5.) - ramp(6., 10.)), 0.),
            "circle" => (0.812 * ramp(1., 18.), TAU / 16. * ramp(1., 18.)),
            "square" => {
                let side = (time / 10.).floor().min(3.);
                let t = side * 10.;
                (
                    0.513 * ramp(t + 0.5, t + 5.),
                    PI / 6. * ramp(t + 5.5, t + 9.5),
                )
            }
            _ => (0.3 * ramp(0.25, 5.), 0.),
        };
        let target = speed;
        let speed = if matches!(case, "circle" | "square" | "reverse" | "ramp") {
            speed + 1.25 * (target - last_target) * 250.
        } else {
            target
        };
        last_target = target;
        let arm = case.starts_with("arm");
        unsafe {
            swap_reference();
            measure(ref_state.as_mut_ptr());
        }
        let cg = if arm {
            unsafe { cg_offset() }.clamp(-0.1, 0.1) as f32
        } else {
            0.
        };
        unsafe {
            swap_reference();
        }
        ensure!(ref_state.iter().all(|x| x.is_finite()));
        if first.is_none() {
            divergence = divergence.max((ref_state[4] - v[4]).abs());
            slip = slip.max((v[4] + (v[5] + v[6]) * TAU * 0.0885 / 0.235).abs());
        }
        let idx = n as usize % history.len();
        let compensation = match case {
            "arm-delay" => history[idx],
            "arm-drop" if (700..950).contains(&n) => 0.,
            _ => cg,
        };
        history[idx] = cg;
        let s = Sample {
            cg: compensation,
            inhibit: u32::from(case == "kill" && n == 500),
            magic: *b"RHI1",
            seq: n,
            lean: v[0] as f32,
            rate: v[1] as f32,
            roll: v[2] as f32,
            roll_rate: v[3] as f32,
            yaw_rate: v[4] as f32,
            right: v[5] as f32,
            left: v[6] as f32,
            speed: if case == "bad-command" && n == 500 {
                f32::NAN
            } else {
                speed as f32
            },
            yaw: yaw as f32,
        };
        let nominal = reference.update(&Sample {
            magic: *b"RHI1",
            seq: n,
            lean: ref_state[0] as f32,
            rate: ref_state[1] as f32,
            roll: ref_state[2] as f32,
            roll_rate: ref_state[3] as f32,
            yaw_rate: ref_state[4] as f32,
            right: ref_state[5] as f32,
            left: ref_state[6] as f32,
            speed: speed as f32,
            yaw: yaw as f32,
            cg,
            ..Default::default()
        });
        ensure!(nominal.trip == 0, "nominal reference tripped");
        let mut t = packet(&s, &pose, case);
        if compare {
            // Integrate simulated body gyro, never feed ground-truth heading or XY to PX4.
            let rate = (v[4] * v[2].cos() - v[1] * v[2].sin()) / v[0].cos();
            gyro_heading += (prev_rate + rate) * 0.002;
            prev_rate = rate;
        }
        let yaw = (gyro_heading + PI).rem_euclid(TAU) - PI;
        if hil_odom {
            t.payload[..4].copy_from_slice(b"RVC2");
            t.payload[92..96].copy_from_slice(&(yaw as f32).to_le_bytes());
            t.payload_length = 96;
        }
        if let Some(w) = wire {
            t = w.exchange(t)?;
        } else {
            unsafe { virtual_step(t.payload.as_mut_ptr()) }
        };
        if compare {
            let mut out = [0f32; 3];
            let valid = if hil_odom {
                let p = &t.payload;
                ensure!(&p[..4] == b"RVO2" && &p[56..60] == b"ROM1" && word(p, 4) == n);
                let tick = 1 + u64::from(n) * 4000;
                for (offset, expected) in [(60, tick), (68, tick), (76, 1)] {
                    ensure!(
                        u64::from_le_bytes(p[offset..offset + 8].try_into()?) == expected,
                        "odometry continuity at {n}"
                    );
                }
                for (i, x) in out.iter_mut().enumerate() {
                    *x = f32::from_bits(word(p, 84 + 4 * i));
                }
                word(p, 112) as i32
            } else {
                unsafe { virtual_odometry(n, -s.lean, yaw as f32, out.as_mut_ptr()) }
            };
            ensure!(valid == i32::from(n != 0), "invalid odometry at {n}");
            if n != 0 {
                let err = (pose[0] - out[0] as f64).hypot(pose[1] + out[1] as f64);
                let angle = ((pose[2] + out[2] as f64 + PI).rem_euclid(TAU) - PI).abs();
                ensure!(err.is_finite() && angle.is_finite());
                worst = worst.max(err);
                sum_sq += err * err;
                yaw_error = yaw_error.max(angle);
                distance += (pose[0] - last_xy.0).hypot(pose[1] - last_xy.1);
                last_xy = (pose[0], pose[1]);
            }
        }
        let p = &t.payload;
        ensure!(
            &p[..4] == if hil_odom { b"RVO2" } else { b"RVO1" } && word(p, 4) == n,
            "sequence mismatch"
        );
        let r = unsafe { p.as_ptr().cast::<Reply>().read_unaligned() };
        ensure!(r.right.abs() <= 8. && r.left.abs() <= 8.);
        motion |= r.right.abs() > 0.01 && r.left.abs() > 0.01;
        let report = [word(p, 40), word(p, 44), word(p, 48), word(p, 52)];
        if r.trip != 0 || first.is_some() {
            ensure!(
                r.trip != 0 && r.right == 0. && r.left == 0.,
                "torque or restart after trip"
            );
            if first.is_none() {
                first = Some((n, r.trip));
                latched = Some(report);
            }
            // A physical jam can trip the controller before the drive reports its own error.
            // Preserve the original trip, and check the CAN evidence independently every tick.
            if case.starts_with("jam-fault") {
                let side = usize::from(case.ends_with("left"));
                let mut expected = [0; 4];
                if n >= 500 {
                    expected[side] = 1;
                    expected[side + 2] = 64;
                }
                ensure!(
                    report == expected && first.is_some_and(|(_, code)| code == r.trip),
                    "jam changed original trip or lost wheel fault at {n}"
                );
            } else {
                ensure!(latched == Some(report), "fault evidence changed");
            }
        }
        if r.warnings & 0x300 != 0 && alarm.is_none() {
            alarm = Some((n, usize::from(r.warnings & 0x200 != 0)));
        }
        if r.warnings & 0x400 != 0 && inconsistency.is_none() {
            inconsistency = Some(n);
        }
        if case.starts_with("slip") && (n == 450 || n == 550) {
            unsafe {
                slick(if n == 450 {
                    i32::from(case.ends_with("left"))
                } else {
                    -1
                })
            }
        }
        if case.starts_with("jam") {
            let i = usize::from(case.ends_with("left"));
            if n == 450 {
                unsafe { brake(i as i32) }
            }
            if (475..500).contains(&n) {
                jam_speed = jam_speed.max(v[5 + i].abs())
            }
        }
        let push = if case == "tip" && (500..545).contains(&n) {
            65.
        } else if matches!(case, "turn-push" | "push") && (500..515).contains(&n) {
            6.
        } else {
            0.
        };
        let reach = if arm {
            0.35 * (1. - (((time - 2.) / 4.).clamp(0., 1.) * TAU).cos())
        } else {
            0.
        };
        for sub in 0..4 {
            if case.starts_with("trap") && n >= 450 {
                let side = usize::from(case.ends_with("left"));
                let movement = unsafe { trap_wheel(side as i32, i32::from(n == 450 && sub == 0)) };
                ensure!(movement.is_finite());
                excursion = excursion.max(movement);
                trap_encoder = trap_encoder.max(v[5 + side].abs());
            }
            unsafe {
                side_push(if case == "side-push" && (500..515).contains(&n) {
                    35.
                } else {
                    0.
                });
                advance(r.right.into(), r.left.into(), reach, push)
            }
        }
        unsafe {
            swap_reference();
            for _ in 0..4 {
                advance(nominal.right.into(), nominal.left.into(), reach, 0.);
            }
            swap_reference();
        }
        if wire.is_some() {
            let dt = Duration::from_millis(4);
            late += usize::from(start.elapsed() > dt);
            thread::sleep(dt.saturating_sub(start.elapsed()));
        }
    }
    println!(
        "{case} x={:.3} y={:.3} yaw={heading:.3} peak={peak:.3} max={xmax:.2}/{ymax:.2} speed={:.3} trip={first:?} report={latched:?} jam={jam_speed:.3} alarm={alarm:?} trap={excursion:.3}/{trap_encoder:.3} dev={divergence:.2} slip={slip:.3} mismatch={inconsistency:?} late={late}",
        pose[0], pose[1], v[5]
    );
    if compare {
        let rms = (sum_sq / (count - 1) as f64).sqrt();
        println!(
            "{case} odometry distance={distance:.4}m rms={rms:.6}m peak={worst:.6}m yaw_peak={yaw_error:.6}rad"
        );
        ensure!(
            worst < 0.05 && yaw_error < 0.02,
            "odometry departed from simulated route"
        );
    }
    ensure!(motion);
    if matches!(case, "circle" | "square" | "reverse" | "ramp") {
        ensure!(
            alarm.is_none()
                && inconsistency.is_none()
                && divergence < 0.01
                && peak < 0.15
                && v[5].abs() < 0.05
                && v[6].abs() < 0.05
                && max_forward > 0.2
        );
        if case == "circle" {
            ensure!(checkpoint == 5)
        }
        if case == "square" {
            ensure!(checkpoint == 4)
        }
        if case == "reverse" {
            ensure!(max_reverse < -0.2)
        }
    }
    if case.starts_with("jam") {
        ensure!(jam_speed < 0.02);
    }
    let dist = pose[0].hypot(pose[1]);
    match case {
        "ramp" => ensure!(first.is_none() && pose[0] > 0.8 && v[5].abs() < 0.05),
        "reverse" => ensure!(first.is_none() && xmax > 0.7 && dist < 0.15),
        "circle" | "square" => ensure!(
            first.is_none()
                && xmax > 0.6
                && ymax > 0.6
                && dist < 0.2
                && (heading - TAU).abs() < 0.2
        ),
        "tip" => ensure!(matches!(first, Some((500..=600, 3 | 4))) && peak > 0.5),
        "trap-left" | "trap-right" => {
            ensure!(excursion < 0.03 && divergence > 0.4 && alarm.is_some())
        }
        "jam-fault-left" | "jam-fault-right" => {
            ensure!(
                matches!(first, Some((450..=499, 3)) | Some((500, 2))),
                "wrong cutoff timing or reason"
            );
        }
        "jam-left" | "jam-right" => {
            let i = usize::from(case.ends_with("left"));
            ensure!(
                matches!(alarm,Some((450..=560,side)) if side==i),
                "jam missed by advisory"
            );
            ensure!(divergence > 0.45);
            if first.is_none() {
                eprintln!("WARNING {case} controller did not trip, advisory only");
            }
        }
        "slip-left" | "slip-right" | "arm-delay" | "arm-drop" | "turn-push" | "push"
        | "side-push" => {
            ensure!(alarm.is_none() && first.is_none() && peak < 0.25)
        }
        "bad-command" => ensure!(first == Some((500, 3))),
        "kill" => ensure!(first == Some((500, 2))),
        "bus-loss" => ensure!(first == Some((507, 2)) && latched == Some([4, 4, 0, 0])),
        "reversed-left" | "reversed-right" => {
            ensure!(
                matches!(inconsistency, Some(500..=550)),
                "inverted feedback went undetected by advisory"
            )
        }
        _ => {
            let i = usize::from(case.ends_with("left"));
            let (at, reason) = if case.starts_with("no-hb") {
                (551, 2)
            } else if case.starts_with("no-encoder") {
                (507, 4)
            } else if case.starts_with("reset") {
                (500, 8)
            } else {
                (500, 1)
            };
            let mut expected = [0; 4];
            expected[i] = reason;
            if reason == 1 {
                expected[i + 2] = 64;
            }
            ensure!(
                first == Some((at, 2)) && latched == Some(expected),
                "wrong side, cause or cutoff tick"
            );
        }
    }
    Ok(())
}

// No route or controller here. The bridge replaces the empty reference fields
// from Ron Core. RCN2 cannot be accepted as a normal scripted RVC2 request.
pub fn core() -> Result<()> {
    let count: u32 = env::args()
        .nth(2)
        .ok_or_else(|| anyhow::anyhow!("core STEPS"))?
        .parse()?;
    ensure!((1..=250_000).contains(&count));
    let path = CString::new(env::var("RON_MODEL")?)?;
    ensure!(unsafe { load_plant(path.as_ptr()) } != 0);
    unsafe {
        brake(-1);
        slick(-1);
        reset_plant(0.)
    };
    let mut wire = Wire::Node(node_socket()?.ok_or_else(|| anyhow::anyhow!("bridge required"))?);
    let (mut heading, mut prev) = (0., 0.);
    let start = Instant::now();
    for seq in 0..count {
        let mut v = [0.; 9];
        let mut pose = [0.; 5];
        unsafe {
            measure(v.as_mut_ptr());
            trajectory(pose.as_mut_ptr())
        };
        ensure!(v.iter().chain(&pose).all(|x| x.is_finite()));
        let rate = (v[4] * v[2].cos() - v[1] * v[2].sin()) / v[0].cos();
        heading += (rate + prev) * 0.002;
        prev = rate;
        let s = Sample {
            seq,
            lean: v[0] as _,
            rate: v[1] as _,
            roll: v[2] as _,
            roll_rate: v[3] as _,
            yaw_rate: v[4] as _,
            right: v[5] as _,
            left: v[6] as _,
            ..Default::default()
        };
        let mut t = packet(&s, &pose, "core");
        t.payload_length = 96;
        t.payload[..4].copy_from_slice(b"RCN2");
        t.payload[92..96]
            .copy_from_slice(&(((heading + PI).rem_euclid(TAU) - PI) as f32).to_le_bytes());
        let reply = wire.exchange(t)?;
        let p = &reply.payload;
        ensure!(
            &p[..4] == b"RVO2" && word(p, 4) == seq && word(p, 16) == 0,
            "fault or mismatched step {seq}"
        );
        let [r, l] = [8, 12].map(|k| f32::from_bits(word(p, k)));
        ensure!(r.abs() <= 8. && l.abs() <= 8.);
        if seq % 25 == 0 || seq + 1 == count {
            println!("{seq} {} {} {}", pose[0], -pose[1], -pose[2]);
        }
        for _ in 0..4 {
            unsafe { advance(r.into(), l.into(), 0., 0.) }
        }
        let deadline = start + Duration::from_millis(4 * (u64::from(seq) + 1));
        thread::sleep(deadline.saturating_duration_since(Instant::now()));
    }
    Ok(())
}

// Host-side firmware endpoint for integration tests over a pseudo-terminal.
// Reuse the firmware virtual CAN decoder, controller and odometry encoder.
pub fn virtual_px4() -> Result<()> {
    unsafe extern "C" {
        fn virtual_reply(packet: *mut u8);
    }
    let mut input = PeekReader::new(std::io::stdin().lock());
    let mut output = std::io::stdout().lock();
    let mut seq = 0u32;
    loop {
        let (h, m) = mavlink::read_v2_msg::<MavMessage, _>(&mut input)?;
        let MavMessage::TUNNEL(mut t) = m else {
            anyhow::bail!("expected tunnel")
        };
        ensure!(
            (
                h.system_id,
                h.component_id,
                t.target_system,
                t.target_component
            ) == (254, 191, 1, 1)
        );
        ensure!(t.payload_length == 96 && &t.payload[..4] == b"RVC2" && word(&t.payload, 4) == seq);
        // SAFETY: MAVLink TUNNEL has 128 bytes, reply needs 116.
        unsafe { virtual_reply(t.payload.as_mut_ptr()) };
        t.payload_length = 116;
        t.target_system = 254;
        t.target_component = 191;
        mavlink::write_v2_msg(
            &mut output,
            MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: seq as u8,
            },
            &MavMessage::TUNNEL(t),
        )?;
        output.flush()?;
        seq += 1;
    }
}
