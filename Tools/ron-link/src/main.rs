//! Dedicated point-to-point Ron companion. No arming, setpoints or firmware commands.
mod drive;
mod profile;
mod trace;
use anyhow::{Context, Result, bail, ensure};
use mavlink::{MavConnection, MavHeader, MavlinkVersion, common::*};
use std::{
    io::BufRead,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
const COMP: u8 = 191;

fn sample(line: &str) -> Result<(f32, f32)> {
    if let Some(model) = line.strip_prefix("links ") {
        let (mut m, mut nx, mut nz, mut x, mut z) = (0., 0., 0., 0., 0.);
        for row in model.split(';') {
            let v = row
                .split_whitespace()
                .map(str::parse::<f64>)
                .collect::<Result<Vec<_>, _>>()?;
            ensure!(
                v.len() == 5 && v[0] > 0. && v.iter().all(|p| p.is_finite()),
                "expected mass neutral_x neutral_z x z per link"
            );
            m += v[0];
            nx += v[0] * v[1];
            nz += v[0] * v[2];
            x += v[0] * v[3];
            z += v[0] * v[4];
        }
        let h = z / m;
        let delta = x.atan2(z) - nx.atan2(nz);
        ensure!(
            (0.05..=3.).contains(&(nz / m))
                && (0.05..=3.).contains(&h)
                && delta.abs() < std::f64::consts::FRAC_PI_2,
            "invalid CG geometry"
        );
        let offset = h * delta.tan();
        ensure!(offset.abs() <= 0.5, "CG displacement out of range");
        return Ok((offset as f32, h as f32));
    }
    let mut fields = line.split_whitespace();
    let x: f32 = fields
        .next()
        .context("missing forward displacement")?
        .parse()?;
    let h: f32 = fields.next().context("missing CG height")?.parse()?;
    ensure!(
        fields.next().is_none() && x.abs() <= 0.5 && (0.05..=3.).contains(&h),
        "invalid CG sample"
    );
    Ok((x, h))
}

fn input(line: &str) -> Result<Vec<f32>> {
    if let Some(s) = line.strip_prefix("motion ") {
        let values = s
            .split_whitespace()
            .map(str::parse::<f32>)
            .collect::<Result<Vec<_>, _>>()?;
        ensure!(
            values.len() == 8
                && values.iter().all(|x| x.is_finite())
                && values[0].abs() <= 0.5
                && (0.05..=3.).contains(&values[1])
                && values[2].abs() <= 2.
                && values[3].abs() <= 5.
                && (0.0..=100.).contains(&values[4])
                && (0.8..=1.).contains(&values[5])
                && values[6].abs() <= 10.
                && values[7].abs() <= 2.,
            "invalid motion sample"
        );
        return Ok(values);
    }
    let (x, h) = sample(line)?;
    Ok(vec![x, h])
}

fn correction(id: u8, echo: u64, values: &[f32]) -> MavMessage {
    let mut t = TUNNEL_DATA {
        target_system: id,
        target_component: 1,
        payload_length: (12 + 4 * values.len()) as u8,
        ..Default::default()
    };
    t.payload[..4].copy_from_slice(if values.len() == 8 { b"RCG2" } else { b"RCG1" });
    t.payload[4..12].copy_from_slice(&echo.to_le_bytes());
    for (chunk, value) in t.payload[12..]
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(values)
    {
        chunk.copy_from_slice(&value.to_le_bytes());
    }
    MavMessage::TUNNEL(t)
}

fn tuning(name: &str, value: &str, id: u8) -> Result<PARAM_SET_DATA> {
    let n: f32 = value.parse()?;
    let allowed = match name {
        "ODRV_BAL_KP" => (0.0..=1000.).contains(&n),
        "ODRV_BAL_KD" | "ODRV_BAL_KV" | "ODRV_BAL_KY" => (0.0..=100.).contains(&n),
        "ODRV_BAL_TRIM" => n.abs() <= 0.15,
        "ODRV_BAL_TILT" => (0.1..=0.35).contains(&n),
        "ODRV_BAL_RATE" => (0.5..=5.).contains(&n),
        "ODRV_CG_MAX" => (0.0..=0.1).contains(&n),
        "ODRV_CG_SLEW" => (0.01..=0.5).contains(&n),
        _ => false,
    };
    ensure!(allowed, "unknown tuning parameter or out of range");
    Ok(PARAM_SET_DATA {
        target_system: id,
        target_component: 1,
        param_id: name.into(),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        param_value: n,
    })
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args().collect();
    ensure!(
        args.len() >= 3,
        "ron-link LINK monitor|diagnostics|preview|apply|set NAME VALUE|clear-errors --both-idle|trace|snapshot|direction right|left|save|compare|restore FILE"
    );
    let id: u8 = std::env::var("RON_SYSID")
        .unwrap_or_else(|_| "1".into())
        .parse()?;
    ensure!(id > 0, "invalid PX4 system ID");
    let action = args[2].as_str();
    let setting = match (action, args.len()) {
        ("set", 5) => Some(tuning(&args[3], &args[4], id)?),
        ("monitor" | "diagnostics" | "preview" | "apply" | "trace" | "snapshot", 3) => None,
        ("save" | "restore" | "compare", 4) => None,
        ("direction", 4) if matches!(args[3].as_str(), "right" | "left") => None,
        ("clear-errors", 4) if args[3] == "--both-idle" => None,
        _ => bail!("invalid arguments"),
    };
    let mut link = mavlink::connect::<MavMessage>(&args[1])?;
    link.set_protocol_version(MavlinkVersion::V2);
    let header = MavHeader {
        system_id: id,
        component_id: COMP,
        sequence: 0,
    };
    if matches!(action, "save" | "restore" | "compare") {
        return profile::run(&link, header, action, &args[3]);
    }
    let tracing = matches!(action, "trace" | "snapshot" | "direction");
    let mut direction = trace::Direction::default();
    let mut history = std::collections::VecDeque::<(u64, String)>::new();
    let latest = Arc::new(Mutex::new(None));
    let tx = Arc::clone(&latest);
    if matches!(action, "preview" | "apply") {
        std::thread::spawn(move || {
            for line in std::io::stdin().lock().lines() {
                let s = line.map_err(anyhow::Error::from).and_then(|v| input(&v));
                *tx.lock().unwrap() = Some((Instant::now(), s));
            }
        });
    }
    let clearing = action == "clear-errors";
    let mut clear_echo = None;
    let mut before_clear: [Option<drive::Report>; 2] = [None, None];
    let mut last_drive = [0u64; 2];
    let mut disarmed = None;
    let mut sent = false;
    // A bounded one-shot operation must also terminate on a completely silent serial port.
    if setting.is_some() || clearing {
        std::thread::spawn(|| {
            std::thread::sleep(Duration::from_secs(8));
            eprintln!("No confirmed response. Inspect PX4 before retrying.");
            std::process::exit(2)
        });
    }
    if tracing {
        println!("{}", trace::HEADER);
    } else if clearing || action == "diagnostics" {
        println!("{}", drive::HEADER);
    } else {
        println!(
            "stamp_us,accepted_echo_us,dt_us,rejected,state,fault,cg_mode,flags,lean,roll,pitch_rate,yaw_rate,right_tps,left_tps,right_Nm,left_Nm,target_rad,applied_rad"
        );
    }
    let mut previous = 0;
    loop {
        let (source, msg) = link.recv()?;
        if source.system_id != id || source.component_id != 1 {
            continue;
        }
        match msg {
            MavMessage::TUNNEL(t) if tracing => {
                if t.target_system == id
                    && t.target_component == COMP
                    && t.payload_type == MavTunnelPayloadType::MAV_TUNNEL_PAYLOAD_TYPE_UNKNOWN
                    && t.payload_length == 124
                    && &t.payload[..4] == b"RBT1"
                {
                    let (stamp, row) = trace::row(&t.payload[..124])?;
                    if stamp <= previous {
                        continue;
                    }
                    previous = stamp;
                    if action == "direction" {
                        println!("{row}");
                        if direction.check(&t.payload[..124], args[3] == "left")? {
                            eprintln!(
                                "{} hand rotation agrees with configured forward encoder sign. Torque polarity remains unverified.",
                                args[3]
                            );
                            return Ok(());
                        }
                        continue;
                    }
                    if action == "trace" {
                        println!("{row}");
                        continue;
                    }
                    history.push_back((stamp, row));
                    while history.len() > 256
                        || history
                            .front()
                            .is_some_and(|(when, _)| stamp - when > 5_000_000)
                    {
                        history.pop_front();
                    }
                    if t.payload[122] != 0 {
                        for (_, line) in history {
                            println!("{line}");
                        }
                        return Ok(());
                    }
                }
            }
            MavMessage::HEARTBEAT(h) => {
                disarmed = (!h
                    .base_mode
                    .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED))
                .then(Instant::now);
                if setting.is_some() || clearing {
                    ensure!(disarmed.is_some(), "armed heartbeat, aborting request");
                }
            }
            MavMessage::PARAM_VALUE(p) if sent => {
                if let Some(set) = &setting
                    && p.param_id == set.param_id
                {
                    ensure!(
                        p.param_type == set.param_type
                            && p.param_value.to_bits() == set.param_value.to_bits(),
                        "PX4 value differs"
                    );
                    eprintln!("PX4 reported {} = {}", args[3], p.param_value);
                    return Ok(());
                }
            }
            MavMessage::TUNNEL(t)
                if (clearing || action == "diagnostics")
                    && t.payload_type == MavTunnelPayloadType::MAV_TUNNEL_PAYLOAD_TYPE_UNKNOWN
                    && t.target_system == id
                    && t.target_component == COMP
                    && t.payload_length == 120
                    && &t.payload[..4] == b"ROD1" =>
            {
                let r = drive::Report::parse(&t.payload[..120])?;
                if r.stamp <= last_drive[r.side] {
                    continue;
                }
                last_drive[r.side] = r.stamp;
                println!("{}", r.csv);
                if clearing {
                    if let Some(echo) = clear_echo {
                        if r.echo == echo {
                            match r.result {
                                1 => continue,
                                2 => {
                                    eprintln!("PX4 observed two healthy idle axes after clear");
                                    return Ok(());
                                }
                                v => bail!("clear failed or unconfirmed, result {v}"),
                            }
                        }
                    } else if disarmed.is_some_and(|t| t.elapsed() < Duration::from_millis(1500)) {
                        if !r.ready {
                            before_clear = [None, None];
                            continue;
                        }
                        let side = r.side;
                        before_clear[side] = Some(r);
                        if let [Some(right), Some(left)] = &before_clear {
                            ensure!(right.nodes == left.nodes, "drive mapping changed");
                            if right.stamp.abs_diff(left.stamp) > 300_000 {
                                continue;
                            }
                            let latest = if side == 0 { right } else { left };
                            drive::archive(right, left)?;
                            link.send(&header, &latest.clear(id)?)?;
                            clear_echo = Some(latest.stamp);
                        }
                    }
                }
            }
            MavMessage::TUNNEL(_) if clearing || action == "diagnostics" => {}
            MavMessage::TUNNEL(t)
                if t.payload_type == MavTunnelPayloadType::MAV_TUNNEL_PAYLOAD_TYPE_UNKNOWN
                    && t.target_system == id
                    && t.target_component == COMP
                    && t.payload_length == 72
                    && &t.payload[..4] == b"RBS1" =>
            {
                let p = &t.payload;
                let u64_at = |n| u64::from_le_bytes(p[n..n + 8].try_into().unwrap());
                let u32_at = |n| u32::from_le_bytes(p[n..n + 4].try_into().unwrap());
                let stamp = u64_at(4);
                if stamp <= previous {
                    continue;
                }
                previous = stamp;
                print!(
                    "{stamp},{},{},{},{},{},{},{}",
                    u64_at(12),
                    u32_at(20),
                    u32_at(24),
                    p[28],
                    p[29],
                    p[30],
                    p[31]
                );
                for n in (32..72).step_by(4) {
                    print!(",{}", f32::from_bits(u32_at(n)));
                }
                println!();
                if let Some(set) = &setting {
                    ensure!(
                        p[28] == 0 && p[29] == 0,
                        "driver is not disarmed and fault-free"
                    );
                    if !sent && disarmed.is_some_and(|t| t.elapsed() < Duration::from_millis(1500))
                    {
                        link.send(&header, &MavMessage::PARAM_SET(set.clone()))?;
                        sent = true;
                    }
                } else if action != "monitor" {
                    ensure!(
                        (action == "preview" && p[30] == 1)
                            || (action == "apply" && p[30] == 2 && p[28] == 2),
                        "compensation mode or state mismatch"
                    );
                    let sample = latest.lock().unwrap().take();
                    match sample {
                        Some((arrival, s)) => {
                            let values = s?;
                            if arrival.elapsed() < Duration::from_millis(120) {
                                link.send(&header, &correction(id, stamp, &values))?;
                            }
                        }
                        None if Arc::strong_count(&latest) == 1 => return Ok(()),
                        None => {}
                    }
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn link_geometry() {
        assert_eq!(
            sample("links 3 0 0.5 0 0.5;1 0 0.5 0.25 0.5").unwrap(),
            (0.0625, 0.5)
        );
        assert_eq!(sample("links 1 0.1 0.5 0.1 0.5").unwrap(), (0., 0.5));
        assert!(sample("links -1 0 0.5 0 0.5").is_err());
    }
    #[test]
    fn rejects_invalid_samples() {
        for s in ["NaN 0.5", "0 0", "0 0.2 extra", "0.51 1", "1", "-0.1 inf"] {
            assert!(sample(s).is_err());
        }
        assert_eq!(sample("-0.02 0.6").unwrap(), (-0.02, 0.6));
    }
    #[test]
    fn tuning_is_allowlisted() {
        for (key, v) in [
            ("ODRV_BAL_EN", "1"),
            ("ODRV_CG_MODE", "2"),
            ("ODRV_BAL_KP", "nan"),
            ("ODRV_BAL_TILT", "0.5"),
        ] {
            assert!(tuning(key, v, 1).is_err());
        }
        assert!(tuning("ODRV_BAL_KP", "1", 1).is_ok());
    }
}
