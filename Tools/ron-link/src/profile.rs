//! A profile contains only numeric tuning values. No enable, direction, mode or arm fields.
use super::*;
use std::{fmt::Write, fs, io::Write as IoWrite};

const KEYS: [&str; 9] = [
    "ODRV_BAL_KP",
    "ODRV_BAL_KD",
    "ODRV_BAL_KV",
    "ODRV_BAL_KY",
    "ODRV_BAL_TRIM",
    "ODRV_BAL_TILT",
    "ODRV_BAL_RATE",
    "ODRV_CG_MAX",
    "ODRV_CG_SLEW",
];

fn parse(body: &str, id: u8) -> Result<Vec<PARAM_SET_DATA>> {
    let rows: Vec<_> = body.lines().collect();
    ensure!(rows.len() == KEYS.len(), "incomplete profile");
    KEYS.iter()
        .zip(rows)
        .map(|(&key, row)| {
            let (name, value) = row.split_once('=').context("profile syntax")?;
            ensure!(name == key, "expected {key}");
            tuning(key, value, id)
        })
        .collect()
}

pub fn run(
    link: &dyn MavConnection<MavMessage>,
    header: MavHeader,
    action: &str,
    path: &str,
) -> Result<()> {
    let id = header.system_id;
    let desired = if action == "save" {
        None
    } else {
        Some(parse(&fs::read_to_string(path)?, id)?)
    };
    std::thread::spawn(|| {
        std::thread::sleep(Duration::from_secs(30));
        eprintln!("Profile timeout. Restore can be partial. Inspect parameters before use.");
        std::process::exit(2);
    });
    eprintln!("profile {action} ready");
    let mut stamp = 0;
    let mut seen = None;
    let mut output = String::new();
    for (index, key) in KEYS.iter().copied().enumerate() {
        let mut pending = false;
        let read = PARAM_REQUEST_READ_DATA {
            target_system: id,
            target_component: 1,
            param_index: -1,
            param_id: key.into(),
        };
        loop {
            let (h, msg) = link.recv()?;
            if h.system_id != id || h.component_id != 1 {
                continue;
            }
            match msg {
                MavMessage::HEARTBEAT(b) => {
                    ensure!(
                        !b.base_mode
                            .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED),
                        "armed during profile operation"
                    );
                    seen = Some(Instant::now());
                }
                MavMessage::TUNNEL(t)
                    if t.target_system == id
                        && t.target_component == COMP
                        && t.payload_type
                            == MavTunnelPayloadType::MAV_TUNNEL_PAYLOAD_TYPE_UNKNOWN
                        && t.payload_length == 72
                        && &t.payload[..4] == b"RBS1" =>
                {
                    let next = u64::from_le_bytes(t.payload[4..12].try_into().unwrap());
                    if next <= stamp {
                        continue;
                    }
                    stamp = next;
                    ensure!(
                        t.payload[28] == 0 && t.payload[29] == 0,
                        "disarmed and fault-free driver required"
                    );
                    if action == "restore" {
                        ensure!(t.payload[31] & 4 == 0, "disable balance before restore");
                    }
                    if !pending && seen.is_some_and(|v| v.elapsed() < Duration::from_millis(1500)) {
                        let request = if action == "restore" {
                            MavMessage::PARAM_SET(desired.as_ref().unwrap()[index].clone())
                        } else {
                            MavMessage::PARAM_REQUEST_READ(read.clone())
                        };
                        link.send(&header, &request)?;
                        pending = true;
                    }
                }
                MavMessage::PARAM_VALUE(v) if pending && v.param_id == read.param_id => {
                    ensure!(
                        v.param_type == MavParamType::MAV_PARAM_TYPE_REAL32
                            && v.param_value.is_finite(),
                        "invalid {key}"
                    );
                    let value = v.param_value;
                    writeln!(output, "{key}={value}")?;
                    if let Some(d) = &desired {
                        let expected = d[index].param_value;
                        if expected.to_bits() != value.to_bits() {
                            ensure!(
                                action != "restore",
                                "{key} readback mismatch. Restore may be partial"
                            );
                            println!("{key} current={value} profile={expected}");
                        } else if action == "restore" {
                            eprintln!("verified {key}={value}");
                        }
                    }
                    break;
                }
                _ => {}
            }
        }
    }
    if action == "save" {
        let mut file = fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?;
        file.write_all(output.as_bytes())?;
        file.sync_all()?;
    }
    Ok(())
}

#[test]
fn rejects_incomplete_or_unsafe_profile() {
    assert!(parse("ODRV_BAL_EN=1", 1).is_err());
    let good = "ODRV_BAL_KP=1\nODRV_BAL_KD=1\nODRV_BAL_KV=1\nODRV_BAL_KY=0\nODRV_BAL_TRIM=0\nODRV_BAL_TILT=0.2\nODRV_BAL_RATE=1\nODRV_CG_MAX=0\nODRV_CG_SLEW=0.1";
    assert!(parse(good, 1).is_ok());
    assert!(parse(&good.replace("ODRV_BAL_KP", "ODRV_BAL_EN"), 1).is_err());
    assert!(parse(&good.replace("0.2", "nan"), 1).is_err());
}
