// Bit assignments from ODrive fw-v0.5.6 Firmware/odrive-interface.yaml.
const AXIS: &[(u8, &str)] = &[
    (0, "INVALID_STATE"),
    (6, "MOTOR_FAILED"),
    (7, "SENSORLESS_ESTIMATOR_FAILED"),
    (8, "ENCODER_FAILED"),
    (9, "CONTROLLER_FAILED"),
    (11, "WATCHDOG_TIMER_EXPIRED"),
    (12, "MIN_ENDSTOP_PRESSED"),
    (13, "MAX_ENDSTOP_PRESSED"),
    (14, "ESTOP_REQUESTED"),
    (17, "HOMING_WITHOUT_ENDSTOP"),
    (18, "OVER_TEMP"),
    (19, "UNKNOWN_POSITION"),
];
const MOTOR: &[(u8, &str)] = &[
    (0, "PHASE_RESISTANCE_OUT_OF_RANGE"),
    (1, "PHASE_INDUCTANCE_OUT_OF_RANGE"),
    (3, "DRV_FAULT"),
    (4, "CONTROL_DEADLINE_MISSED"),
    (7, "MODULATION_MAGNITUDE"),
    (10, "CURRENT_SENSE_SATURATION"),
    (12, "CURRENT_LIMIT_VIOLATION"),
    (16, "MODULATION_IS_NAN"),
    (17, "MOTOR_THERMISTOR_OVER_TEMP"),
    (18, "FET_THERMISTOR_OVER_TEMP"),
    (19, "TIMER_UPDATE_MISSED"),
    (20, "CURRENT_MEASUREMENT_UNAVAILABLE"),
    (21, "CONTROLLER_FAILED"),
    (22, "I_BUS_OUT_OF_RANGE"),
    (23, "BRAKE_RESISTOR_DISARMED"),
    (24, "SYSTEM_LEVEL"),
    (25, "BAD_TIMING"),
    (26, "UNKNOWN_PHASE_ESTIMATE"),
    (27, "UNKNOWN_PHASE_VEL"),
    (28, "UNKNOWN_TORQUE"),
    (29, "UNKNOWN_CURRENT_COMMAND"),
    (30, "UNKNOWN_CURRENT_MEASUREMENT"),
    (31, "UNKNOWN_VBUS_VOLTAGE"),
    (32, "UNKNOWN_VOLTAGE_COMMAND"),
    (33, "UNKNOWN_GAINS"),
    (34, "CONTROLLER_INITIALIZING"),
    (35, "UNBALANCED_PHASES"),
];
const ENCODER: &[(u8, &str)] = &[
    (0, "UNSTABLE_GAIN"),
    (1, "CPR_POLEPAIRS_MISMATCH"),
    (2, "NO_RESPONSE"),
    (3, "UNSUPPORTED_ENCODER_MODE"),
    (4, "ILLEGAL_HALL_STATE"),
    (5, "INDEX_NOT_FOUND_YET"),
    (6, "ABS_SPI_TIMEOUT"),
    (7, "ABS_SPI_COM_FAIL"),
    (8, "ABS_SPI_NOT_READY"),
    (9, "HALL_NOT_CALIBRATED_YET"),
];
const CONTROLLER: &[(u8, &str)] = &[
    (0, "OVERSPEED"),
    (1, "INVALID_INPUT_MODE"),
    (2, "UNSTABLE_GAIN"),
    (3, "INVALID_MIRROR_AXIS"),
    (4, "INVALID_LOAD_ENCODER"),
    (5, "INVALID_ESTIMATE"),
    (6, "INVALID_CIRCULAR_RANGE"),
    (7, "SPINOUT_DETECTED"),
];
use crate::{MavMessage, TUNNEL_DATA};
use anyhow::{Result, ensure};

pub const HEADER: &str = "stamp_us,wheel,node,state,heartbeat_ms,encoder_ms,bus_ms,volts,amps,temp_C,flags,axis,motor,encoder,controller,incidents,last_incident_us,last_flags,last_axis,last_motor,last_encoder,last_controller,rx,tx,rx_errors,tx_errors,driver_state,fault,last_fault,last_fault_us,clear_ready,clear_result";
fn decode(raw: u64, table: &[(u8, &str)]) -> String {
    let mut remaining = raw;
    let mut labels = vec![format!("{raw:#x}")];
    for &(bit, name) in table {
        if raw & (1 << bit) != 0 {
            labels.push(name.into());
            remaining &= !(1 << bit);
        }
    }
    if remaining != 0 {
        labels.push(format!("UNKNOWN_{remaining:#x}"));
    }
    labels.join("|")
}
const FLAGS: &[(u8, &str)] = &[(0, "MOTOR"), (1, "ENCODER"), (2, "CONTROLLER")];

pub struct Report {
    pub stamp: u64,
    pub echo: u64,
    pub result: u8,
    pub side: usize,
    pub ready: bool,
    pub nodes: [u8; 2],
    pub csv: String,
}
impl Report {
    pub fn parse(p: &[u8]) -> Result<Self> {
        ensure!(
            p.len() == 120 && &p[..4] == b"ROD1" && p[110] < 2,
            "invalid drive report"
        );
        let u64_at = |n| u64::from_le_bytes(p[n..n + 8].try_into().unwrap());
        let u32_at = |n| u32::from_le_bytes(p[n..n + 4].try_into().unwrap());
        let age = |n| match u16::from_le_bytes(p[n..n + 2].try_into().unwrap()) {
            u16::MAX => "NA".into(),
            a => a.to_string(),
        };
        let valid = p[115];
        let field = |mask: u8, s: String| if valid & mask != 0 { s } else { "NA".into() };
        let reading = |n| {
            let v = f32::from_bits(u32_at(n));
            if v.is_finite() {
                field(16, v.to_string())
            } else {
                "NA".into()
            }
        };
        let side = usize::from(p[110]);
        let nodes = [p[111], p[112]];
        let stamp = u64_at(4);
        // Dedicated recovery reports FaultLatched (3) until both axes confirm idle.
        let ready = matches!((p[119], p[118]), (128, 0) | (131, 3))
            && valid & 8 != 0
            && p[113] == 1
            && nodes[0] < 63
            && nodes[1] < 63
            && nodes[0] != nodes[1];
        let history = |n, table| decode(u64::from(u32_at(n)), table);
        let last_detail = |mask, raw, table| {
            if raw == 0 && (p[114] >> 4) & mask != 0 {
                "UNRESOLVED".into()
            } else {
                decode(raw, table)
            }
        };
        let csv = [
            stamp.to_string(),
            ["right", "left"][side].into(),
            nodes[side].to_string(),
            field(8, p[113].to_string()),
            age(104),
            age(106),
            age(108),
            reading(96),
            reading(100),
            "NA".into(),
            field(8, decode(u64::from(p[114] & 15), FLAGS)),
            field(8, history(52, AXIS)),
            field(1, decode(u64_at(36), MOTOR)),
            field(2, history(56, ENCODER)),
            field(4, history(60, CONTROLLER)),
            u32_at(76).to_string(),
            u64_at(28).to_string(),
            decode(u64::from(p[114] >> 4), FLAGS),
            history(64, AXIS),
            last_detail(1, u64_at(44), MOTOR),
            last_detail(2, u64::from(u32_at(68)), ENCODER),
            last_detail(4, u64::from(u32_at(72)), CONTROLLER),
            u32_at(80).to_string(),
            u32_at(84).to_string(),
            u32_at(88).to_string(),
            u32_at(92).to_string(),
            (p[119] & 127).to_string(),
            p[118].to_string(),
            p[117].to_string(),
            u64_at(20).to_string(),
            ready.to_string(),
            p[116].to_string(),
        ]
        .join(",");
        Ok(Self {
            stamp,
            echo: u64_at(12),
            result: p[116],
            side,
            ready,
            nodes,
            csv,
        })
    }

    pub fn clear(&self, id: u8) -> Result<MavMessage> {
        ensure!(
            self.ready && self.stamp > 0,
            "clear blocked by PX4 or invalid nodes"
        );
        let mut t = TUNNEL_DATA {
            target_system: id,
            target_component: 1,
            payload_length: 14,
            ..Default::default()
        };
        t.payload[..4].copy_from_slice(b"RCL1");
        t.payload[4..12].copy_from_slice(&self.stamp.to_le_bytes());
        t.payload[12..14].copy_from_slice(&self.nodes);
        Ok(MavMessage::TUNNEL(t))
    }
}

/// Fail closed if a pre-clear diagnostic record cannot be persisted.
pub fn archive(right: &Report, left: &Report) -> Result<()> {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    use std::time::{SystemTime, UNIX_EPOCH};
    let dir =
        std::path::PathBuf::from(std::env::var("HOME")?).join(".local/state/ron-px4/recovery");
    std::fs::create_dir_all(&dir)?;
    let path = dir.join(format!(
        "{}.csv",
        SystemTime::now().duration_since(UNIX_EPOCH)?.as_nanos()
    ));
    let mut file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(&path)?;
    writeln!(file, "{HEADER}\n{}\n{}", right.csv, left.csv)?;
    file.sync_all()?;
    eprintln!("Saved pre-clear diagnostics to {}", path.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn recovery_requires_explicit_readiness_and_idle() {
        let mut p = [0u8; 120];
        p[..4].copy_from_slice(b"ROD1");
        p[4] = 22;
        p[112] = 1;
        p[113] = 1;
        p[115] = 8;
        p[118] = 3;
        p[119] = 131;
        assert!(Report::parse(&p).unwrap().clear(1).is_ok());
        for (offset, value) in [(113, 8), (115, 0), (118, 1), (119, 3), (119, 130), (112, 0)] {
            let mut bad = p;
            bad[offset] = value;
            assert!(Report::parse(&bad).unwrap().clear(1).is_err());
        }
    }
    #[test]
    fn errors() {
        assert_eq!(
            decode(1 << 35 | 8, MOTOR),
            "0x800000008|DRV_FAULT|UNBALANCED_PHASES"
        );
        assert!(decode(1 << 31, ENCODER).contains("UNKNOWN_"));
        assert!(decode(1 << 7, CONTROLLER).contains("SPINOUT_DETECTED"));
        assert!(decode(1 << 11, AXIS).contains("WATCHDOG_TIMER_EXPIRED"));
    }
    #[test]
    fn stale_fields_and_invalid_side() {
        let mut p = [0u8; 120];
        p[..4].copy_from_slice(b"ROD1");
        p[56] = 4;
        p[114] = 32;
        let r = Report::parse(&p).unwrap();
        assert!(!r.csv.contains("NO_RESPONSE"));
        assert!(r.csv.contains("UNRESOLVED"));
        assert_eq!(r.csv.split(',').count(), HEADER.split(',').count());
        assert!(r.clear(1).is_err());
        p[110] = 2;
        assert!(Report::parse(&p).is_err());
        assert!(Report::parse(&p[..119]).is_err());
    }
}
