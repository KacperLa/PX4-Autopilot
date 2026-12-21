use anyhow::{Result, ensure};
pub const HEADER: &str = "stamp_us,interval_us,work_us,peak_work_us,late_ticks,attitude_age_us,rate_age_us,inhibits,saturation_ms,lean,roll,pitch_rate,right_speed,left_speed,p,d,v,turn,reaction,right_request,left_request,right_sent,left_sent,speed_sp,yaw_sp,payload_kg,confidence,cg_velocity,phase,warnings,fault,valid,blocked_by";
const PHASES: [&str; 7] = [
    "boot",
    "disarmed",
    "shadow",
    "ready",
    "entering",
    "balancing",
    "fault",
];
const BLOCKS: [&str; 11] = [
    "disabled",
    "settings",
    "feedback_or_timing",
    "attitude",
    "envelope",
    "axes_not_idle",
    "dwell",
    "commander",
    "mode",
    "safety",
    "kill",
];
pub fn row(p: &[u8]) -> Result<(u64, String)> {
    ensure!(p.len() == 124 && &p[..4] == b"RBT1", "bad trace format");
    let stamp = u64::from_le_bytes(p[4..12].try_into()?);
    let word = |n| u32::from_le_bytes(p[n..n + 4].try_into().unwrap());
    let mut row = vec![stamp.to_string()];
    for n in (12..44).step_by(4) {
        row.push(word(n).to_string());
    }
    for n in (44..120).step_by(4) {
        row.push(f32::from_bits(word(n)).to_string());
    }
    row.push(
        PHASES
            .get(p[120] as usize)
            .unwrap_or(&"unknown")
            .to_string(),
    );
    for v in &p[121..124] {
        row.push(v.to_string());
    }
    let blocks = word(36);
    row.push(
        BLOCKS
            .iter()
            .enumerate()
            .filter_map(|(bit, &s)| (blocks & (1 << bit) != 0).then_some(s))
            .collect::<Vec<_>>()
            .join("|"),
    );
    Ok((stamp, row.join(",")))
}

#[test]
fn layout() {
    let mut p = [0; 124];
    p[..4].copy_from_slice(b"RBT1");
    p[120] = 2;
    p[36] = 5;
    let (_, s) = row(&p).unwrap();
    assert!(s.contains("shadow,0,0,0,disabled|feedback_or_timing"));
    assert_eq!(s.split(',').count(), HEADER.split(',').count());
}

/// Passive bench observation, never emits an actuator or arming request.
#[derive(Default)]
pub struct Direction {
    last: u64,
    samples: u8,
}
impl Direction {
    pub fn check(&mut self, p: &[u8], left: bool) -> Result<bool> {
        ensure!(
            p.len() == 124 && p[120] == 2 && p[122] == 0 && p[123] == 1,
            "valid disarmed shadow mode required"
        );
        let value = |n| f32::from_le_bytes(p[n..n + 4].try_into().unwrap());
        let inhibits = u32::from_le_bytes(p[36..40].try_into()?);
        ensure!(
            inhibits & 32 == 0 && value(92) == 0. && value(96) == 0.,
            "require both axes idle and no torque command"
        );
        let stamp = u64::from_le_bytes(p[4..12].try_into()?);
        let (test, other) = if left {
            (value(60), value(56))
        } else {
            (value(56), value(60))
        };
        ensure!(other.abs() < 0.05, "other wheel moved, verify node mapping");
        ensure!(test >= -0.05, "reverse sign detected");
        if stamp <= self.last || stamp - self.last > 500_000 || test < 0.05 {
            self.samples = 0;
        }
        self.last = stamp;
        if test >= 0.05 {
            self.samples = self.samples.saturating_add(1);
        }
        Ok(self.samples >= 3)
    }
}

#[test]
fn passive_direction_check() {
    let mut d = Direction::default();
    let mut p = [0; 124];
    p[120] = 2;
    p[123] = 1;
    p[56..60].copy_from_slice(&0.2f32.to_le_bytes());
    for n in 1..=3 {
        p[4] = n;
        assert_eq!(d.check(&p, false).unwrap(), n == 3);
    }
    assert!(d.check(&p, true).is_err());
    p[120] = 5;
    assert!(d.check(&p, false).is_err());
}
