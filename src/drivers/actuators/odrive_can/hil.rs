//! Simulation-only ABI on little-endian ARM. No motor or device access.
use super::*;

#[repr(C)]
#[derive(Default)]
pub struct Sample {
    pub magic: [u8; 4],
    pub seq: u32,
    pub lean: f32,
    pub rate: f32,
    pub roll: f32,
    pub roll_rate: f32,
    pub yaw_rate: f32,
    pub right: f32,
    pub left: f32,
    pub cg: f32,
    pub speed: f32,
    pub yaw: f32,
    pub inhibit: u32,
}
#[repr(C)]
#[derive(Default, Clone, Copy)]
pub struct Reply {
    pub magic: [u8; 4],
    pub seq: u32,
    pub right: f32,
    pub left: f32,
    pub trip: u32,
    pub warnings: u32,
    pub p: f32,
    pub d: f32,
    pub v: f32,
    pub turn: f32,
}
#[repr(C)]
#[derive(Default)]
pub struct Loop {
    guard: Guard,
    prev: Reply,
}
const _: () =
    assert!(size_of::<Sample>() == 52 && size_of::<Reply>() == 40 && size_of::<Loop>() == 68);

impl Loop {
    pub fn update(&mut self, s: &Sample) -> Reply {
        // Standalone host regression fixture only. Unified PX4 owns its cycle in RonController.
        let fixture = Input {
            kp: 56.,
            kd: 10.,
            kv: 4.,
            ky: 0.5,
            limit: 8.,
            slew: 250.,
            speed_limit: 6.,
            right_sign: 1,
            left_sign: -1,
            tilt: 0.30,
            rate_limit: 4.,
            ..Input::default()
        };
        self.run(s, &fixture, 300, 200, |i, out| unsafe {
            ron_balance_step(i, out) != 0
        })
    }

    fn run(
        &mut self,
        s: &Sample,
        tuning: &Input,
        sat_ms: u32,
        run_ms: u32,
        step: impl FnOnce(&Input, &mut Output) -> bool,
    ) -> Reply {
        let mut r = Reply {
            magic: *b"RHO1",
            seq: s.seq,
            ..Reply::default()
        };
        if s.seq == 0 {
            *self = Self::default();
        }
        let i = Input {
            lean: s.lean,
            rate: s.rate,
            roll: s.roll,
            roll_rate: s.roll_rate,
            yaw_rate: s.yaw_rate,
            right: s.right,
            left: s.left,
            cg: s.cg,
            speed_sp: s.speed,
            yaw_sp: s.yaw,
            dt: 0.004,
            active: u32::from(s.seq != 0),
            prev_right: self.prev.right,
            prev_left: self.prev.left,
            ..*tuning
        };
        let mut out = Output::default();
        let mut t = Terms::default();
        if self.prev.trip != 0 {
            r.trip = self.prev.trip;
        } else if s.magic != *b"RHI1"
            || (s.seq != 0
                && (self.prev.magic != r.magic || self.prev.seq.checked_add(1) != Some(s.seq)))
        {
            r.trip = 1;
        } else if s.inhibit != 0 {
            r.trip = 2;
        } else if !step(&i, &mut out) {
            r.trip = 3;
        } else {
            r.warnings = unsafe { ron_guard(&i, &mut self.guard, &mut t, 4000, sat_ms, run_ms) };
            r.p = t.p;
            r.d = t.d;
            r.v = t.v;
            r.turn = t.turn;
            if r.warnings & 12 != 0 {
                r.trip = 4;
            } else {
                r.right = out.right;
                r.left = out.left;
            }
        }
        self.prev = r;
        r
    }
}

/// # Safety
/// Caller provides aligned, non-overlapping little-endian records of the asserted sizes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ron_hil_step(state: &mut Loop, input: &Sample, output: &mut Reply) {
    *output = state.update(input);
}

// Advisory bits only in the virtual CAN reply. No effect on torque, trip or
// physical control. Thresholds are experimental for Ron's simulation fixture.
/// # Safety
/// Caller owns three zeroed dwell counters and aligned sample/reply storage.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ron_advisory(
    dwell: &mut [u32; 3],
    s: &Sample,
    r: &Reply,
    radius: f32,
    track: f32,
    rs: i32,
    ls: i32,
) -> u32 {
    let mut bits = 0;
    if !(radius > 0.
        && track > 0.
        && radius.is_finite()
        && track.is_finite()
        && matches!(rs, -1 | 1)
        && matches!(ls, -1 | 1))
    {
        *dwell = [0; 3];
        return 0;
    }
    let expected =
        -(s.right * rs as f32 - s.left * ls as f32) * (core::f32::consts::TAU * radius / track);
    let blocked = |this: f32, other: f32, effort: f32| {
        s.yaw.abs() < 0.15
            && (s.yaw_rate - s.yaw).abs() > 0.45
            && this.abs() < 0.025
            && other.abs() > 0.12
            && effort.abs() > 0.15
    };
    let tests = [
        blocked(s.right, s.left, r.right),
        blocked(s.left, s.right, r.left),
        (s.yaw_rate - expected).abs() > 0.45,
    ];
    for (i, count) in dwell.iter_mut().enumerate() {
        *count = if s.seq != 0 && r.trip == 0 && tests[i] {
            count.saturating_add(1)
        } else {
            0
        };
        if *count >= 25 {
            bits |= 1 << (8 + i);
        }
    }
    bits
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn loss_and_inhibit_latch_until_reset() {
        let mut l = Loop::default();
        let mut s = Sample {
            magic: *b"RHI1",
            lean: 0.02,
            ..Default::default()
        };
        assert_eq!(l.update(&s).right, 0.);
        s.seq = 1;
        let r = l.update(&s);
        assert!(r.right > 0. && r.left < 0.);
        s.seq = 3;
        assert_eq!(l.update(&s).trip, 1);
        s.seq = 4;
        assert_eq!(l.update(&s).right, 0.);
        s.seq = 0;
        assert_eq!(l.update(&s).trip, 0);
        s.seq = 1;
        s.inhibit = 1;
        assert_eq!(l.update(&s).trip, 2);
    }
}
