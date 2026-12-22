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
            kp: 56.,
            kd: 10.,
            kv: 4.,
            ky: 0.5,
            limit: 8.,
            slew: 250.,
            speed_limit: 6.,
            right_sign: 1,
            left_sign: -1,
            dt: 0.004,
            active: u32::from(s.seq != 0),
            tilt: 0.30,
            rate_limit: 4.,
            prev_right: self.prev.right,
            prev_left: self.prev.left,
            ..Input::default()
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
        } else if unsafe { ron_balance_step(&i, &mut out) } == 0 {
            r.trip = 3;
        } else {
            r.warnings = unsafe { ron_guard(&i, &mut self.guard, &mut t, 4000, 300, 200) };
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
