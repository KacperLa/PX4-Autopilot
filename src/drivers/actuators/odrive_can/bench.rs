//! One-shot test lease. The caller owns safety checks and CAN writes.
#[repr(C)]
#[derive(Default)]
pub struct Bench {
    opened: u64,
    started: u64,
    expires: u64,
    last: u64,
    value: f32,
    motor: u8,
    phase: u8,
    stop: u8,
    reserved: u8,
}

impl Bench {
    fn end(&mut self, reason: u8) {
        if self.phase != 3 {
            self.stop = reason;
            self.phase = 3;
        }
    }

    fn expired(&self, now: u64) -> bool {
        now < self.opened
            || now - self.opened >= 30_000_000
            || (self.started != 0 && (now >= self.expires || now - self.started >= 1_000_000))
    }

    fn request(&mut self, now: u64, stamp: u64, motor: u32, value: f32, lease_ms: u32) {
        if stamp <= self.opened || self.phase == 3 {
            return;
        }
        if self.expired(now) || stamp <= self.last || stamp > now || now - stamp > 100_000 {
            self.end(1);
        } else if motor != self.motor as u32 || !(1..=2).contains(&motor) {
            self.end(2);
        } else if lease_ms == 0 || !value.is_finite() || value <= 0.0 || value > 1.0 {
            self.end(3);
        } else {
            if self.started == 0 {
                self.started = now;
            }
            self.value = value;
            self.last = stamp;
            self.expires = stamp + u64::from(lease_ms.min(200)) * 1000;
            if self.expired(now) {
                self.end(1);
            }
        }
    }

    fn step(&mut self, now: u64, safe: bool, idle: bool, closed: bool) -> u32 {
        if self.phase == 3 {
            return 3;
        }
        if self.expired(now) {
            self.end(1);
        } else if self.started == 0 {
            return 0;
        } else if !safe {
            self.end(4);
        } else {
            match self.phase {
                0 if idle => {
                    self.phase = 1;
                    return 1;
                }
                1 | 2 if closed => {
                    self.phase = 2;
                    return 2;
                }
                1 if idle && now - self.started < 300_000 => return 0,
                _ => self.end(5),
            }
        }
        3
    }
}

// SAFETY: C++ passes a unique, initialized Bench with matching layout.
#[unsafe(no_mangle)]
unsafe extern "C" fn ron_test_request(
    b: &mut Bench,
    now: u64,
    stamp: u64,
    motor: u32,
    value: f32,
    lease_ms: u32,
) {
    b.request(now, stamp, motor, value, lease_ms);
}

#[unsafe(no_mangle)]
unsafe extern "C" fn ron_test_step(
    b: &mut Bench,
    now: u64,
    safe: u32,
    idle: u32,
    closed: u32,
) -> u32 {
    b.step(now, safe != 0, idle != 0, closed != 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ready() -> Bench {
        let mut b = Bench {
            opened: 1,
            motor: 1,
            ..Bench::default()
        };
        b.request(1000, 1000, 1, 0.5, 3000);
        b
    }
    #[test]
    fn transition_and_release() {
        let mut b = ready();
        assert_eq!(b.step(1000, true, true, false), 1);
        assert_eq!(b.step(2000, true, true, false), 0);
        assert_eq!(b.step(3000, true, false, true), 2);
        b.request(4000, 4000, 1, 0., 0);
        assert_eq!(b.step(4000, true, false, true), 3);
        b.request(5000, 5000, 1, 1., 100);
        assert_eq!(b.step(5000, true, true, false), 3);
    }
    #[test]
    fn reject_overlap_invalid_or_stale() {
        for (motor, v, ts) in [
            (2, 1., 2000),
            (1, f32::NAN, 2000),
            (1, -1., 2000),
            (1, 1.01, 2000),
            (1, 1., 1000),
            (1, 1., 3000),
        ] {
            let mut b = ready();
            b.request(2000, ts, motor, v, 100);
            assert_eq!(b.step(2000, true, true, false), 3);
        }
        for t in [201000, 30000001] {
            let mut b = ready();
            b.request(t, t, 1, 1., 100);
            assert_eq!(b.step(t, true, true, false), 3);
        }
    }
    #[test]
    fn no_refresh_past_absolute_limit() {
        let mut b = ready();
        assert_eq!(b.step(1000, true, true, false), 1);
        for n in 1..=10 {
            let now = n * 100000 + 1000;
            b.request(now, now, 1, 1., 3000);
            assert_eq!(b.step(now, true, false, true), if n == 10 { 3 } else { 2 });
        }
    }
    #[test]
    fn loss_of_permission_or_feedback_latches() {
        for safe in [true, false] {
            let mut b = ready();
            b.step(1000, true, true, false);
            b.step(2000, true, false, true);
            assert_eq!(b.step(3000, safe, true, false), 3);
            assert_eq!(b.step(4000, true, false, true), 3);
        }
        let mut b = ready();
        assert_eq!(b.step(1000, false, true, false), 3);
    }
}
