//! Wheel-centre midpoint dead reckoning. No control or actuation authority.
use core::f32::consts::{PI, TAU};
unsafe extern "C" {
    fn sinf(x: f32) -> f32;
    fn cosf(x: f32) -> f32;
}

#[repr(C)]
#[derive(Default, Copy, Clone)]
pub struct Sample {
    pub right_us: u64,
    pub left_us: u64,
    pub imu_us: u64,
    pub right: f32,
    pub left: f32, // raw motor turns (direct drive)
    pub pitch: f32,
    pub yaw: f32, // PX4 FRD, radians
    pub radius: f32,
    pub track: f32,
    pub right_sign: i32,
    pub left_sign: i32,
    pub reset: u32,
    pub healthy: u32,
}

#[repr(C)]
#[derive(Default, Copy, Clone)]
pub struct Pose {
    pub stamp: u64,
    pub origin: u64,
    pub x: f32,
    pub y: f32,
    pub heading: f32,
    pub speed: f32,
    pub rate: f32,
    pub wheel_turn: f32,
    pub residual: f32,
    pub valid: u32,
}

#[repr(C)]
#[derive(Default)]
pub struct State {
    last: Sample,
    pub pose: Pose,
}

fn wrap(x: f32) -> f32 {
    if x > PI {
        x - TAU
    } else if x < -PI {
        x + TAU
    } else {
        x
    }
}

impl State {
    // true means publish (including invalidation). Repeated or incomplete pairs never advance time.
    pub fn update(&mut self, now: u64, s: Sample) -> bool {
        let stamp = s.right_us.max(s.left_us);
        let fresh = |t| t != 0 && t <= now && now - t <= 30_000;
        if s.healthy != 1
            || !fresh(s.right_us)
            || !fresh(s.left_us)
            || !fresh(s.imu_us)
            || !matches!(s.right_sign, -1 | 1)
            || !matches!(s.left_sign, -1 | 1)
            || !s.right.is_finite()
            || !s.left.is_finite()
            || !(s.pitch.abs() < 1.3)
            || !(s.yaw.abs() <= PI)
            || !(0.001..=1.).contains(&s.radius)
            || !(0.01..=2.).contains(&s.track)
        {
            let notify = self.pose.origin != 0;
            *self = Self::default();
            return notify;
        }
        // Wait for a matched pair even when seeding after a gap.
        if s.right_us.abs_diff(s.left_us) > 8_000 || s.imu_us.abs_diff(stamp) > 12_000 {
            return false;
        }
        let a = self.last;
        let p = &mut self.pose;
        let seed = |p: &mut Pose| {
            *p = Pose {
                origin: stamp,
                stamp,
                ..Pose::default()
            }
        };
        if p.origin == 0
            || s.reset != a.reset
            || s.radius != a.radius
            || s.track != a.track
            || s.right_sign != a.right_sign
            || s.left_sign != a.left_sign
            || s.right_us < a.right_us
            || s.left_us < a.left_us
            || s.imu_us < a.imu_us
            || stamp.saturating_sub(p.stamp) > 30_000
        {
            self.last = s;
            seed(p);
            return true;
        }
        if s.right_us == a.right_us || s.left_us == a.left_us || s.imu_us == a.imu_us {
            return false;
        }
        self.last = s;
        let dt = (stamp - p.stamp) as f32 * 1e-6;
        let r = (s.right - a.right) * s.right_sign as f32;
        let l = (s.left - a.left) * s.left_sign as f32;
        let turn = wrap(a.yaw - s.yaw); // clockwise FRD to counterclockwise FLU
        let lean = a.pitch - s.pitch; // encoder measures wheel angle relative to the tilting body
        if r.abs() > 100. * (s.right_us - a.right_us) as f32 * 1e-6 + 0.005
            || l.abs() > 100. * (s.left_us - a.left_us) as f32 * 1e-6 + 0.005
            || turn.abs() > 0.5
            || lean.abs() > 0.5
        {
            seed(p);
            return true;
        }
        let travel = s.radius * (PI * (r + l) + lean);
        let half = turn * 0.5;
        // Midpoint arc with the small-angle limit of sin(x)/x.
        let chord = travel
            * if half.abs() < 0.001 {
                1. - half * half / 6.
            } else {
                (unsafe { sinf(half) }) / half
            };
        let mid = p.heading + half;
        p.x += chord * unsafe { cosf(mid) };
        p.y += chord * unsafe { sinf(mid) };
        p.heading = wrap(p.heading + turn);
        p.speed = travel / dt;
        p.rate = turn / dt;
        p.wheel_turn = s.radius * TAU * (r - l) / s.track;
        p.residual = p.wheel_turn - turn;
        p.stamp = stamp;
        p.valid = 1;
        true
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn ron_odom_update(state: &mut State, now: u64, s: &Sample) -> u32 {
    state.update(now, *s) as u32
}

const _: () =
    assert!(size_of::<Sample>() == 64 && size_of::<Pose>() == 48 && size_of::<State>() == 112);

#[cfg(test)]
mod tests {
    use super::*;
    fn frame(n: u64) -> Sample {
        let us = 1 + 4000 * n;
        Sample {
            right_us: us,
            left_us: us,
            imu_us: us,
            right_sign: 1,
            left_sign: -1,
            radius: 0.0885,
            track: 0.235,
            healthy: 1,
            ..Default::default()
        }
    }
    fn step(d: &mut State, s: Sample) -> bool {
        d.update(s.imu_us, s)
    }

    #[test]
    fn tilt_with_stationary_axle() {
        let mut d = State::default();
        step(&mut d, frame(0));
        let a = 0.12;
        step(
            &mut d,
            Sample {
                pitch: -a,
                right: -a / TAU,
                left: a / TAU,
                ..frame(1)
            },
        );
        assert_eq!(d.pose.valid, 1);
        assert!(d.pose.x.abs() < 1e-7 && d.pose.speed.abs() < 1e-5);
    }
    #[test]
    fn start_offset_and_reverse() {
        let mut d = State::default();
        step(
            &mut d,
            Sample {
                right: 15.,
                left: 9.,
                ..frame(0)
            },
        );
        assert_eq!(d.pose.valid, 0);
        step(
            &mut d,
            Sample {
                right: 15.1,
                left: 8.9,
                ..frame(1)
            },
        );
        assert!((d.pose.x - TAU * 0.0885 * 0.1).abs() < 1e-6);
        step(
            &mut d,
            Sample {
                right: 15.,
                left: 9.,
                ..frame(2)
            },
        );
        assert!(d.pose.x.abs() < 1e-6 && d.pose.speed < 0.);
    }
    #[test]
    fn left_turn_across_yaw_wrap() {
        let mut d = State::default();
        step(
            &mut d,
            Sample {
                yaw: -PI + 0.05,
                ..frame(0)
            },
        );
        let t = 0.1 * 0.1175 / (TAU * 0.0885);
        step(
            &mut d,
            Sample {
                yaw: PI - 0.05,
                right: t,
                left: t,
                ..frame(1)
            },
        );
        assert!(
            d.pose.x.abs() < 1e-7
                && (d.pose.heading - 0.1).abs() < 1e-6
                && d.pose.residual.abs() < 1e-6
        );
    }
    #[test]
    fn missing_wheel_stale_reset_and_discontinuity() {
        let mut d = State::default();
        assert!(!step(
            &mut d,
            Sample {
                left_us: 1,
                ..frame(4)
            }
        ));
        assert_eq!(d.pose.origin, 0);
        step(&mut d, frame(0));
        assert!(!step(
            &mut d,
            Sample {
                left_us: 1,
                ..frame(1)
            }
        ));
        assert!(step(&mut d, frame(2)));
        assert_eq!(d.pose.valid, 1);
        assert!(step(
            &mut d,
            Sample {
                left_us: 1,
                ..frame(10)
            }
        ));
        assert_eq!(d.pose.valid, 0);
        step(&mut d, frame(11));
        assert_eq!(d.pose.origin, 44001);
        step(&mut d, frame(12));
        for s in [
            Sample {
                reset: 1,
                ..frame(13)
            },
            frame(14),
            Sample {
                right: 40.,
                ..frame(15)
            },
            Sample {
                left: f32::NAN,
                ..frame(16)
            },
        ] {
            assert!(step(&mut d, s));
            assert_eq!(d.pose.valid, 0);
        }
    }
}
