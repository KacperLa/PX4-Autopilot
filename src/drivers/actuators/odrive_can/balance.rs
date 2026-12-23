//! Linear state feedback near upright. No allocator, OS, trigonometry or mutable globals.
//! PX4 body axes are forward/right/down. Axes are ordered right, left.
#![cfg_attr(not(test), no_std)]

mod bench;
pub mod odometry;
#[cfg(ron_hil)]
pub mod hil;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Input {
    // Positive lean and lean rate are forward. Units: rad, rad/s, encoder turns/s.
    lean: f32,
    roll: f32,
    rate: f32,
    yaw_rate: f32,
    right: f32,
    left: f32,
    speed_sp: f32,
    yaw_sp: f32,
    kp: f32,
    kd: f32,
    kv: f32,
    ky: f32,
    trim: f32,
    limit: f32,
    slew: f32,
    speed_limit: f32,
    right_sign: i32,
    left_sign: i32,
    prev_right: f32,
    prev_left: f32,
    dt: f32,
    active: u32,
    tilt: f32,
    rate_limit: f32,
    roll_rate: f32,
    cg: f32,
    reaction: f32,
}

#[repr(C)]
#[derive(Debug, Default, PartialEq)]
pub struct Output {
    right: f32,
    left: f32,
}

fn bound(value: f32, limit: f32) -> f32 {
    if value > limit {
        limit
    } else if value < -limit {
        -limit
    } else {
        value
    }
}

// Select the largest feasible common correction first. Constrain differential
// torque to the intersection of the two per-axis torque and slew envelopes.
fn mix(common: f32, turn: f32, previous: Output, limit: f32, step: f32) -> Output {
    let r_lo = (-limit).max(previous.right - step);
    let r_hi = limit.min(previous.right + step);
    let l_lo = (-limit).max(previous.left - step);
    let l_hi = limit.min(previous.left + step);
    let c = common.max((r_lo + l_lo) * 0.5).min((r_hi + l_hi) * 0.5);
    let d = turn.max(c - r_hi).max(l_lo - c).min(c - r_lo).min(l_hi - c);
    Output {
        right: bound(c - d, limit),
        left: bound(c + d, limit),
    }
}

fn controller(i: &Input) -> Option<Output> {
    let valid_sign = |x: i32| x == 1 || x == -1;
    if !valid_sign(i.right_sign)
        || !valid_sign(i.left_sign)
        || !(i.kp > 0.
            && i.kd > 0.
            && i.kv > 0.
            && i.ky >= 0.
            && i.kp <= 1000.
            && i.kd <= 100.
            && i.kv <= 100.
            && i.ky <= 100.
            && (0.1..=0.35).contains(&i.tilt)
            && (0.5..=5.).contains(&i.rate_limit)
            && i.cg.abs() <= 0.1
            && i.reaction.abs() <= i.limit * 0.25
            && i.limit > 0.
            && i.limit <= 100.
            && i.slew > 0.
            && i.slew <= 1000.
            && i.speed_limit > 0.
            && i.speed_limit <= 100.
            && i.trim.abs() <= 0.15
            && i.dt > 0.
            && i.dt <= 0.012
            && i.active <= 1
            && i.prev_right.abs() <= i.limit
            && i.prev_left.abs() <= i.limit)
    {
        return None;
    }
    let rs = i.right_sign as f32;
    let ls = i.left_sign as f32;
    let lean = i.lean - i.trim;
    let starting = i.active == 0;
    let tilt_limit = if starting { 0.08 } else { i.tilt };
    if !(lean.abs() < tilt_limit
        && i.lean.abs() < i.tilt
        && i.roll.abs() < tilt_limit
        && i.right.abs() < i.speed_limit
        && i.left.abs() < i.speed_limit
        && i.rate.abs() < i.rate_limit
        && i.roll_rate.abs() < i.rate_limit
        && i.yaw_rate.abs() < 6.
        && i.speed_sp.abs() <= i.speed_limit * 0.5
        && i.yaw_sp.abs() <= 2.)
    {
        return None;
    }
    if starting
        && (i.right.abs() > 0.1
            || i.left.abs() > 0.1
            || i.roll_rate.abs() > 0.25
            || i.rate.abs() > 0.25
            || i.yaw_rate.abs() > 0.25
            || i.speed_sp != 0.
            || i.yaw_sp != 0.)
    {
        return None;
    }
    let speed = 0.5 * (i.right * rs + i.left * ls);
    // Positive velocity feedback accelerates the axle under the body to
    // generate a backward lean when moving faster than commanded.
    // Neither dynamic CG nor trim may shift the absolute trip threshold.
    let terms = contributions(i, speed);
    let common = terms.p + terms.d + terms.v + i.reaction;
    let turn = terms.turn;
    if !common.is_finite() || !turn.is_finite() {
        return None;
    }
    if starting {
        return Some(Output::default());
    }
    let prev = Output {
        right: i.prev_right * rs,
        left: i.prev_left * ls,
    };
    let out = mix(common, turn, prev, i.limit, i.dt * i.slew);
    Some(Output {
        right: out.right * rs,
        left: out.left * ls,
    })
}

#[repr(C)]
#[derive(Default)]
pub struct Terms {
    p: f32,
    d: f32,
    v: f32,
    turn: f32,
}

fn contributions(i: &Input, speed: f32) -> Terms {
    Terms {
        p: i.kp * (i.lean - i.trim - i.cg),
        d: i.kd * i.rate,
        v: i.kv * (speed - i.speed_sp),
        turn: i.ky * (i.yaw_sp - i.yaw_rate),
    }
}

// These are robot-level observations. The drive owns motor/encoder diagnostics.
#[repr(C)]
#[derive(Default)]
pub struct Guard {
    saturation_us: u32,
    divergence_us: u32,
    crossing_us: u32,
    crossings: u32,
    side: i32,
    start_speed: f32,
    start_lean: f32,
}

/// # Safety
/// PX4 supplies a validated active or shadow sample and exclusive state.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ron_guard(
    i: &Input,
    g: &mut Guard,
    terms: &mut Terms,
    dt_us: u32,
    sat_ms: u32,
    run_ms: u32,
) -> u32 {
    let speed = 0.5 * (i.right * i.right_sign as f32 + i.left * i.left_sign as f32);
    *terms = contributions(i, speed);
    let error = i.lean - i.trim - i.cg;
    let common = terms.p + terms.d + terms.v + i.reaction;
    let saturated = common.abs() >= i.limit;
    g.saturation_us = if saturated {
        g.saturation_us.saturating_add(dt_us)
    } else {
        0
    };
    // Look for simultaneous body fall and increasing base speed in that
    // direction. A high steady speed or commanded turn alone is insufficient.
    if error.abs() > 0.04
        && error * i.rate > 0.0
        && error * speed > 0.0
        && speed.abs() > i.speed_limit * 0.4
    {
        if g.divergence_us == 0 {
            g.start_speed = speed.abs();
            g.start_lean = error.abs();
        }
        g.divergence_us = g.divergence_us.saturating_add(dt_us);
    } else {
        g.divergence_us = 0;
    }
    let mut runaway = false;
    if g.divergence_us >= run_ms.saturating_mul(1000) {
        runaway =
            speed.abs() > g.start_speed + i.speed_limit * 0.08 && error.abs() > g.start_lean + 0.02;
        g.divergence_us = 0;
    }
    // Hysteresis and timed reversals. Advisory only, since commanded
    // direction changes can look like a poorly damped system.
    g.crossing_us = g.crossing_us.saturating_add(dt_us);
    if g.crossing_us > 400_000 {
        g.crossings = 0;
        g.side = 0;
    }
    let side = if error > 0.035 {
        1
    } else if error < -0.035 {
        -1
    } else {
        0
    };
    if side != 0 && side != g.side {
        if g.side != 0 {
            g.crossings = g.crossings.saturating_add(1);
        }
        g.side = side;
        g.crossing_us = 0;
    }
    u32::from(saturated)
        | (u32::from(g.crossings >= 4) << 1)
        | (u32::from(g.saturation_us >= sat_ms.saturating_mul(1000)) << 2)
        | (u32::from(runaway) << 3)
}

/// # Safety
/// PX4 passes non-aliasing, initialized C records for this call only.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ron_balance_step(i: &Input, out: &mut Output) -> i32 {
    if let Some(command) = controller(i) {
        *out = command;
        1
    } else {
        *out = Output::default();
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> Input {
        Input {
            tilt: 0.35,
            rate_limit: 5.,
            kp: 12.,
            kd: 2.,
            kv: 0.4,
            ky: 0.4,
            limit: 2.,
            slew: 1000.,
            speed_limit: 5.,
            right_sign: 1,
            left_sign: -1,
            dt: 0.004,
            active: 1,
            ..Default::default()
        }
    }
    #[test]
    fn mirrored_wheels_and_yaw() {
        let mut i = sample();
        i.lean = 0.05;
        let a = controller(&i).unwrap();
        assert!(a.right > 0. && a.left == -a.right);
        i.lean = 0.;
        i.yaw_sp = 1.;
        let b = controller(&i).unwrap();
        assert!(b.right < 0. && b.left == b.right);
        i.yaw_sp = 0.;
        i.right = 1.;
        i.left = -1.;
        assert!(controller(&i).unwrap().right > 0.);
    }
    #[test]
    fn balance_has_priority() {
        assert_eq!(
            mix(2., 9., Output::default(), 2., 4.),
            Output {
                right: 2.,
                left: 2.
            }
        );
        assert_eq!(
            mix(1.5, 9., Output::default(), 2., 4.),
            Output {
                right: 1.,
                left: 2.
            }
        );
    }
    #[test]
    fn envelopes_hold_under_reversal() {
        for a in -10..=10 {
            for b in -10..=10 {
                for c in -10..=10 {
                    let prev = Output {
                        right: a as f32 / 10.,
                        left: b as f32 / 10.,
                    };
                    let out = mix(c as f32 * 0.2, -(c as f32), Output { ..prev }, 1., 0.04);
                    assert!(out.right.abs() <= 1. && out.left.abs() <= 1.);
                    assert!(
                        (out.right - prev.right).abs() < 0.04001
                            && (out.left - prev.left).abs() < 0.04001
                    );
                }
            }
        }
    }
    #[test]
    fn reject_invalid_data_and_unconfigured_axes() {
        let i = sample();
        for bad in [
            Input::default(),
            Input { kp: 0., ..i },
            Input { left_sign: 0, ..i },
            Input { dt: 0.02, ..i },
            Input {
                right: f32::NAN,
                ..i
            },
            Input { lean: 0.36, ..i },
            Input { roll: -0.36, ..i },
            Input {
                kd: f32::INFINITY,
                ..i
            },
            Input {
                yaw_sp: f32::NAN,
                ..i
            },
            Input { right: 5., ..i },
            Input {
                active: 0,
                lean: 0.09,
                ..i
            },
            Input {
                active: 0,
                speed_sp: 0.1,
                ..i
            },
        ] {
            let mut out = Output {
                right: 1.,
                left: 1.,
            };
            assert_eq!(unsafe { ron_balance_step(&bad, &mut out) }, 0);
            assert_eq!(out, Output::default());
        }
        assert_eq!(
            controller(&Input {
                active: 0,
                lean: 0.05,
                ..i
            }),
            Some(Output::default())
        );
    }
    #[test]
    fn upright_recovers_in_nominal_linear_model() {
        // Synthetic plant, not Ron gains. x'' = torque, theta'' = 9.81 theta - x''.
        let mut i = Input {
            kp: 40.,
            kd: 10.,
            kv: 2.,
            lean: 0.03,
            ..sample()
        };
        for _ in 0..2500 {
            let out = controller(&i).unwrap();
            i.rate += (9.81 * i.lean - out.right) * i.dt;
            i.lean += i.rate * i.dt;
            i.right += out.right * i.dt;
            i.left = -i.right;
            i.prev_right = out.right;
            i.prev_left = out.left;
        }
        assert!(i.lean.abs() < 0.001 && i.right.abs() < 0.01);
    }
}

#[cfg(test)]
mod physical_tests {
    use super::*;
    #[test]
    fn compensation_cannot_move_tip_limit() {
        let i = Input {
            kp: 10.,
            kd: 1.,
            kv: 1.,
            tilt: 0.30,
            rate_limit: 4.,
            limit: 2.,
            speed_limit: 4.,
            dt: 0.004,
            slew: 500.,
            right_sign: 1,
            left_sign: 1,
            active: 1,
            trim: 0.06,
            cg: 0.08,
            lean: 0.14,
            ..Input::default()
        };
        assert!(controller(&i).unwrap().right.abs() < 1e-5);
        for bad in [
            Input { lean: 0.30, ..i },
            Input { lean: -0.25, ..i },
            Input { roll_rate: 4., ..i },
            Input { cg: f32::NAN, ..i },
            Input { tilt: 0.4, ..i },
            Input { cg: 0.11, ..i },
            Input { kp: 1001., ..i },
        ] {
            assert!(controller(&bad).is_none());
        }
    }
}
