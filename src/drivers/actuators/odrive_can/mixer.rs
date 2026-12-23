//! Common effort takes precedence over steering. Inputs are in motor Nm.
use super::{Effort, Input, Output};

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
pub(super) fn mix(common: f32, turn: f32, previous: Output, limit: f32, step: f32) -> Output {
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

pub(super) fn allocate(i: &Input, demand: Effort) -> Option<Output> {
    let Effort { common, turn } = demand;
    if !common.is_finite()
        || !turn.is_finite()
        || !matches!(i.right_sign, -1 | 1)
        || !matches!(i.left_sign, -1 | 1)
        || !(i.limit > 0.
            && i.limit <= 100.
            && i.slew > 0.
            && i.slew <= 1000.
            && i.prev_right.abs() <= i.limit
            && i.prev_left.abs() <= i.limit
            && i.dt > 0.
            && i.dt <= 0.012
            && i.active <= 1)
    {
        return None;
    }
    let rs = i.right_sign as f32;
    let ls = i.left_sign as f32;
    let starting = i.active == 0;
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
