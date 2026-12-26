//! EV4 moving lead0 feedforward. Mirrors lead_margin.py (carrot-wip 7c927b5a0c).
use crate::lead::Lead;

#[derive(Default)]
pub(super) struct LeadMargin {
    track: Option<i32>,
    first: u64,
    last: u64,
    trim: f64,
    previous_target: f64,
}

impl LeadMargin {
    pub(super) fn step(
        &mut self,
        stamp: u64,
        target: f64,
        lead: &Lead,
        ego: f64,
        desired: f64,
        minimum: f64,
    ) -> f64 {
        if !(stamp != 0
            && lead.status
            && lead.radar
            && lead.radar_track_id >= 0
            && [
                target,
                ego,
                desired,
                minimum,
                lead.d_rel,
                lead.v_rel,
                lead.y_rel,
                lead.v_lead,
            ]
            .into_iter()
            .all(f64::is_finite)
            && ego > 4.
            && ego < 22.
            && lead.d_rel > 3.
            && lead.d_rel < 55.
            && desired > 4.
            && desired < 65.
            && lead.y_rel.abs() < 1.2
            && lead.v_lead > 0.25
            && ego + lead.v_rel > 0.25)
        {
            *self = Self::default();
            return target;
        }
        let elapsed = stamp
            .checked_sub(self.last)
            .and_then(|dt| u32::try_from(dt).ok());
        let Some(ns) =
            elapsed.filter(|&dt| self.track == Some(lead.radar_track_id) && dt <= 150_000_000)
        else {
            *self = Self {
                track: Some(lead.radar_track_id),
                first: stamp,
                last: stamp,
                trim: 0.,
                previous_target: target,
            };
            return target;
        };
        // Fast planner ticks can share a radar scan. Only new scans charge the ramp.
        let dt = f64::from(ns) * 1e-9;
        self.last = stamp;
        // Use only what remains of the upstream ramp after accounting
        // for a falling base acceleration. Do not delay release.
        let rise = (0.07 * dt).min((0.35 * dt - (self.previous_target - target)).max(0.));
        self.previous_target = target;
        if target >= 0. {
            self.trim = 0.;
            return target;
        }
        let deficit = (desired - lead.d_rel - 0.25).max(0.);
        let closing = (-lead.v_rel - 0.20).max(0.);
        let request = if stamp - self.first >= 500_000_000 {
            0.45_f64.min(0.105 * deficit).min(0.75 * closing) * ((target + 1.8) / 0.8).clamp(0., 1.)
        } else {
            0.
        };
        // One fifth of the upstream trim and slew rates. Bound immediate
        // release on signal loss. Taper at the lane boundary and near zero.
        self.trim = (self.trim - 0.11 * dt).max((request * 0.2).min(self.trim + rise));
        let lateral_cap = 0.09 * ((1.2 - lead.y_rel.abs()) / 0.6).min(1.);
        self.trim = self
            .trim
            .min(lateral_cap)
            .min(-target * 0.25)
            .min((target - minimum.max(-1.8)).max(0.));
        target - self.trim
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const DT: u64 = 50_000_000;
    fn lead() -> Lead {
        Lead {
            status: true,
            radar: true,
            radar_track_id: 3,
            d_rel: 15.,
            v_rel: -2.,
            v_lead: 15.,
            y_rel: -0.2,
            ..Default::default()
        }
    }

    #[test]
    fn does_not_stack_the_ramp_on_top_of_increasing_braking() {
        let mut gate = LeadMargin::default();
        let t = lead();
        let mut step = |n: u64, target| gate.step(n * DT, target, &t, 17., 21., -3.);
        for n in 1..11 {
            step(n, -0.8);
        }
        assert_eq!(step(11, -0.83), -0.83);
        assert!((step(12, -0.846) + 0.8475).abs() < 1e-9);
        assert!((step(13, -1.) + 1.0015).abs() < 1e-9);
        assert_eq!(step(0, -1.), -1.);
    }

    #[test]
    fn tracks_elapsed_time_at_radar_rate_and_respects_limits() {
        let mut gate = LeadMargin::default();
        let t = lead();
        let mut step =
            |n: u64, target, desired, minimum| gate.step(n * DT, target, &t, 17., desired, minimum);
        for n in 1..11 {
            assert_eq!(step(n, -0.8, 21., -3.), -0.8);
        }
        for _ in 0..20 {
            assert!((step(11, -0.8, 21., -3.) + 0.8035).abs() < 1e-9);
        }
        for n in 12..42 {
            step(n, -0.8, 21., -3.);
        }
        assert!((step(42, -0.8, 21., -3.) + 0.89).abs() < 1e-9);
        assert!((step(43, -0.8, 14., -3.) + 0.8845).abs() < 1e-9);
        assert_eq!(step(44, -0.8, 21., -0.85), -0.85);
        assert!((step(45, -0.8, 21., -3.) + 0.8535).abs() < 1e-9);
        assert_eq!(step(46, -2.2, 21., -3.), -2.2);
        assert_eq!(step(47, 0.1, 21., -3.), 0.1);
    }

    #[test]
    fn no_charge_after_signal_loss_track_switch_or_clock_jump() {
        let t = lead();
        for (stamp, sample, minimum) in [
            (0, t, -2.),
            (17 * DT, t, f64::NAN),
            (13 * DT, t, -2.),
            (19 * DT + 1, t, -2.),
            (
                17 * DT,
                Lead {
                    radar_track_id: 5,
                    ..t
                },
                -2.,
            ),
            (17 * DT, Lead { radar: false, ..t }, -2.),
            (17 * DT, Lead { y_rel: 1.2, ..t }, -2.),
            (17 * DT, Lead { v_lead: 0., ..t }, -2.),
            (
                17 * DT,
                Lead {
                    v_rel: f64::NAN,
                    ..t
                },
                -2.,
            ),
            (17 * DT, Lead { d_rel: 55., ..t }, -2.),
        ] {
            let mut g = LeadMargin::default();
            for n in 1..=16 {
                g.step(n * DT, -0.8, &t, 17., 21., -2.);
            }
            assert!(g.trim > 0.);
            assert_eq!(g.step(stamp, -0.8, &sample, 17., 21., minimum), -0.8);
            assert_eq!(g.trim, 0.);
        }
    }
}
