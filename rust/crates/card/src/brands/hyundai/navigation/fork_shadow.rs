//! Read-only counterpart of CarState._log_fork_candidate for wrapped navigation.
use super::curve::CurvePoint;
use openpilot_cereal::car_capnp::car_state;

#[derive(Default)]
pub(in crate::brands::hyundai) struct ForkShadow {
    last: Option<((u8, u8, i8), f64)>,
}

impl ForkShadow {
    pub(in crate::brands::hyundai) fn observe(
        &mut self,
        car: car_state::Reader<'_>,
        odometer: f64,
        route: &[CurvePoint],
        ramp: &[CurvePoint],
    ) -> Option<String> {
        let side = car.get_vehicle_navi_junction_side();
        if !(car.get_vehicle_navi_curve_route_active()
            && car.get_vehicle_navi_curve_route_state() == 1
            && car.get_vehicle_navi_curve_road_allowed()
            && car.get_vehicle_navi_junction_type() == 1
            && matches!(side, 1 | 2))
        {
            return self
                .last
                .take()
                .map(|_| "VehicleNaviForkShadow EV4 cleared".into());
        }
        let distance = f64::from(car.get_vehicle_navi_junction_distance());
        let node = odometer + distance;
        let source = car.get_vehicle_navi_turn_source();
        let turn = car.get_vehicle_navi_turn_info();
        let key = (side, source, turn);
        if self
            .last
            .is_some_and(|(old, at)| old == key && (node - at).abs() < 30.)
        {
            return None;
        }
        self.last = Some((key, node));
        let nearest = |points: &[CurvePoint]| {
            points
                .iter()
                .filter(|p| (-30.0..=190.).contains(&(p.target - node)))
                .min_by(|a, b| (a.target - node).abs().total_cmp(&(b.target - node).abs()))
                .map_or_else(|| "None".to_owned(), |p| p.curvature.to_string())
        };
        Some(format!("VehicleNaviForkShadow EV4 side={side} distance_m={distance:.1} turn_source={source} turn={turn} route_curvature={} ramp_curvature={}", nearest(route), nearest(ramp)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;

    #[test]
    fn nearest_points_and_per_node_deduplication() {
        let mut message = Builder::new_default();
        let mut car = message.init_root::<car_state::Builder<'_>>();
        car.set_vehicle_navi_curve_route_active(true);
        car.set_vehicle_navi_curve_route_state(1);
        car.set_vehicle_navi_curve_road_allowed(true);
        car.set_vehicle_navi_junction_type(1);
        car.set_vehicle_navi_junction_distance(100.);
        car.set_vehicle_navi_turn_source(1);
        car.set_vehicle_navi_turn_info(4);
        let mut log = ForkShadow::default();
        let point = |target, curvature| CurvePoint {
            target,
            curvature,
            span: 5.,
            speed: 40.,
        };
        let route = [point(169., 5.), point(300., 4.), point(170., 3.)];
        let ramp = [point(390., 2.), point(391., 1.)];
        let mut observe = |c: &car_state::Builder<'_>, odo| {
            log.observe(c.reborrow_as_reader(), odo, &route, &ramp)
        };
        assert!(observe(&car, 100.).is_none());
        car.set_vehicle_navi_junction_side(2);
        let line = observe(&car, 100.).unwrap();
        assert!(line.contains("side=2 distance_m=100.0 turn_source=1 turn=4"));
        assert!(line.contains("route_curvature=3 ramp_curvature=2"));
        car.set_vehicle_navi_junction_distance(80.);
        assert!(observe(&car, 120.).is_none());
        assert!(observe(&car, 149.).is_none());
        assert!(observe(&car, 150.).is_some());
        car.set_vehicle_navi_turn_info(-1);
        assert!(observe(&car, 150.).unwrap().contains("turn=-1"));
        car.set_vehicle_navi_curve_road_allowed(false);
        assert!(observe(&car, 150.).unwrap().ends_with("cleared"));
        assert!(observe(&car, 150.).is_none());
        car.set_vehicle_navi_curve_road_allowed(true);
        assert!(observe(&car, 500.)
            .unwrap()
            .contains("route_curvature=None ramp_curvature=None"));
        car.set_vehicle_navi_curve_route_state(2);
        assert!(observe(&car, 500.).unwrap().ends_with("cleared"));
    }
}
