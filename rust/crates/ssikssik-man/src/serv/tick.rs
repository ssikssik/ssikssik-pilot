use super::{
    speed::{countdown, current_speed},
    turn::turn_mapping,
    CarrotServ, TickInput,
};
use serde::Serialize;

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DecelerationCandidate {
    pub source: String,
    pub speed_kph: f64,
    pub target_kph: f64,
    pub distance_m: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct Decision {
    pub desired_speed: f64,
    pub source: String,
    pub atc_type: String,
    pub route_speed: f64,
    pub vturn_speed: f64,
    pub published_road_limit: f64,
    pub rear_holding: bool,
    pub rear_remaining: f64,
    pub vehicle_display: (bool, i64, bool),
    pub vehicle_available: bool,
    pub vehicle_curve_display: (f64, bool),
    pub vehicle_junction_display: (u8, u8, i32),
    pub safety_rejection: String,
    pub decel_provider: String,
    pub debug_text: String,
    pub position_speed: f64,
    pub deceleration_candidates: Vec<DecelerationCandidate>,
    pub vehicle_navi_atc_active: bool,
    pub vehicle_navi_atc_requires_long: bool,
    pub vehicle_navi_atc_blocked: bool,
    pub atc_lane_count: u8,
    pub atc_recommended_lane_mask: u16,
}

impl CarrotServ {
    pub fn tick(&mut self, input: TickInput) -> Decision {
        let car = input.car.as_ref().filter(|_| input.selfdrive_alive);
        let (v_ego, raw_delta) = if let Some(car) = car {
            let moved = if input.distance_traveled.is_finite() {
                let moved = input.distance_traveled - self.speed.total_distance;
                self.speed.total_distance = input.distance_traveled;
                moved
            } else {
                0.
            };
            (car.v_ego, moved)
        } else {
            (0., 0.)
        };
        let delta = raw_delta.max(0.);
        self.gps.bearing = self.update_gps(&input.gps, (v_ego, input.now));
        self.nav.speed_distance = (self.nav.speed_distance - delta).max(-1000.);
        if self.settings.control_mode <= 0
            || (self.nav.speed_type == 22 && self.settings.control_mode < 2)
            || (self.nav.speed_type == 7 && self.settings.control_mode < 3)
        {
            self.disabled_safety = self.safety_identity();
            self.nav.speed_type = -1;
            self.nav.speed_limit = 0.;
            self.nav.speed_distance = 0.;
        }
        self.nav.x_turn_distance -= delta;
        self.nav.x_next_turn_distance -= delta;
        self.nav.active_count = (self.nav.active_count - 1).max(0);
        self.nav.active_sdi_count = (self.nav.active_sdi_count - 1).max(0);
        self.nav.active_kisa_count = (self.nav.active_kisa_count - 1).max(0);
        let route_connected = self.navi_active || self.nav.active_count > 0;
        if route_connected {
            // c5bbdfd8f: a Carrot session owns speed and guidance; Waze must
            // send fresh data after it disconnects, not revive an old link.
            self.nav.active_kisa_count = 0;
        }
        let navigation_changed = self.update_external();
        if !self.speed.external_active {
            if let Some(car) = car {
                let road = super::vehicle_tbt::stock_road_limit(car);
                if road > 0. {
                    self.nav.road_limit = road;
                }
            }
        }
        let road_changed = self.nav.road_limit != self.nav.last_road_limit;
        self.nav.last_road_limit = self.nav.road_limit;
        self.nav.active_carrot = if self.nav.active_kisa_count > 0 {
            2
        } else if self.nav.active_count > 0 {
            if self.nav.active_sdi_count > 0 {
                2
            } else {
                1
            }
        } else {
            0
        };
        let mut limit_speed = 200.;
        if self.settings.road_limit_offset >= 0.
            && self.nav.active_carrot >= 2
            && (!self.has_control || self.road_limit_valid)
            && self.nav.road_limit >= 30.
        {
            let offset = if self.settings.is_metric {
                self.settings.road_limit_offset
            } else {
                self.settings.road_limit_offset * 0.621371192237334
            };
            limit_speed = self.nav.road_limit + offset;
        }
        if self.nav.active_carrot <= 1 {
            self.nav.speed_type = -1;
            self.nav.turn_info = -1;
            self.nav.next_turn_info = -1;
            self.nav.sdi_type = -1;
            self.nav.block_type = -1;
            self.nav.secondary_block_type = -1;
            self.nav.turn_type = -1;
            self.nav.next_turn_type = -1;
            self.nav.road_category = 8;
            self.nav.goal_distance = 0.;
        }
        let mut debug_text = String::new();
        self.mapbox_nav_active = false;
        if !route_connected {
            // c5bbdfd8f: Mapbox has no next-TBT field. Never keep an old
            // external turn, or a Mapbox turn once its instruction is stale.
            self.nav.turn_info = -1;
            self.nav.next_turn_info = -1;
            self.nav.x_turn_distance = 0.;
            self.nav.x_next_turn_distance = 0.;
            self.nav.goal_distance = 0.;
            self.nav.goal_time = 0.;
            self.nav.main_text.clear();
            if let Some(instruction) = &input.nav_instruction {
                self.mapbox_nav_active = true;
                self.nav.goal_distance = instruction.distance_remaining.trunc();
                self.nav.goal_time = instruction.time_remaining.trunc();
                if self.nav.active_kisa_count <= 0 && instruction.speed_limit > 0. {
                    self.nav.road_limit =
                        (instruction.speed_limit * 3.6).round_ties_even().max(30.);
                }
                self.nav.x_turn_distance = instruction.maneuver_distance.trunc();
                self.nav.main_text = instruction.primary_text.clone();
                self.main_text_python_json = None;
                self.nav.turn_info = -1;
                for kind in [
                    12, 16, 1000, 1001, 1002, 1003, 1006, 1007, 13, 19, 102, 105, 112, 115, 101,
                    104, 111, 114, 7, 44, 17, 75, 76, 118, 6, 43, 73, 74, 123, 124, 117, 131, 132,
                    140, 141, 133, 134, 135, 136, 137, 138, 139, 142, 14, 201, 51, 52, 53, 54, 55,
                    153, 154, 249,
                ] {
                    let mapping = turn_mapping(kind, true);
                    if mapping.0 == instruction.kind && mapping.1 == instruction.modifier {
                        self.nav.turn_info = mapping.2;
                        break;
                    }
                }
                let display = if self.settings.is_metric {
                    self.nav.road_limit
                } else {
                    self.nav.road_limit * 0.621371192237334
                };
                debug_text = format!(
                    "{display:.0},{},{} ",
                    instruction.kind, instruction.modifier
                );
            }
        }
        self.apply_vehicle_navi_tbt(car, delta, input.now);
        let (rear_speed, rear_remaining) = self.rear_camera(car, raw_delta);
        let rear_speed = self.camera_target(rear_speed, car);
        let bump_distance = self.bump_distance(car, delta, input.now);
        if self.nav.speed_type < 0
            || (!matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance <= 0.)
            || (matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance < -250.)
        {
            self.nav.speed_type = -1;
            self.nav.speed_distance = 0.;
            self.nav.speed_limit = 0.;
        }
        if self.nav.turn_info < 0 || self.nav.x_turn_distance < -50. {
            if self.nav.x_turn_distance > 0. {
                self.nav.x_turn_distance = 0.;
            }
            self.nav.turn_info = -1;
            self.nav.x_next_turn_distance = 0.;
            self.nav.next_turn_info = -1;
        }
        let mut sdi_speed = 250.;
        let legacy = self.speed.external_active
            && self.nav.speed_limit > 0.
            && (self.nav.speed_distance > 0. || matches!(self.nav.speed_type, 100 | 101))
            && self.nav.active_carrot > 0
            && (self.nav.speed_type != 22 || self.bump_active(self.nav.speed_distance));
        if legacy {
            let (limit, safe_sec) = if self.nav.speed_type == 22 {
                (self.nav.speed_limit, self.settings.bump_time)
            } else {
                (
                    self.camera_target(self.nav.speed_limit, car),
                    self.settings.control_end,
                )
            };
            sdi_speed = 250_f64.min(current_speed(
                self.nav.speed_distance,
                (limit, safe_sec),
                self.settings.deceleration,
            ));
            self.nav.active_carrot = if self.nav.speed_type == 22 { 5 } else { 3 };
            if self.nav.speed_type == 4
                || (matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance <= 0.)
            {
                sdi_speed = limit;
                self.nav.active_carrot = 4;
            }
        }
        let mut vehicle_camera = 250.;
        let mut vehicle_camera_active = false;
        let mut vehicle_bump = 250.;
        let mut vehicle_bump_active = false;
        let mut vehicle_curve = 250.;
        let mut vehicle_curve_is_ramp = false;
        let mut school = 250.;
        let mut section = 250.;
        self.update_map_ramp_curves(car, v_ego, input.now);
        if let Some(car) = car {
            if self.vehicle_camera(car) {
                vehicle_camera_active = true;
                vehicle_camera = current_speed(
                    car.speed_limit_distance,
                    (
                        self.camera_target(
                            car.speed_limit * self.settings.safety_factor,
                            Some(car),
                        ),
                        self.settings.control_end,
                    ),
                    self.settings.deceleration,
                );
            }
            if self.bump_active(bump_distance) {
                vehicle_bump_active = true;
                vehicle_bump = current_speed(
                    bump_distance,
                    (self.settings.bump_speed, self.settings.bump_time),
                    self.settings.deceleration,
                );
                self.nav.active_carrot = 5;
            }
            vehicle_curve = self.vehicle_curve_speed(car);
            vehicle_curve_is_ramp = car.vehicle_navi_curve_is_ramp;
            let map_ramp_speed = self.map_ramp_curve_speed();
            if map_ramp_speed < vehicle_curve {
                vehicle_curve = map_ramp_speed;
                vehicle_curve_is_ramp = true;
            }
            if vehicle_curve < 250. {
                self.nav.active_carrot = 6;
            }
            if self.vehicle_school(car) {
                school = 30.;
                self.nav.active_carrot = 6;
            }
            if self.vehicle_section(car) {
                section = self.camera_target(
                    car.vehicle_navi_speed * self.settings.safety_factor,
                    Some(car),
                );
                self.nav.active_carrot = 4;
            }
        }
        let projected_owner = self
            .projected
            .as_ref()
            .and_then(|p| p.selection.snapshot.as_ref());
        let atc_highway = if projected_owner
            .is_some_and(|s| s.source == crate::sources::Source::CarrotNaviV2)
            || (self.navi_active && projected_owner.is_none())
        {
            input.v2_motorway == Some(true)
        } else if route_connected {
            projected_owner.is_some_and(|s| {
                matches!(s.control.road_category, Some(0 | 1))
                    && s.control.road_category_received_mono_s.is_some_and(|t| {
                        t > 0.
                            && (0. ..=crate::navigation::v2::ROAD_TIMEOUT_S)
                                .contains(&(input.now - t))
                    })
            })
        } else {
            car.is_some_and(|c| !c.car_state_invalid && c.vehicle_navi_controlled_access_road)
        };
        let atc_controlled_access = atc_highway
            || (self.vehicle_navi_tbt_active
                && car.is_some_and(|c| !c.car_state_invalid && c.vehicle_navi_curve_road_allowed));
        self.speed.tick_now = input.now;
        self.observe_city_cue(car, input.now);
        self.observe_gentle_turn(input.now);
        let mut atc = self.auto_turn_with_context(
            (self.nav.turn_info, self.nav.x_turn_distance),
            car,
            true,
            atc_highway,
            atc_controlled_access,
        );
        let mut next_atc = self.auto_turn_with_context(
            (self.nav.next_turn_info, self.nav.x_next_turn_distance),
            car,
            false,
            atc_highway,
            atc_controlled_access,
        );
        self.note_turn(&atc.kind, input.now);
        let curve_floor = self.curve_floor(input.now);
        let atc_mode = self.settings.auto_turn_control;
        if !matches!(atc_mode, 2 | 3) {
            atc.desired = 250.;
            next_atc.desired = 250.;
        }
        // A stock lamp may still be held after the last turn packet: keep its
        // owner until another navigation source takes over.
        if self.vehicle_navi_tbt_active
            || self.nav.turn_info >= 0
            || self.speed.external_active
            || self.mapbox_nav_active
        {
            self.last_atc_from_stock = self.vehicle_navi_tbt_active;
        }
        let requires_long =
            self.last_atc_from_stock && !self.settings.vehicle_navi_allow_without_long;
        let steering = car
            .filter(|c| requires_long && !c.car_state_invalid && !c.brake_pressed)
            .filter(|_| {
                input
                    .long_active_at
                    .is_some_and(|at| (0. ..0.35).contains(&(input.now - at)))
            })
            .map(|c| c.steering_angle_deg);
        let held_only = requires_long && self.stock_turn_continuation_only(car, input.now);
        let nav_blocked = self.stock_turn_resume.blocked_with_hold(
            input.now,
            requires_long,
            steering.is_some(),
            (self.nav.turn_info, self.nav.x_turn_distance),
            steering.unwrap_or(0.),
            held_only,
        );
        if !matches!(atc_mode, 1 | 2) || nav_blocked {
            atc.kind = "none".into();
        }
        let post_exit_speed = self.update_atc_post_exit_hold(
            car,
            v_ego * 3.6,
            delta,
            atc_mode,
            atc_controlled_access,
            atc.desired,
            atc.speed,
            input.now,
        );
        let post_exit_active = post_exit_speed < atc.desired;
        if post_exit_active {
            atc.desired = post_exit_speed;
        }
        let connector_speed = self.ramp_connector_speed(
            car,
            v_ego * 3.6,
            raw_delta,
            atc_controlled_access,
            atc.speed,
            input.now,
        );
        if connector_speed < vehicle_curve {
            vehicle_curve = connector_speed;
            vehicle_curve_is_ramp = true;
            if self.nav.active_carrot == 0 {
                self.nav.active_carrot = 6;
            }
        }
        let ramp_road_allowed =
            car.is_some_and(|c| !c.car_state_invalid && c.vehicle_navi_curve_road_allowed);
        let ramp_post_exit_speed = self.update_ramp_post_exit_hold(
            car,
            v_ego * 3.6,
            delta,
            ramp_road_allowed,
            vehicle_curve,
            vehicle_curve_is_ramp,
            input.now,
        );
        if ramp_post_exit_speed < vehicle_curve {
            vehicle_curve = ramp_post_exit_speed;
            vehicle_curve_is_ramp = true;
            if self.nav.active_carrot == 0 {
                self.nav.active_carrot = 6;
            }
        }
        let ahead = self.nav.merge_ahead.take();
        let car_current = car.is_some_and(|c| c.can_valid && !c.can_timeout);
        let merge = if self.settings.atc_merge
            && matches!(self.settings.auto_turn_control, 1 | 2)
            && car_current
            && !self.off_route
        {
            self.merge.update(ahead, input.distance_traveled)
        } else {
            self.merge = Default::default();
            None
        };
        if let Some(kind) = merge.filter(|_| super::merge::yields_to_merge(&atc.kind)) {
            atc.kind = kind.into();
        }
        let gap = self.gap.update(&super::gap::GapInput {
            enabled: self.settings.atc_gap_seek && car_current && !self.off_route,
            now: input.now,
            kind: &atc.kind,
            car,
            waiting: input.lane_change_wait,
            turn_distance: self.nav.x_turn_distance,
            ego_kph: car.map_or(0., cluster_kph),
        });
        // Capture the active bump before a rear-camera hold can replace SDI.
        let bump = if legacy && self.nav.speed_type == 22 {
            (sdi_speed, "bump")
        } else {
            (vehicle_bump, "hda_bump")
        };
        let rear_holding = rear_speed < 250. && rear_speed <= sdi_speed;
        sdi_speed = sdi_speed.min(rear_speed);
        if rear_holding {
            self.nav.active_carrot = 3;
        }
        let sdi_source = if rear_holding {
            "cam"
        } else {
            match self.nav.speed_type {
                22 => "bump",
                4 => "section",
                100 => "police",
                101 => "waze",
                _ => "cam",
            }
        };
        let mode = self.settings.turn_speed_mode;
        let vision_cap = if matches!(mode, 1 | 2) {
            input.vision_speed.abs().max(curve_floor)
        } else {
            f64::INFINITY
        };
        let route_speed = (input.route_speed * self.settings.map_turn_factor).max(curve_floor);
        let use_route =
            (mode == 2 && self.nav.x_turn_distance.abs() < 500.) || matches!(mode, 3 | 4);
        let route_cap = if use_route {
            route_speed
        } else {
            f64::INFINITY
        };
        // Apply the configured city-turn speed independently of directional ATC.
        // A display-only final distance may neither start nor prolong a slowdown.
        let mut atc_distance = self.nav.x_turn_distance;
        let mut atc_target = atc.speed;
        let atc_source = if self.vehicle_navi_tbt_active || post_exit_active {
            "hda_atc"
        } else {
            "atc"
        };
        let mut notice_limit = None;
        if let Some((c, modifier, distance)) = car
            .zip(self.vehicle_navi_guidance.as_ref())
            .filter(|(c, g)| {
                g.nav_type == "notification"
                    && (c.vehicle_navi_turn_info == 12
                        || (c.vehicle_navi_turn_info == -1
                            && c.vehicle_navi_turn_notice_speed_valid))
                    && !c.vehicle_navi_turn_distance_unconfirmed
                    && g.distance > 0.
                    && g.distance <= 100.
                    && matches!(atc_mode, 2 | 3)
                    && !self.speed.fork_cancel.paused
                    && self.settings.auto_turn_speed > 0.
                    && self.settings.deceleration > 0.
            })
            .map(|(c, g)| (c, g.modifier, g.distance))
        {
            let configured = self.settings.auto_turn_speed;
            let curve = self.atc_city_curve(
                c,
                ("notification", modifier),
                (i64::from(c.vehicle_navi_turn_info), distance),
            );
            let (target, end) =
                curve.unwrap_or((configured, self.settings.auto_turn_end * configured / 3.6));
            let safe_sec = if curve.is_some() { 0. } else { 2. };
            let approach = current_speed(
                distance - end,
                (target, safe_sec),
                self.settings.deceleration,
            );
            if approach < atc.desired {
                atc_target = target;
                atc_distance = distance;
                notice_limit = Some(approach);
            }
        }
        let mut candidates = [
            (atc.desired, atc_source),
            (next_atc.desired, "atc2"),
            (sdi_speed, sdi_source),
            (section, "hda_section"),
            (vehicle_camera, "hda"),
            (vehicle_bump, "hda_bump"),
            (
                vehicle_curve,
                if vehicle_curve_is_ramp {
                    "hda_ramp"
                } else {
                    "hda_curve"
                },
            ),
            (school, "school"),
            (limit_speed, "road"),
            (gap, "gap"),
            (vision_cap, "vturn"),
            (route_cap, "route"),
        ];
        // Keep speed-only notices out of other sources' pedal history.
        // Show it on the HUD, then apply it to the effective target below.
        let (desired, source) = candidates
            .into_iter()
            .filter(|(speed, _)| speed.is_finite())
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or((250., "none"));
        if let Some(limit) = notice_limit {
            candidates[0] = (limit, "hda_atc");
        }
        let deceleration_candidates = collect_deceleration_candidates(
            &candidates,
            DecelDisplayContext {
                limit_speed,
                vturn_target: input.vision_speed.abs().max(curve_floor),
                route_speed,
                vehicle_curve,
                school,
                section,
                atc_mode: self.settings.auto_turn_control,
                atc_speed: atc_target,
                atc_distance,
                atc_post_exit_active: post_exit_active,
                atc2_speed: next_atc.speed,
                atc2_distance: self.nav.x_next_turn_distance,
                sdi_active: legacy || rear_holding,
                sdi_source,
                sdi_target: if rear_holding {
                    rear_speed
                } else {
                    self.nav.speed_limit
                },
                sdi_distance: if rear_holding {
                    rear_remaining
                } else {
                    self.nav.speed_distance.max(0.)
                },
                hda_camera: car
                    .filter(|_| vehicle_camera_active)
                    .map(|c| (c.speed_limit * self.settings.safety_factor, c.speed_limit_distance)),
                hda_bump: vehicle_bump_active.then_some((self.settings.bump_speed, bump_distance)),
            },
        );
        let (desired_speed, source) = if let Some(car) = car {
            let target = self.gas_floor(car, desired, source, road_changed, input.now);
            let mut target = Self::resume_bump(car, target, bump);
            // The winning non-ATC candidate may itself carry a higher
            // retained pedal speed. Bound that result by the live turn.
            let turn_limit = notice_limit.or_else(|| {
                (atc_source == "hda_atc"
                    && matches!(self.nav.turn_info, 1 | 2)
                    && atc.desired > 0.
                    && atc.desired < 250.)
                    .then_some(atc.desired)
            });
            if let Some(limit) = turn_limit {
                // A current pedal input takes priority. Resume on release even
                // when another source still remembers the earlier press.
                let ego = car.v_ego * 3.6;
                let ceiling = if car.gas_pressed && !car.brake_pressed && ego > limit {
                    (ego, "gas")
                } else {
                    (limit, "hda_atc")
                };
                if ceiling.0 < target.0 {
                    target = (ceiling.0, ceiling.1.into());
                }
            }
            target
        } else {
            (desired, source.into())
        };
        if car.is_some() {
            debug_text.push_str(&format!("route={route_speed:.1}"));
        }
        let (left_speed, speed_distance, speed_rearmed, left_turn, turn_distance, turn_rearmed) =
            if self.settings.countdown_mode > 0 {
                let (speed, sd, sr) = countdown(
                    self.countdown_distance(car),
                    (
                        self.speed.speed_countdown_distance,
                        self.speed.left_speed_seconds,
                    ),
                    v_ego,
                );
                let (turn, td, tr) = countdown(
                    self.nav.x_turn_distance,
                    (
                        self.speed.turn_countdown_distance,
                        self.speed.left_turn_seconds,
                    ),
                    v_ego,
                );
                (speed, sd, sr, turn, td, tr)
            } else {
                (100, 0., false, 100, 0., false)
            };
        self.speed.speed_countdown_distance = speed_distance;
        self.speed.turn_countdown_distance = turn_distance;
        self.speed.left_speed_seconds = left_speed;
        self.speed.left_turn_seconds = left_turn;
        self.countdown_alert(
            if navigation_changed || speed_rearmed || turn_rearmed {
                100
            } else {
                left_speed.min(left_turn)
            },
            &source,
            v_ego * 3.6,
        );
        self.update_command();
        let selection = self.projected.as_ref().map(|p| &p.selection);
        let owner = selection.and_then(|s| s.snapshot.as_ref());
        let road_limit = if owner.is_some_and(|s| s.source == crate::sources::Source::NaverV1)
            && !self.road_limit_valid
        {
            0.
        } else {
            self.nav.road_limit
        };
        let safety_rejection = selection
            .and_then(|s| {
                crate::sources::safety::navigation_safety(
                    s,
                    crate::sources::safety::SafetyPolicy {
                        mode: self.settings.control_mode,
                        safety_factor: self.settings.safety_factor,
                        bump_speed_kph: self.settings.bump_speed,
                    },
                )
                .1
            })
            .unwrap_or(if owner.is_some() && !self.external_safety() {
                "passed"
            } else {
                ""
            })
            .into();
        let provider = if matches!(
            source.as_str(),
            "hda" | "hda_bump" | "hda_section" | "hda_curve" | "hda_ramp" | "hda_atc" | "school"
        ) {
            "hda"
        } else if owner.is_some()
            && matches!(
                source.as_str(),
                "cam" | "bump" | "section" | "navi" | "atc" | "atc2" | "route"
            )
        {
            owner.map_or("none", |s| s.source.name())
        } else if source == "vturn" {
            "vision"
        } else {
            "none"
        };
        Decision {
            desired_speed,
            source,
            atc_type: atc.kind,
            route_speed,
            vturn_speed: input.vision_speed,
            published_road_limit: road_limit,
            rear_holding,
            rear_remaining,
            vehicle_display: self.vehicle_display(car),
            vehicle_available: car.is_some_and(|c| c.vehicle_navi_available),
            vehicle_curve_display: self.vehicle_curve_display(car),
            vehicle_junction_display: self.vehicle_junction_display(car),
            safety_rejection,
            decel_provider: provider.into(),
            debug_text,
            position_speed: v_ego * 3.6,
            deceleration_candidates,
            vehicle_navi_atc_active: self.vehicle_navi_tbt_active,
            vehicle_navi_atc_requires_long: requires_long,
            vehicle_navi_atc_blocked: nav_blocked,
            atc_lane_count: 0,
            atc_recommended_lane_mask: 0,
        }
    }
}

struct DecelDisplayContext<'a> {
    limit_speed: f64,
    vturn_target: f64,
    route_speed: f64,
    vehicle_curve: f64,
    school: f64,
    section: f64,
    atc_mode: i64,
    atc_speed: f64,
    atc_distance: f64,
    atc_post_exit_active: bool,
    atc2_speed: f64,
    atc2_distance: f64,
    sdi_active: bool,
    sdi_source: &'a str,
    sdi_target: f64,
    sdi_distance: f64,
    hda_camera: Option<(f64, f64)>,
    hda_bump: Option<(f64, f64)>,
}

fn is_deceleration_display_source(source: &str) -> bool {
    matches!(
        source,
        "cam"
            | "section"
            | "bump"
            | "police"
            | "waze"
            | "road"
            | "atc"
            | "atc2"
            | "route"
            | "hda"
            | "hda_section"
            | "hda_bump"
            | "hda_curve"
            | "hda_ramp"
            | "hda_atc"
            | "school"
            | "vturn"
            | "model"
            | "turn"
    )
}

/// Mirror Python `deceleration_source.deceleration_candidates` + `ssikssik_serv.py:2359-2380`.
fn collect_deceleration_candidates(
    speed_n_sources: &[(f64, &str)],
    ctx: DecelDisplayContext<'_>,
) -> Vec<DecelerationCandidate> {
    let target_and_distance = |source: &str| -> Option<(f64, Option<f64>)> {
        if ctx.sdi_active && source == ctx.sdi_source {
            return Some((ctx.sdi_target, Some(ctx.sdi_distance)));
        }
        match source {
            "road" => Some((ctx.limit_speed, None)),
            "vturn" => Some((ctx.vturn_target, None)),
            "route" => Some((ctx.route_speed, None)),
            "hda_curve" | "hda_ramp" => Some((ctx.vehicle_curve, None)),
            "school" => Some((ctx.school, None)),
            "hda_section" => Some((ctx.section, None)),
            "atc" | "hda_atc" => (matches!(ctx.atc_mode, 2 | 3)
                && (ctx.atc_distance > 0. || ctx.atc_post_exit_active))
                .then_some((ctx.atc_speed, Some(ctx.atc_distance.max(0.)))),
            "atc2" => (matches!(ctx.atc_mode, 2 | 3) && ctx.atc2_distance > 0.)
                .then_some((ctx.atc2_speed, Some(ctx.atc2_distance))),
            "hda" => ctx.hda_camera.map(|(target, dist)| (target, Some(dist))),
            "hda_bump" => ctx.hda_bump.map(|(target, dist)| (target, Some(dist))),
            _ => None,
        }
    };

    let mut out = Vec::new();
    for &(speed, source) in speed_n_sources {
        if !is_deceleration_display_source(source) {
            continue;
        }
        let Some((target, distance)) = target_and_distance(source) else {
            continue;
        };
        if !speed.is_finite() || !(speed > 0. && speed <= 250.) || !target.is_finite() {
            continue;
        }
        let known_target = target > 0. && target < 200.;
        if !known_target && !(speed > 0. && speed < 200.) {
            continue;
        }
        let distance_m = distance
            .filter(|d| d.is_finite() && *d >= 0.)
            .unwrap_or(-1.);
        out.push(DecelerationCandidate {
            source: source.to_owned(),
            speed_kph: speed,
            target_kph: if known_target { target } else { 0. },
            distance_m,
        });
    }
    out
}

/// The ego speed in the speed targets' units (cluster km/h), as actor_tick
/// gives the vision curve speed.
fn cluster_kph(car: &super::types::CarState) -> f64 {
    let ratio = if car.v_clu_ratio > 0.5 && car.v_clu_ratio <= 1.2 {
        car.v_clu_ratio
    } else {
        1.
    };
    car.v_ego * 3.6 / ratio
}

#[cfg(test)]
mod tick_tests {
    use crate::serv::{settings::Settings, CarrotServ};

    #[test]
    fn unwinding_steering_wheel_does_not_release_curve_limits_early() {
        use crate::serv::{CarState, TickInput};

        let settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 25., "bump_time": 5., "bump_end_distance": 0.,
            "control_end": 6., "rear_hold_distance": 100., "control_mode": 0,
            "vehicle_can_control": 0, "school_control": false, "camera_control_mode": 0,
            "safety_factor": 1.0, "deceleration": 1.5, "countdown_mode": 0,
            "turn_speed_mode": 2, "map_turn_factor": 1.0, "auto_turn_speed": 20.,
            "auto_turn_map_change": 0, "auto_turn_control": 0, "auto_turn_end": 6.,
            "curve_lower_limit": 20., "is_metric": true, "road_limit_offset": -1.,
            "curve_factor": 1.0, "language": "en"
        }))
        .unwrap();
        let mut s = CarrotServ::new(settings);
        // Peak corner steering (-138 deg), then unwinding (-95 deg) at 37 km/h:
        // origin/main keeps the curve cap (23 km/h) rather than raising it to ego speed.
        for (i, angle) in [-138., -95., -50.].iter().enumerate() {
            let car = CarState {
                v_ego: 37. / 3.6,
                steering_angle_deg: *angle,
                can_valid: true,
                ..CarState::default()
            };
            let decision = s.tick(TickInput {
                now: 100. + i as f64 * 0.1,
                car: Some(car),
                selfdrive_alive: true,
                distance_traveled: i as f64,
                vision_speed: 23.,
                route_speed: 25.,
                gps: Default::default(),
                nav_instruction: None,
                lane_change_wait: 0,
                long_active_at: None,
                v2_motorway: None,
            });
            assert_eq!(decision.source, "vturn");
            assert!((decision.desired_speed - 23.).abs() < 1e-9);
        }
    }

    #[test]
    fn tick_publishes_hda_bump_and_filters_sentinels_like_python() {
        use crate::serv::{CarState, TickInput};

        let settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 25.,
            "bump_time": 5.,
            "bump_end_distance": 0.,
            "control_end": 5.,
            "rear_hold_distance": 100.,
            "control_mode": 2,
            "vehicle_can_control": 1,
            "school_control": false,
            "camera_control_mode": 1,
            "safety_factor": 1.0,
            "deceleration": 1.5,
            "countdown_mode": 0,
            "turn_speed_mode": 0,
            "map_turn_factor": 1.0,
            "auto_turn_speed": 20.,
            "auto_turn_map_change": 0,
            "auto_turn_control": 2,
            "auto_turn_end": 6.,
            "curve_lower_limit": 20.,
            "is_metric": true,
            "road_limit_offset": 0.,
            "curve_factor": 1.0,
            "language": "en"
        }))
        .unwrap();
        let mut s = CarrotServ::new(settings);
        let car = CarState {
            v_ego: 30. / 3.6,
            speed_limit: 50.,
            vehicle_navi_road_limit: 100.,
            speed_limit_distance: 150.,
            speed_bump_distance: 20.,
            vehicle_navi_available: true,
            can_valid: true,
            ..CarState::default()
        };
        let decision = s.tick(TickInput {
            now: 200.,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: 0.,
            route_speed: 250.,
            vision_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        });
        let bumps: Vec<_> = decision
            .deceleration_candidates
            .iter()
            .filter(|c| c.source == "hda_bump")
            .collect();
        assert_eq!(bumps.len(), 1);
        assert_eq!(bumps[0].target_kph, 25.0);
        assert_eq!(bumps[0].distance_m, 20.0);
        assert!(bumps[0].speed_kph > 0. && bumps[0].speed_kph <= 250.);

        let cams: Vec<_> = decision
            .deceleration_candidates
            .iter()
            .filter(|c| c.source == "hda")
            .collect();
        assert_eq!(decision.published_road_limit, 100.);
        assert_eq!(cams.len(), 1);
        assert_eq!(cams[0].target_kph, 50.0);
        assert_eq!(cams[0].distance_m, 150.0);

        // Inactive sentinel sources (road=200, school=250, gap) must not appear.
        assert!(decision
            .deceleration_candidates
            .iter()
            .all(|c| !matches!(c.source.as_str(), "road" | "school" | "gap" | "gas")));
    }

    #[test]
    fn deceleration_candidates_include_external_atc_and_sdi_with_distances() {
        use super::{collect_deceleration_candidates, DecelDisplayContext};

        let speed_n_sources = [
            (250., "atc"),
            (180., "atc2"),
            (72., "cam"),
            (200., "road"),
            (55., "gap"),
            (65., "route"),
        ];
        let candidates = collect_deceleration_candidates(
            &speed_n_sources,
            DecelDisplayContext {
                limit_speed: 200.,
                vturn_target: 250.,
                route_speed: 65.,
                vehicle_curve: 250.,
                school: 250.,
                section: 250.,
                atc_mode: 2,
                atc_speed: 35.,
                atc_distance: 220.,
                atc_post_exit_active: false,
                atc2_speed: 45.,
                atc2_distance: 480.,
                sdi_active: true,
                sdi_source: "cam",
                sdi_target: 60.,
                sdi_distance: 130.,
                hda_camera: None,
                hda_bump: None,
            },
        );
        let sources: Vec<&str> = candidates.iter().map(|c| c.source.as_str()).collect();
        // Distant atc (250 kph envelope with 35 kph endpoint) is kept; road=200 sentinel and gap are excluded.
        assert_eq!(sources, ["atc", "atc2", "cam", "route"]);
        assert_eq!(candidates[0].target_kph, 35.);
        assert_eq!(candidates[0].distance_m, 220.);
        assert_eq!(candidates[2].target_kph, 60.);
        assert_eq!(candidates[2].distance_m, 130.);
        assert_eq!(candidates[3].target_kph, 65.);
        assert_eq!(candidates[3].distance_m, -1.);
    }

    fn stock_vnavi_serv() -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 25., "bump_time": 5., "bump_end_distance": 0.,
            "control_end": 6., "rear_hold_distance": 100., "control_mode": 2,
            "vehicle_can_control": 1, "school_control": false, "camera_control_mode": 1,
            "safety_factor": 1.0, "deceleration": 1.5, "countdown_mode": 0,
            "turn_speed_mode": 0, "map_turn_factor": 1.0, "auto_turn_speed": 30.,
            "auto_turn_map_change": 0, "auto_turn_control": 2, "auto_turn_end": 5.,
            "curve_lower_limit": 20., "is_metric": true, "road_limit_offset": -1.,
            "curve_factor": 1.0, "language": "en"
        }))
        .unwrap();
        settings.vehicle_navi_route_drive = true;
        settings.atc_lane_count = false;
        let mut s = CarrotServ::new(settings);
        s.turn_status_reader.status_override = Some(None);
        s.map_ramp.status_override = Some(None);
        s
    }

    #[test]
    fn ten_oclock_legacy_notice_alone_cannot_request_atc_or_speed() {
        use crate::serv::{CarState, TickInput};
        let legacy: CarState = serde_json::from_str("{}").unwrap();
        assert_eq!(legacy.vehicle_navi_turn_notice_distance, -1.);
        assert!(!legacy.vehicle_navi_turn_notice_speed_valid);
        for mode in 0..=3 {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_control = mode;
            s.settings.auto_turn_speed = 25.;
            s.settings.deceleration = 1.2;
            s.settings.language = "ko".into();
            let mut car = CarState {
                can_valid: true,
                vehicle_navi_available: true,
                vehicle_navi_turn_source: 1,
                vehicle_navi_turn_info: -1,
                vehicle_navi_turn_display_type: 0x45,
                v_ego: 9.,
                ..CarState::default()
            };
            for (now, distance) in [(100., 558.), (101., 90.), (102., 22.), (103., 0.)] {
                car.vehicle_navi_turn_notice_distance = distance;
                let d = s.tick(TickInput {
                    now,
                    car: Some(car.clone()),
                    selfdrive_alive: true,
                    distance_traveled: 0.,
                    vision_speed: 250.,
                    route_speed: 250.,
                    gps: Default::default(),
                    nav_instruction: None,
                    lane_change_wait: 0,
                    long_active_at: None,
                    v2_motorway: None,
                });
                let g = s.vehicle_navi_guidance.as_ref().unwrap();
                assert_eq!(
                    (g.nav_type, g.modifier, g.distance, g.label.as_str()),
                    ("notification", "slight left", distance, "10시 방향 좌회전")
                );
                assert_eq!(s.nav.turn_info, -1);
                assert_eq!(d.atc_type, "none");
                assert!(!d.vehicle_navi_atc_active && s.vehicle_navi_tbt_hold.is_none());
                assert_ne!(d.source, "hda_atc");
                assert!(!d
                    .deceleration_candidates
                    .iter()
                    .any(|c| c.source == "hda_atc"));
            }
            for bad_distance in [-1., 1000., f64::NAN] {
                car.vehicle_navi_turn_notice_distance = bad_distance;
                s.apply_vehicle_navi_tbt(Some(&car), 0., 104.);
                assert!(s.vehicle_navi_guidance.is_none());
            }
            car.vehicle_navi_turn_notice_distance = 60.;
            car.vehicle_navi_turn_display_type = 0x44;
            s.apply_vehicle_navi_tbt(Some(&car), 0., 104.);
            assert!(s.vehicle_navi_guidance.is_none());
            car.vehicle_navi_turn_display_type = 0x45;
            car.navi_roundabout = true;
            s.apply_vehicle_navi_tbt(Some(&car), 0., 105.);
            assert!(s.vehicle_navi_guidance.is_none());
        }
    }

    #[test]
    fn turn_resumes_on_first_released_frame_even_under_vision_override() {
        use crate::serv::{CarState, TickInput};
        for (info, display) in [(1, 0x46), (2, 0x43), (12, 0x44)] {
            for vision_speed in [250., 35.] {
                let mut s = stock_vnavi_serv();
                s.settings.auto_turn_speed = 25.;
                s.settings.auto_turn_end = 5.;
                s.settings.deceleration = 1.2;
                s.settings.turn_speed_mode = 1;
                let mut advance = |now, distance, gas_pressed| {
                    s.tick(TickInput {
                        now,
                        vision_speed,
                        route_speed: 250.,
                        selfdrive_alive: true,
                        car: Some(CarState {
                            can_valid: true,
                            vehicle_navi_available: true,
                            vehicle_navi_turn_source: 1,
                            vehicle_navi_turn_info: info,
                            vehicle_navi_turn_display_type: display,
                            vehicle_navi_turn_distance: distance,
                            gas_pressed,
                            v_ego: 73.6 / 3.6,
                            ..CarState::default()
                        }),
                        distance_traveled: 0.,
                        gps: Default::default(),
                        nav_instruction: None,
                        lane_change_wait: 0,
                        long_active_at: None,
                        v2_motorway: None,
                    })
                };
                advance(100., 99., false);
                advance(100.05, 96., true);
                assert_eq!(advance(100.1, 95., true).source, "gas");
                for (now, distance) in [(100.15, 92.), (100.2, 73.), (100.25, 48.)] {
                    let d = advance(now, distance, false);
                    let candidate = d
                        .deceleration_candidates
                        .iter()
                        .find(|c| c.source == "hda_atc")
                        .unwrap();
                    assert!(d.desired_speed <= candidate.speed_kph);
                    if vision_speed == 250. || distance == 48. {
                        assert_eq!(
                            (d.source.as_str(), d.desired_speed),
                            ("hda_atc", candidate.speed_kph)
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn stock_turn_and_notice_speeds_follow_the_same_curve_without_changing_guidance() {
        use crate::serv::{vehicle_tbt::parse_turn_status, CarState, TickInput};
        for (info, display, kind, modifier) in [
            (1, 0x46, "turn", "left"),
            (2, 0x43, "turn", "right"),
            (1, 0x47, "turn", "slight left"),
            (-1, 0x45, "notification", "slight left"),
            (12, 0x44, "notification", "sharp right"),
        ] {
            for (setting, end, radius, target) in [
                (25., 5., 10., 25. * 0.4_f64.sqrt()),
                (25., 5., 25., 25.),
                (25., 5., 49., 35.),
                (10., 0., 36., 12.),
                (10., 1., 64., 16.),
            ] {
                let mut s = stock_vnavi_serv();
                s.settings.auto_turn_speed = setting;
                s.settings.auto_turn_end = end;
                s.settings.deceleration = 1.2;
                for (i, distance) in [93., 75., 60., 25., 12.].into_iter().enumerate() {
                    let now = 100. + i as f64;
                    let status = serde_json::json!({"type": kind, "modifier": modifier, "distance": distance, "angle": 25.,
                        "curve": [distance - 7., radius], "mono": now - 0.2});
                    s.turn_status_reader.status_override =
                        Some(parse_turn_status(&serde_json::to_vec(&status).unwrap()));
                    let car = CarState {
                        can_valid: true,
                        vehicle_navi_available: true,
                        vehicle_navi_turn_source: 1,
                        vehicle_navi_road_limit: 60.,
                        v_ego: 60. / 3.6,
                        vehicle_navi_turn_info: info,
                        vehicle_navi_turn_display_type: display,
                        vehicle_navi_turn_distance: if info == -1 { 0. } else { distance },
                        vehicle_navi_turn_notice_speed_valid: info == -1,
                        vehicle_navi_turn_notice_distance: if info == -1 { distance } else { -1. },
                        ..CarState::default()
                    };
                    let d = s.tick(TickInput {
                        now,
                        car: Some(car),
                        selfdrive_alive: true,
                        distance_traveled: 0.,
                        vision_speed: 250.,
                        route_speed: 250.,
                        gps: Default::default(),
                        nav_instruction: None,
                        lane_change_wait: 0,
                        long_active_at: None,
                        v2_motorway: None,
                    });
                    assert_eq!(s.turn_status_reader.city_status, 6);
                    assert_eq!(s.turn_status_reader.city_radius_m, radius as f32);
                    assert_eq!(d.vehicle_navi_atc_active, kind == "turn");
                    assert_eq!(
                        s.nav.turn_info,
                        if kind == "turn" { i64::from(info) } else { -1 }
                    );
                    if kind == "notification" {
                        assert_eq!(d.atc_type, "none");
                        assert!(s.vehicle_navi_tbt_hold.is_none());
                    }
                    let candidate = d
                        .deceleration_candidates
                        .iter()
                        .find(|c| c.source == "hda_atc")
                        .unwrap();
                    let expected = super::current_speed(
                        distance - 7. - (end + 2.) * setting / 3.6,
                        (target, 0.),
                        1.2,
                    );
                    assert!(
                        (candidate.target_kph - target).abs() < 1e-6,
                        "{info} {radius} {}",
                        candidate.target_kph
                    );
                    assert!((candidate.speed_kph - expected).abs() < 1e-6);
                    assert_eq!(d.source, "hda_atc");
                    assert!((d.desired_speed - expected).abs() < 1e-6);
                }
            }
        }
    }

    #[test]
    fn identical_city_notice_after_a_break_needs_new_map_evidence() {
        use crate::serv::{vehicle_tbt::TurnStatus, CarState, TickInput};
        let mut s = stock_vnavi_serv();
        s.settings.auto_turn_speed = 25.;
        let mut step = |now, distance, valid, mono, radius| {
            let car = CarState {
                can_valid: true,
                vehicle_navi_available: true,
                vehicle_navi_turn_source: 1,
                v_ego: 12.,
                vehicle_navi_turn_info: -1,
                vehicle_navi_turn_display_type: 0x45,
                vehicle_navi_turn_notice_speed_valid: valid,
                vehicle_navi_turn_notice_distance: distance,
                ..CarState::default()
            };
            s.turn_status_reader.status_override = Some(Some(TurnStatus {
                nav_type: "notification".into(),
                modifier: "slight left".into(),
                mono,
                angle: 24.,
                distance: 47.,
                curve: Some([47., radius]),
            }));
            s.tick(TickInput {
                now,
                car: Some(car),
                selfdrive_alive: true,
                distance_traveled: 0.,
                vision_speed: 250.,
                route_speed: 250.,
                gps: Default::default(),
                nav_instruction: None,
                lane_change_wait: 0,
                long_active_at: None,
                v2_motorway: None,
            })
            .deceleration_candidates
            .iter()
            .find(|c| c.source == "hda_atc")
            .map(|c| c.target_kph)
        };
        assert!(step(100., 47., true, 99.9, 12.).unwrap() < 25.);
        assert!(step(100.05, 47., false, 99.9, 12.).is_none());
        assert_eq!(step(100.1, 47., true, 99.9, 12.), Some(25.));
        assert_eq!(step(100.3, 47., true, 99.9, 12.), Some(25.));
        assert!(step(100.6, 47., true, 100.6, 12.).unwrap() < 25.);
        assert_eq!(step(102.2, 47., true, 100.6, 12.), Some(25.));
        // Rounding corrections may only widen the distance window for tightening.
        assert!(step(102.6, 56., true, 102.5, 12.).unwrap() < 25.);
        assert_eq!(step(103., 56., true, 102.9, 55.), Some(25.));
        assert_eq!(step(103.3, 47., true, 104., 12.), Some(25.));
        assert_eq!(step(103.7, 47., true, 103.6, f64::NAN), Some(25.));
    }

    #[test]
    fn held_turn_and_tunnel_cannot_reuse_old_city_radius() {
        use crate::serv::{vehicle_tbt::TurnStatus, CarState, TickInput};
        for (next, tunnel) in [(125., false), (25., true)] {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_speed = 25.;
            let mut step = |now, distance, navi_tunnel, mono, radius, speed, limit| {
                s.turn_status_reader.status_override = Some(Some(TurnStatus {
                    nav_type: "turn".into(),
                    modifier: "left".into(),
                    mono,
                    angle: 90.,
                    distance: 25.,
                    curve: Some([25., radius]),
                }));
                let car = CarState {
                    can_valid: true,
                    vehicle_navi_available: true,
                    vehicle_navi_turn_source: 1,
                    vehicle_navi_turn_info: 1,
                    vehicle_navi_turn_display_type: 0x46,
                    vehicle_navi_turn_distance: distance,
                    v_ego: speed / 3.6,
                    speed_limit: 50.,
                    vehicle_navi_road_limit: limit,
                    navi_tunnel,
                    ..CarState::default()
                };
                let d = s.tick(TickInput {
                    now,
                    car: Some(car),
                    selfdrive_alive: true,
                    distance_traveled: 0.,
                    vision_speed: 250.,
                    route_speed: 250.,
                    gps: Default::default(),
                    nav_instruction: None,
                    lane_change_wait: 0,
                    long_active_at: None,
                    v2_motorway: None,
                });
                assert_eq!(s.nav.x_turn_distance, 25.);
                d.deceleration_candidates
                    .iter()
                    .find(|c| c.source == "hda_atc")
                    .unwrap()
                    .target_kph
            };
            // With no limit feed at all, a gentle turn may only reach the bounded city fallback.
            assert_eq!(step(99.5, 25., false, 99.4, 49., 50., 0.), 30.);
            assert!(step(100., 25., false, 99.9, 12., 50., 50.) < 25.);
            assert_eq!(step(100.05, next, tunnel, 99.9, 12., 28., 50.), 25.);
            assert_eq!(step(100.3, 25., false, 99.9, 12., 28., 50.), 25.);
            assert!(step(100.6, 25., false, 100.6, 12., 28., 50.) < 25.);
            // Never reuse the old 50 km/h approach or a cached road limit / camera speed.
            assert_eq!(step(101., 25., false, 101., 49., 28., 50.), 28.);
            assert_eq!(step(101.3, 25., false, 101.3, 49., 50., 50.), 35.);
            assert_eq!(step(101.6, 25., false, 101.6, 49., 30., 0.), 25.);
            assert_eq!(step(101.9, 25., false, 101.9, 49., 30., -1.), 35.);
            assert_eq!(step(102.2, 25., false, 102.2, 49., 30., 20.), 20.);
            assert_eq!(step(102.5, 25., false, 102.5, 49., 30., 0.), 20.);
        }
    }

    #[test]
    fn camera_confirmed_gentle_turn_keeps_more_speed_within_the_limit_and_angle() {
        use crate::serv::{gentle_turn::tests::path, vehicle_tbt::TurnStatus, CarState, TickInput};
        // 000004d8--13: a 0x42 bend with a radius of about 120 m was driven at 45-53 km/h while ATC asked for 40.
        let speed = |display_type, limit, angle, model: Option<f64>| {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_speed = 25.;
            s.turn_status_reader.status_override = Some(Some(TurnStatus {
                nav_type: "turn".into(),
                modifier: "slight right".into(),
                mono: 99.9,
                angle,
                distance: 60.,
                curve: None,
            }));
            (0..12).fold(0., |_, i| {
                s.gentle_turn.model = model.map(|radius| path(13., radius, 40.));
                s.tick(TickInput {
                    now: 100. + f64::from(i) * 0.05,
                    car: Some(CarState {
                        can_valid: true,
                        vehicle_navi_available: true,
                        vehicle_navi_turn_source: 1,
                        v_ego: 13.,
                        v_ego_cluster: 13.,
                        speed_limit: limit,
                        vehicle_navi_turn_info: 2,
                        vehicle_navi_turn_display_type: display_type,
                        vehicle_navi_turn_distance: 70.,
                        ..CarState::default()
                    }),
                    selfdrive_alive: true,
                    distance_traveled: 0.,
                    vision_speed: 250.,
                    route_speed: 250.,
                    gps: Default::default(),
                    nav_instruction: None,
                    lane_change_wait: 0,
                    long_active_at: None,
                    v2_motorway: None,
                });
                s.auto_turn((2, 70.), None, true).speed
            })
        };
        assert_eq!(speed(0x42, 60., 45., None), 40.);
        assert!((speed(0x42, 60., 45., Some(120.)) - 3.6 * (1.6 * 120_f64).sqrt()).abs() < 1e-6);
        assert_eq!(speed(0x42, 60., 45., Some(60.)), 40.);
        assert_eq!(speed(0x42, 60., 75., Some(120.)), 40.);
        assert_eq!(speed(0x42, 45., 45., Some(120.)), 45.);
        assert!(speed(0x43, 60., 75., Some(120.)) < 40.);
    }

    #[test]
    fn camera_confirmed_wide_left_turn_is_eased_within_the_limit() {
        use crate::serv::{gentle_turn::tests::path, CarState, TickInput};
        // 000004db--3: a wide left turn was driven at 40 km/h while ATC asked for 25.
        let speed = |turn: i64, display_type, limit, radius: f64| {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_speed = 25.;
            s.turn_status_reader.status_override = Some(None);
            (0..25).fold(0., |_, i| {
                s.gentle_turn.model = Some(path(6., radius, 60.));
                s.tick(TickInput {
                    now: 100. + f64::from(i) * 0.05,
                    car: Some(CarState {
                        can_valid: true,
                        vehicle_navi_available: true,
                        vehicle_navi_turn_source: 1,
                        v_ego: 6.,
                        v_ego_cluster: 6.,
                        speed_limit: limit,
                        vehicle_navi_turn_info: turn.try_into().unwrap(),
                        vehicle_navi_turn_display_type: display_type,
                        vehicle_navi_turn_distance: 40.,
                        ..CarState::default()
                    }),
                    selfdrive_alive: true,
                    distance_traveled: 0.,
                    vision_speed: 250.,
                    route_speed: 250.,
                    gps: Default::default(),
                    nav_instruction: None,
                    lane_change_wait: 0,
                    long_active_at: None,
                    v2_motorway: None,
                });
                s.auto_turn((turn, 40.), None, true).speed
            })
        };
        let wide = 3.6 * (1.93 * 50_f64).sqrt();
        assert!((speed(1, 0x46, 60., -50.) - wide).abs() < 1e-6);
        assert_eq!(speed(1, 0x46, 30., -50.), 30.);
        assert_eq!(speed(1, 0x46, 60., -20.), 25.);
        assert_eq!(speed(2, 0x43, 60., 50.), 25.);
    }

    #[test]
    fn stock_city_curve_cannot_reenable_disabled_turn_speed() {
        use crate::serv::{vehicle_tbt::TurnStatus, CarState, TickInput};
        for (mode, setting) in [(0, 25.), (1, 25.), (2, 0.), (3, 0.)] {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_control = mode;
            s.settings.auto_turn_speed = setting;
            let car = CarState {
                can_valid: true,
                vehicle_navi_available: true,
                vehicle_navi_turn_source: 1,
                v_ego: 12.,
                vehicle_navi_turn_info: 2,
                vehicle_navi_turn_display_type: 0x42,
                vehicle_navi_turn_distance: 60.,
                ..CarState::default()
            };
            s.turn_status_reader.status_override = Some(Some(TurnStatus {
                nav_type: "turn".into(),
                modifier: "right".into(),
                mono: 99.9,
                angle: 18.,
                distance: 60.,
                curve: Some([60., 55.]),
            }));
            let d = s.tick(TickInput {
                now: 100.,
                car: Some(car),
                selfdrive_alive: true,
                distance_traveled: 0.,
                vision_speed: 250.,
                route_speed: 250.,
                gps: Default::default(),
                nav_instruction: None,
                lane_change_wait: 0,
                long_active_at: None,
                v2_motorway: None,
            });
            assert_ne!(d.source, "hda_atc");
            assert!(d
                .deceleration_candidates
                .iter()
                .all(|c| c.source != "hda_atc"));
        }
    }

    #[test]
    fn ten_oclock_speed_follows_settings_without_directional_atc() {
        use crate::serv::{CarState, TickInput};
        let approach = CarState {
            v_ego: 32.5 / 3.6,
            can_valid: true,
            vehicle_navi_available: true,
            vehicle_navi_turn_source: 1,
            vehicle_navi_turn_display_type: 0x45,
            vehicle_navi_turn_notice_distance: 47.,
            vehicle_navi_turn_notice_speed_valid: true,
            ..CarState::default()
        };
        let input = |now, car| TickInput {
            now,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        };
        for mode in 0..=3 {
            for (target, end, rate) in [(25., 5., 1.2), (31., 3., 1.5)] {
                let mut s = stock_vnavi_serv();
                s.settings.auto_turn_control = mode;
                s.settings.auto_turn_speed = target;
                s.settings.auto_turn_end = end;
                s.settings.deceleration = rate;
                let mut car = approach.clone();
                for (index, dist) in [100., 82., 65., 47., 37., 2.].into_iter().enumerate() {
                    car.vehicle_navi_turn_notice_distance = dist;
                    let d = s.tick(input(100. + index as f64, car.clone()));
                    assert_eq!(s.nav.turn_info, -1);
                    assert_eq!(d.atc_type, "none");
                    assert!(!d.vehicle_navi_atc_active && s.vehicle_navi_tbt_hold.is_none());
                    let limit = d
                        .deceleration_candidates
                        .iter()
                        .find(|c| c.source == "hda_atc");
                    if matches!(mode, 2 | 3) {
                        let speed =
                            super::current_speed(dist - end * target / 3.6, (target, 2.), rate);
                        assert_eq!(d.source, "hda_atc");
                        assert_eq!(d.desired_speed, speed);
                        let limit = limit.unwrap();
                        assert_eq!(
                            (limit.speed_kph, limit.target_kph, limit.distance_m),
                            (speed, target, dist)
                        );
                    } else {
                        assert!(limit.is_none());
                        assert_ne!(d.source, "hda_atc");
                    }
                }
            }
        }

        for (speed, rate) in [(0., 1.2), (25., 0.)] {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_speed = speed;
            s.settings.deceleration = rate;
            let d = s.tick(input(100., approach.clone()));
            assert_ne!(d.source, "hda_atc");
            assert!(!d
                .deceleration_candidates
                .iter()
                .any(|c| c.source == "hda_atc"));
        }

        let mut s = stock_vnavi_serv();
        s.settings.auto_turn_speed = 25.;
        s.settings.deceleration = 1.2;
        let mut car = approach.clone();
        car.gas_pressed = true;
        for (now, dist) in [(100., 65.), (101., 56.), (102., 47.)] {
            car.vehicle_navi_turn_notice_distance = dist;
            let d = s.tick(input(now, car.clone()));
            assert!(d.desired_speed >= 32.);
        }
        car.gas_pressed = false;
        car.vehicle_navi_turn_notice_distance = 37.;
        let d = s.tick(input(103., car));
        assert_eq!((d.source.as_str(), d.desired_speed), ("hda_atc", 25.));
        s.settings.turn_speed_mode = 1;
        let mut low = input(104., approach.clone());
        low.vision_speed = -18.;
        let d = s.tick(low);
        assert_eq!((d.source.as_str(), d.desired_speed), ("vturn", 20.));
        assert!(d
            .deceleration_candidates
            .iter()
            .any(|c| c.source == "hda_atc"));

        for i in 0..13 {
            let mut bad = approach.clone();
            match i {
                0 => bad.vehicle_navi_turn_distance_unconfirmed = true,
                1 => bad.vehicle_navi_turn_notice_speed_valid = false,
                2 => bad.vehicle_navi_turn_notice_distance = 0.,
                3 => bad.vehicle_navi_turn_notice_distance = 101.,
                4 => bad.vehicle_navi_turn_notice_distance = f64::NAN,
                5 => bad.navi_motorway = true,
                6 => bad.navi_roundabout = true,
                7 => bad.can_timeout = true,
                8 => bad.car_state_invalid = true,
                9 => bad.vehicle_navi_turn_source = 2,
                10 => bad.vehicle_navi_controlled_access_road = true,
                11 => bad.vehicle_navi_turn_display_type = 0x44,
                _ => bad.vehicle_navi_available = false,
            }
            let d = s.tick(input(105. + f64::from(i), bad));
            assert!(
                !d.deceleration_candidates
                    .iter()
                    .any(|c| c.source == "hda_atc"),
                "case {i}"
            );
        }
        s.settings.vehicle_navi_route_drive = false;
        assert_ne!(s.tick(input(120., approach)).source, "hda_atc");
    }

    #[test]
    fn sharp_right_notice_uses_city_speed_without_directional_atc() {
        use crate::serv::{CarState, TickInput};

        let approach = CarState {
            v_ego: 37.6 / 3.6,
            can_valid: true,
            vehicle_navi_available: true,
            vehicle_navi_turn_source: 1,
            vehicle_navi_turn_info: 12,
            vehicle_navi_turn_display_type: 0x44,
            vehicle_navi_turn_distance: 22.,
            ..CarState::default()
        };
        let input = |now, car| TickInput {
            now,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        };
        for mode in 0..=3 {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_control = mode;
            s.settings.auto_turn_speed = 25.;
            s.settings.deceleration = 1.2;
            s.settings.language = "ko".into();
            let ordinary = CarState {
                vehicle_navi_turn_info: 2,
                vehicle_navi_turn_display_type: 0x42,
                vehicle_navi_turn_distance: 0.,
                ..approach.clone()
            };
            s.tick(input(100., ordinary.clone()));
            assert_eq!(s.nav.turn_info, 2);
            for (now, dist) in [(100.1, 88.), (101., 53.), (102., 22.)] {
                let d = s.tick(input(
                    now,
                    CarState {
                        vehicle_navi_turn_distance: dist,
                        ..approach.clone()
                    },
                ));
                assert_eq!(s.nav.turn_info, -1);
                assert_eq!(d.atc_type, "none");
                assert!(!d.vehicle_navi_atc_active && s.vehicle_navi_tbt_hold.is_none());
                let g = s.vehicle_navi_guidance.as_ref().unwrap();
                assert_eq!(
                    (g.nav_type, g.modifier, g.distance, g.label.as_str()),
                    ("notification", "sharp right", dist, "4시 방향 우회전")
                );
                let limit = d
                    .deceleration_candidates
                    .iter()
                    .find(|c| c.source == "hda_atc");
                if matches!(mode, 2 | 3) {
                    assert_eq!(d.source, "hda_atc");
                    assert_eq!(
                        d.desired_speed,
                        super::current_speed(dist - 5. * 25. / 3.6, (25., 2.), 1.2)
                    );
                    let limit = limit.unwrap();
                    assert_eq!((limit.target_kph, limit.distance_m), (25., dist));
                } else {
                    assert!(limit.is_none());
                    assert_ne!(d.source, "hda_atc");
                }
            }
            let next = s.tick(input(
                103.,
                CarState {
                    vehicle_navi_turn_distance: 572.,
                    ..ordinary
                },
            ));
            assert!(s.vehicle_navi_guidance.is_none());
            assert_eq!((s.nav.turn_info, s.nav.x_turn_distance), (2, 572.));
            assert!(next.desired_speed > 25.);
        }

        let mut s = stock_vnavi_serv();
        s.settings.turn_speed_mode = 1;
        s.settings.curve_lower_limit = 10.;
        let mut lower = input(103., approach.clone());
        lower.vision_speed = -18.;
        let d = s.tick(lower);
        assert_eq!((d.source.as_str(), d.desired_speed), ("vturn", 18.));
        assert!(d
            .deceleration_candidates
            .iter()
            .any(|c| c.source == "hda_atc"));
        for mutate in [
            |c: &mut CarState| c.can_valid = false,
            |c: &mut CarState| c.can_timeout = true,
            |c: &mut CarState| c.car_state_invalid = true,
            |c: &mut CarState| c.vehicle_navi_available = false,
            |c: &mut CarState| c.vehicle_navi_mainline = true,
            |c: &mut CarState| c.navi_motorway = true,
            |c: &mut CarState| c.navi_roundabout = true,
            |c: &mut CarState| c.vehicle_navi_controlled_access_road = true,
            |c: &mut CarState| c.vehicle_navi_curve_road_allowed = true,
            |c: &mut crate::serv::CarState| c.vehicle_navi_turn_display_type = 0x45,
            |c: &mut CarState| c.vehicle_navi_turn_source = 2,
            |c: &mut CarState| c.vehicle_navi_turn_distance = f64::NAN,
            |c: &mut CarState| c.vehicle_navi_turn_distance = 101.,
            |c: &mut CarState| c.vehicle_navi_turn_distance = 0.,
            |c: &mut CarState| c.vehicle_navi_turn_distance_unconfirmed = true,
        ] {
            let mut car = approach.clone();
            mutate(&mut car);
            let d = s.tick(input(104., car));
            assert_ne!(d.source, "hda_atc");
            assert!(!d
                .deceleration_candidates
                .iter()
                .any(|c| c.source == "hda_atc"));
        }
        s.nav.active_count = 80;
        assert_ne!(s.tick(input(104.5, approach.clone())).source, "hda_atc");
        assert!(s.vehicle_navi_guidance.is_none());
        s.nav.active_count = 0;
        s.settings.vehicle_navi_route_drive = false;
        assert_ne!(s.tick(input(105., approach)).source, "hda_atc");
        assert!(s.vehicle_navi_guidance.is_none());
    }

    #[test]
    fn stock_vnavi_tick_mapbox_arrival_priority_and_hda_atc_release() {
        use crate::serv::{CarState, InstructionInput, TickInput};

        let mut s = stock_vnavi_serv();
        let stock_car = CarState {
            v_ego: 50. / 3.6,
            can_valid: true,
            vehicle_navi_turn_info: 2,
            vehicle_navi_turn_distance: 35.,
            vehicle_navi_turn_display_type: 0x43,
            vehicle_navi_turn_source: 1,
            ..CarState::default()
        };
        let arrival = InstructionInput {
            distance_remaining: 0.4,
            time_remaining: 1.,
            speed_limit: 50. / 3.6,
            maneuver_distance: 0.4,
            primary_text: "Arrive".into(),
            kind: "arrive".into(),
            modifier: "straight".into(),
        };
        // Mapbox arrival (< 1 m) keeps priority over stock vNAVI.
        let d1 = s.tick(TickInput {
            now: 100.,
            car: Some(stock_car.clone()),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: Some(arrival),
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        });
        assert!(!d1.vehicle_navi_atc_active);
        assert!(s.mapbox_nav_active);

        // Once Mapbox instruction drops, stock vNAVI activates with hda_atc and hda provider.
        let d2 = s.tick(TickInput {
            now: 100.1,
            car: Some(stock_car),
            selfdrive_alive: true,
            distance_traveled: 1.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        });
        assert!(d2.vehicle_navi_atc_active);
        assert_eq!(d2.source, "hda_atc");
        assert_eq!(d2.decel_provider, "hda");
        assert!(d2.deceleration_candidates.iter().any(|c| c.source == "hda_atc"));
    }

    fn stock_turn_tick(
        s: &mut CarrotServ,
        now: f64,
        side: i64,
        distance: f64,
        long_active_at: Option<f64>,
        edit: impl FnOnce(&mut crate::serv::CarState),
        nav_instruction: Option<crate::serv::InstructionInput>,
    ) -> crate::serv::Decision {
        let mut car = crate::serv::CarState {
            v_ego: 30. / 3.6,
            can_valid: true,
            vehicle_navi_available: true,
            vehicle_navi_turn_info: side as i8,
            vehicle_navi_turn_distance: distance,
            vehicle_navi_turn_display_type: if side == 1 { 0x46 } else { 0x43 },
            vehicle_navi_turn_source: 1,
            ..Default::default()
        };
        edit(&mut car);
        s.tick(crate::serv::TickInput {
            now,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction,
            lane_change_wait: 0,
            long_active_at,
            v2_motorway: None,
        })
    }

    #[test]
    fn city_turn_probe_diagnostics_never_create_a_curve() {
        let path = std::env::temp_dir().join(format!("turn-probe-{}.json", std::process::id()));
        let mut s = stock_vnavi_serv();
        s.settings.auto_turn_speed = 25.;
        s.turn_status_reader.status_override = None;
        s.turn_status_reader.path_override = Some(path.clone());
        let _ = std::fs::remove_file(&path);
        for (data, expected) in [
            ("", (1, 1, 0.)),
            ("{}", (1, 2, 0.)),
            ("{", (1, 3, 0.)),
            (r#"{"curveReason":12}"#, (1, 12, 0.)),
            (
                r#"{"type":"turn","modifier":"right","distance":22,"mono":100,"angle":90,"curveReason":17}"#,
                (3, 17, 0.),
            ),
            (
                r#"{"type":"turn","modifier":"right","distance":22,"mono":100,"angle":90}"#,
                (3, 4, 0.),
            ),
            (
                r#"{"type":"turn","modifier":"right","distance":22,"mono":100,"angle":90,"curve":[22]}"#,
                (3, 3, 0.),
            ),
            (
                r#"{"type":"turn","modifier":"right","distance":22,"mono":100,"angle":90,"curve":[22,16]}"#,
                (6, 0, 16.),
            ),
        ] {
            if !data.is_empty() {
                std::fs::write(&path, data).unwrap();
            }
            s.turn_status_reader.last_read = None;
            let d = stock_turn_tick(&mut s, 100., 2, 22., Some(100.), |_| {}, None);
            let reader = &s.turn_status_reader;
            assert_eq!(
                (reader.city_status, reader.city_reason, reader.city_radius_m),
                expected,
                "{data}"
            );
            let c = d
                .deceleration_candidates
                .iter()
                .find(|c| c.source == "hda_atc")
                .unwrap();
            assert_eq!(c.target_kph, if expected.2 == 0. { 25. } else { 20. });
        }
        std::fs::remove_file(&path).unwrap();
        stock_turn_tick(
            &mut s,
            101.,
            -1,
            0.,
            None,
            |c| c.vehicle_navi_turn_display_type = 0,
            None,
        );
        let reader = &s.turn_status_reader;
        assert_eq!(
            (reader.city_status, reader.city_reason, reader.city_radius_m),
            (0, 0, 0.)
        );
    }

    #[test]
    fn passed_stock_turn_may_continue_but_cannot_restart() {
        for (side, angle) in [(1, 39.), (2, -0.5)] {
            let mut s = stock_vnavi_serv();
            let tick = |s: &mut CarrotServ, now: f64, dist: f64, active: bool| {
                stock_turn_tick(
                    s,
                    now,
                    side,
                    dist,
                    active.then_some(now),
                    |c| {
                        c.vehicle_navi_turn_source = 2;
                        c.steering_angle_deg = angle;
                    },
                    None,
                )
            };
            assert!(!tick(&mut s, 100., 4., true).vehicle_navi_atc_blocked);
            assert!(!tick(&mut s, 100.1, -1., true).vehicle_navi_atc_blocked);
            assert!(tick(&mut s, 100.2, -10., false).vehicle_navi_atc_blocked);
            for (now, dist) in [(100.3, -24.), (100.4, -27.), (100.5, -34.)] {
                let d = tick(&mut s, now, dist, true);
                assert_eq!(s.nav.turn_info, side);
                assert!(d.vehicle_navi_atc_blocked && d.atc_type == "none");
            }
            assert!(!tick(&mut s, 100.6, 16., true).vehicle_navi_atc_blocked);
        }
    }

    #[test]
    fn left_notice_replaces_only_a_spent_interrupted_turn() {
        for active in [false, true] {
            let mut s = stock_vnavi_serv();
            stock_turn_tick(&mut s, 100., 1, 0., active.then_some(100.), |_| {}, None);
            s.vehicle_navi_tbt_hold.as_mut().unwrap().dist_m = -12.;
            let d = stock_turn_tick(
                &mut s,
                100.1,
                -1,
                0.,
                active.then_some(100.1),
                |c| {
                    c.vehicle_navi_turn_display_type = 0x45;
                    c.vehicle_navi_turn_notice_distance = 568.;
                },
                None,
            );
            assert_eq!(s.vehicle_navi_tbt_hold.is_some(), active);
            if !active {
                assert_eq!(s.vehicle_navi_guidance.unwrap().modifier, "slight left");
                assert_eq!(d.atc_type, "none");
                assert_ne!(d.source, "hda_atc");
            }
        }
    }

    fn retained_turn_tick(
        s: &mut CarrotServ,
        now: f64,
        distance_traveled: f64,
        side: i8,
        distance: f64,
        active: bool,
    ) -> crate::serv::Decision {
        s.tick(crate::serv::TickInput {
            now,
            distance_traveled,
            car: Some(crate::serv::CarState {
                v_ego: 7.,
                can_valid: true,
                vehicle_navi_available: true,
                vehicle_navi_turn_source: 1,
                vehicle_navi_turn_info: side,
                vehicle_navi_turn_display_type: if side == 1 { 0x47 } else { 0x42 },
                vehicle_navi_turn_distance: distance,
                ..Default::default()
            }),
            selfdrive_alive: true,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: active.then_some(now),
            v2_motorway: None,
        })
    }

    #[test]
    fn held_positive_turn_is_not_a_fresh_turn_after_long_resume() {
        for (interrupted, allow) in [(true, false), (false, false), (true, true)] {
            let mut s = stock_vnavi_serv();
            s.settings.vehicle_navi_allow_without_long = allow;
            retained_turn_tick(&mut s, 100., 0., 1, 15., true);
            retained_turn_tick(&mut s, 100.1, 0., 1, 15., !interrupted);
            for now in [100.7, 100.8, 100.9] {
                let d = retained_turn_tick(&mut s, now, 12., 2, 5288., true);
                assert_eq!((s.nav.turn_info, s.nav.x_turn_distance), (1, 3.));
                assert_eq!(d.vehicle_navi_atc_blocked, interrupted && !allow);
                assert_eq!(d.atc_type == "none", d.vehicle_navi_atc_blocked);
            }
            let d = retained_turn_tick(&mut s, 103., 52., 2, 5248., true);
            assert!(!d.vehicle_navi_atc_blocked && s.nav.turn_info == 2);
        }
    }

    #[test]
    fn stale_zero_turn_requires_time_and_forward_motion() {
        for (seconds, travel, interrupted, blocked) in [
            (1.5, 9.8, true, true),
            (1.5, 9.8, false, false),
            (12., 0., true, false),
            (1.5, 7., true, false),
            (0.4, 9.8, true, false),
        ] {
            let mut s = stock_vnavi_serv();
            for step in 0..=30 {
                let fraction = f64::from(step) / 30.;
                retained_turn_tick(
                    &mut s,
                    100. + seconds * fraction,
                    travel * fraction,
                    2,
                    0.,
                    !interrupted,
                );
            }
            let now = 100. + seconds;
            for t in [now, now + 0.05] {
                let d = retained_turn_tick(&mut s, t, travel, 2, 0., true);
                assert_eq!(d.vehicle_navi_atc_blocked, blocked);
                assert_eq!(d.atc_type == "none", blocked);
            }
            assert!(
                !retained_turn_tick(&mut s, now + 0.1, travel, 2, 7., true)
                    .vehicle_navi_atc_blocked
            );
        }
    }

    #[test]
    fn first_zero_excludes_travel_before_the_zero() {
        let mut s = stock_vnavi_serv();
        retained_turn_tick(&mut s, 100., 0., 2, 10., false);
        let d = retained_turn_tick(&mut s, 101.5, 10., 2, 0., true);
        assert!(!d.vehicle_navi_atc_blocked);
    }

    #[test]
    fn stock_turn_is_not_rejoined_after_longitudinal_control_returns_mid_steer() {
        for (side, angle) in [(1, 110.), (2, -90.)] {
            let mut s = stock_vnavi_serv();
            let d = stock_turn_tick(&mut s, 100., side, 14., Some(100.), |c| {
                c.brake_pressed = true;
                c.steering_angle_deg = angle;
            }, None);
            assert!(d.vehicle_navi_atc_blocked);
            for (i, steering) in [angle, 20., 0.].into_iter().enumerate() {
                let now = 100.1 + 0.1 * i as f64;
                let d = stock_turn_tick(&mut s, now, side, 14., Some(now), |c| {
                    c.steering_angle_deg = steering;
                }, None);
                assert!(d.vehicle_navi_atc_blocked && d.atc_type == "none");
                // Guidance stays on the screen.
                assert_eq!(s.nav.turn_info, side);
                assert!(d.vehicle_navi_atc_active);
            }
            let d = stock_turn_tick(&mut s, 100.4, side, 85., Some(100.4), |c| {
                // A cancel icon releases the intersection hold of the passed turn.
                c.vehicle_navi_turn_display_type = 0;
            }, None);
            assert!(!d.vehicle_navi_atc_blocked);
            let d = stock_turn_tick(&mut s, 100.5, side, 14., Some(100.5), |c| {
                c.steering_angle_deg = angle;
            }, None);
            assert!(!d.vehicle_navi_atc_blocked);
        }
    }

    /// One tick with a guided fork from ADASIS and no explicit turn.
    fn fork_tick(
        s: &mut CarrotServ,
        long: bool,
        edit: impl FnOnce(&mut crate::serv::CarState),
    ) -> crate::serv::Decision {
        let long_at = long.then_some(100.);
        stock_turn_tick(s, 100., -1, 0., long_at, |c| {
            c.v_ego = 15.;
            c.vehicle_navi_turn_source = 2;
            c.vehicle_navi_turn_display_type = 0;
            c.vehicle_navi_curve_road_allowed = true;
            c.vehicle_navi_curve_route_active = true;
            c.vehicle_navi_curve_route_state = 1;
            c.vehicle_navi_adasis_fork_side = 2;
            c.vehicle_navi_adasis_fork_distance = 150.;
            c.gear_drive = true;
            c.engaged_at = Some(100.);
            edit(c);
        }, None)
    }

    #[test]
    fn guided_fork_feeds_atc_until_eighty_metres() {
        for (side, info, label) in [(1, 3, "fork left"), (2, 4, "fork right")] {
            let mut s = stock_vnavi_serv();
            let d = fork_tick(&mut s, true, |c| c.vehicle_navi_adasis_fork_side = side);
            assert!(d.vehicle_navi_atc_active);
            assert_eq!((s.nav.turn_info, d.atc_type.as_str()), (info, label));
            // Without longitudinal control the guidance stays but ATC does not steer.
            let d = fork_tick(&mut s, false, |c| c.vehicle_navi_adasis_fork_side = side);
            assert!(d.vehicle_navi_atc_active && d.vehicle_navi_atc_blocked);
            assert_eq!((s.nav.turn_info, d.atc_type.as_str()), (info, "none"));
            s.settings.vehicle_navi_allow_without_long = true;
            let d = fork_tick(&mut s, false, |c| c.vehicle_navi_adasis_fork_side = side);
            assert_eq!(d.atc_type, label);
            let d = fork_tick(&mut s, true, |c| c.vehicle_navi_adasis_fork_distance = 80.);
            assert!(!d.vehicle_navi_atc_active);
            assert_eq!((s.nav.turn_info, d.atc_type.as_str()), (-1, "none"));
        }
        for (mode, label) in [(0, "none"), (1, "fork right"), (2, "fork right"), (3, "none")] {
            let mut s = stock_vnavi_serv();
            s.settings.auto_turn_control = mode;
            assert_eq!(fork_tick(&mut s, true, |_| {}).atc_type, label, "mode {mode}");
        }
    }

    #[test]
    fn guided_fork_needs_a_current_engaged_route_and_no_explicit_turn() {
        type Edit = fn(&mut crate::serv::CarState);
        let edits: [(&str, Edit); 16] = [
            ("side", |c| c.vehicle_navi_adasis_fork_side = 0),
            ("source", |c| c.vehicle_navi_turn_source = 1),
            ("can", |c| c.can_valid = false),
            ("timeout", |c| c.can_timeout = true),
            ("gear", |c| c.gear_drive = false),
            ("slow", |c| c.v_ego = 4.),
            ("road", |c| c.vehicle_navi_curve_road_allowed = false),
            ("route", |c| c.vehicle_navi_curve_route_active = false),
            ("reset", |c| c.vehicle_navi_curve_route_state = 2),
            ("uncertain", |c| c.vehicle_navi_turn_distance_unconfirmed = true),
            ("display", |c| c.vehicle_navi_turn_display_type = 0x43),
            ("disengaged", |c| c.engaged_at = None),
            ("stale", |c| c.engaged_at = Some(99.6)),
            ("future", |c| c.engaged_at = Some(100.1)),
            ("far", |c| c.vehicle_navi_adasis_fork_distance = 2000.5),
            ("nan", |c| c.vehicle_navi_adasis_fork_distance = f64::NAN),
        ];
        for (name, edit) in edits {
            let mut s = stock_vnavi_serv();
            assert!(!fork_tick(&mut s, true, edit).vehicle_navi_atc_active, "{name}");
        }
        for source in [1, 2] {
            let mut s = stock_vnavi_serv();
            fork_tick(&mut s, true, |c| {
                c.vehicle_navi_turn_source = source;
                c.vehicle_navi_turn_info = 1;
                c.vehicle_navi_turn_distance = 130.;
            });
            assert_eq!(s.nav.turn_info, 1);
        }
    }

    #[test]
    fn steering_only_opt_in_and_long_freshness_apply_to_stock_navigation_only() {
        let arrival = || crate::serv::InstructionInput {
            distance_remaining: 300.,
            time_remaining: 30.,
            speed_limit: 50. / 3.6,
            maneuver_distance: 35.,
            primary_text: "Right".into(),
            kind: "turn".into(),
            modifier: "right".into(),
        };
        for allow in [false, true] {
            let mut s = stock_vnavi_serv();
            s.settings.vehicle_navi_allow_without_long = allow;
            let d = stock_turn_tick(&mut s, 100., 2, 35., None, |_| {}, None);
            assert!(d.vehicle_navi_atc_active && s.nav.turn_info == 2);
            assert_eq!(d.atc_type != "none", allow);
            assert_ne!(d.vehicle_navi_atc_blocked, allow);
            let d = stock_turn_tick(&mut s, 100.1, 2, 35., None, |_| {}, Some(arrival()));
            assert!(!d.vehicle_navi_atc_requires_long && !d.vehicle_navi_atc_blocked);
            assert_ne!(d.atc_type, "none");
        }
        // A longActive receipt counts only while fresh and not from the future.
        for (at, blocked) in [(99.7, false), (99.6, true), (100.1, true)] {
            let mut s = stock_vnavi_serv();
            let d = stock_turn_tick(&mut s, 100., 2, 35., Some(at), |_| {}, None);
            assert_eq!(d.vehicle_navi_atc_blocked, blocked, "{at}");
        }
    }

    #[test]
    fn legacy_null_roadcate_and_v2_motorway_drive_atc_highway() {
        use crate::{navigation::{parse_legacy, NavigationRuntime}, serv::{CarState, TickInput}};

        let mut settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 25., "bump_time": 5., "bump_end_distance": 0.,
            "control_end": 6., "rear_hold_distance": 100., "control_mode": 2,
            "vehicle_can_control": 1, "school_control": false, "camera_control_mode": 1,
            "safety_factor": 1.0, "deceleration": 1.5, "countdown_mode": 0,
            "turn_speed_mode": 0, "map_turn_factor": 1.0, "auto_turn_speed": 30.,
            "auto_turn_map_change": 0, "auto_turn_control": 2, "auto_turn_end": 5.,
            "curve_lower_limit": 20., "is_metric": true, "road_limit_offset": -1.,
            "curve_factor": 1.0, "language": "en"
        }))
        .unwrap();
        settings.auto_turn_highway_speed = 65.;
        let mut nav = NavigationRuntime::default();
        let mut s = CarrotServ::new(settings);
        let car = CarState { v_ego: 80. / 3.6, can_valid: true, ..CarState::default() };

        // JSON null roadcate is absent, NOT motorway 0.
        let null_fields = parse_legacy(
            &serde_json::json!({"nRoadLimitSpeed": 100, "roadcate": null, "nTBTTurnType": 13, "nTBTDist": 100}),
            100.,
        )
        .unwrap();
        assert!(null_fields.control.road_category.is_none());
        assert!(nav.accept_legacy(null_fields, "legacy", 100.));
        let projected = nav.select(100., None).unwrap();
        s.project(projected);
        let d = s.tick(TickInput {
            now: 100.,
            car: Some(car.clone()),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        });
        assert!(d.desired_speed < 65., "null roadcate must use city turn speed, got {}", d.desired_speed);

        // Explicit roadcate=1 activates highway ATC speed 65.
        let hw_fields = parse_legacy(
            &serde_json::json!({"nRoadLimitSpeed": 100, "roadcate": 1, "nTBTTurnType": 13, "nTBTDist": 20}),
            101.,
        )
        .unwrap();
        assert!(nav.accept_legacy(hw_fields, "legacy", 101.));
        let projected = nav.select(101., None).unwrap();
        s.project(projected);
        let d_hw = s.tick(TickInput {
            now: 101.,
            car: Some(car.clone()),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        });
        assert_eq!(d_hw.desired_speed, 65.);

        // Stale roadcate (> 10 s old) falls back to city turn speed 30.
        let d_stale = s.tick(TickInput {
            now: 112.,
            car: Some(car.clone()),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: None,
        });
        assert_eq!(d_stale.desired_speed, 30.);

        // CarrotNaviV2 uses TickInput.v2_motorway directly.
        s.projected = None;
        s.navi_active = true;
        s.nav.turn_info = 2;
        s.nav.x_turn_distance = 20.;
        let d_v2_hw = s.tick(TickInput {
            now: 113.,
            car: Some(car.clone()),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: Some(true),
        });
        assert_eq!(d_v2_hw.desired_speed, 65.);
        let d_v2_city = s.tick(TickInput {
            now: 113.1,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
            long_active_at: None,
            v2_motorway: Some(false),
        });
        assert_eq!(d_v2_city.desired_speed, 30.);
    }
}
