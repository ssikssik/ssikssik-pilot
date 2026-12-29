use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub enum EventType {
    Enable,
    PreEnable,
    OverrideLateral,
    OverrideLongitudinal,
    NoEntry,
    Warning,
    UserDisable,
    SoftDisable,
    ImmediateDisable,
    Permanent,
}

impl EventType {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Enable => "enable",
            Self::PreEnable => "preEnable",
            Self::OverrideLateral => "overrideLateral",
            Self::OverrideLongitudinal => "overrideLongitudinal",
            Self::NoEntry => "noEntry",
            Self::Warning => "warning",
            Self::UserDisable => "userDisable",
            Self::SoftDisable => "softDisable",
            Self::ImmediateDisable => "immediateDisable",
            Self::Permanent => "permanent",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub enum State {
    #[default]
    Disabled,
    PreEnabled,
    Enabled,
    SoftDisabling,
    Overriding,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Flags {
    pub enabled: bool,
    pub active: bool,
}

impl State {
    pub const fn flags(self) -> Flags {
        match self {
            Self::Disabled => Flags {
                enabled: false,
                active: false,
            },
            Self::PreEnabled => Flags {
                enabled: true,
                active: false,
            },
            Self::Enabled | Self::SoftDisabling | Self::Overriding => Flags {
                enabled: true,
                active: true,
            },
        }
    }
}

#[derive(Serialize)]
pub struct StateMachine {
    pub state: State,
    pub soft_disable_timer: u32,
    pub current_alert_types: Vec<EventType>,
}

impl Default for StateMachine {
    fn default() -> Self {
        let mut current_alert_types = Vec::with_capacity(4);
        current_alert_types.push(EventType::Permanent);
        Self {
            state: State::Disabled,
            soft_disable_timer: 0,
            current_alert_types,
        }
    }
}

impl StateMachine {
    pub fn update(&mut self, events: &[EventType]) -> Flags {
        use EventType as E;
        self.soft_disable_timer = self.soft_disable_timer.saturating_sub(1);
        self.current_alert_types.clear();
        self.current_alert_types.push(E::Permanent);
        let has = |event| events.contains(&event);
        let overriding = has(E::OverrideLateral) || has(E::OverrideLongitudinal);
        if self.state.flags().enabled && has(E::UserDisable) {
            self.state = State::Disabled;
            self.current_alert_types.push(E::UserDisable);
        } else if self.state.flags().enabled && has(E::ImmediateDisable) {
            self.state = State::Disabled;
            self.current_alert_types.push(E::ImmediateDisable);
        } else {
            match self.state {
                State::Disabled => {
                    if has(E::Enable) {
                        if has(E::NoEntry) {
                            self.current_alert_types.push(E::NoEntry);
                        } else {
                            self.state = if has(E::PreEnable) {
                                State::PreEnabled
                            } else if overriding {
                                State::Overriding
                            } else {
                                State::Enabled
                            };
                            self.current_alert_types.push(E::Enable);
                        }
                    }
                }
                State::Enabled => {
                    if has(E::SoftDisable) {
                        self.soft_disable();
                    } else if overriding {
                        self.state = State::Overriding;
                        self.overrides();
                    }
                }
                State::SoftDisabling => {
                    if !has(E::SoftDisable) {
                        self.state = State::Enabled;
                    } else if self.soft_disable_timer > 0 {
                        self.current_alert_types.push(E::SoftDisable);
                    } else {
                        self.state = State::Disabled;
                    }
                }
                State::PreEnabled => {
                    if has(E::PreEnable) {
                        self.current_alert_types.push(E::PreEnable);
                    } else {
                        self.state = State::Enabled;
                    }
                }
                State::Overriding => {
                    if has(E::SoftDisable) {
                        self.soft_disable();
                    } else if overriding {
                        self.overrides();
                    } else {
                        self.state = State::Enabled;
                    }
                }
            }
        }
        let flags = self.state.flags();
        if flags.active {
            self.current_alert_types.push(E::Warning);
        }
        flags
    }

    fn soft_disable(&mut self) {
        self.state = State::SoftDisabling;
        self.soft_disable_timer = 300;
        self.current_alert_types.push(EventType::SoftDisable);
    }

    fn overrides(&mut self) {
        self.current_alert_types
            .extend([EventType::OverrideLateral, EventType::OverrideLongitudinal]);
    }
}

#[cfg(test)]
mod tests {
    use super::{EventType as T, State, StateMachine};
    use crate::events::{Catalog, Events};
    use openpilot_cereal::log_capnp::onroad_event::EventName::{self, *};

    // Use the C4 alert catalog and the same event ordering as controller::step.
    // A gas override is deliberately distinct from DisengageOnAccelerator.
    fn step(
        machine: &mut StateMachine,
        events: &mut Events,
        names: &[EventName],
        state: State,
        alerts: &[T],
    ) {
        events.clear();
        for name in names {
            events.add(*name, false);
        }
        let types = events
            .names()
            .iter()
            .flat_map(|name| events.categories(*name).map(|item| item.category))
            .collect::<Vec<_>>();
        let flags = machine.update(&types);
        assert_eq!(machine.state, state, "{names:?}");
        assert_eq!(flags.enabled, state != State::Disabled);
        assert_eq!(
            flags.active,
            matches!(
                state,
                State::Enabled | State::Overriding | State::SoftDisabling
            )
        );
        assert_eq!(machine.current_alert_types, alerts, "{names:?}");
    }

    #[test]
    fn disengagement_has_priority_and_clearing_faults_is_not_an_enable() {
        use State::*;
        use T::{
            Enable, ImmediateDisable, NoEntry, OverrideLateral, OverrideLongitudinal, Permanent,
            SoftDisable, UserDisable, Warning,
        };
        let mut events = Events::new(Catalog::load(true).unwrap());
        for (fault, reason) in [
            (PedalPressed, UserDisable),
            (ButtonCancel, UserDisable),
            (WrongGear, UserDisable),
            (CruiseDisabled, ImmediateDisable),
            (CanError, ImmediateDisable),
        ] {
            let mut machine = StateMachine::default();
            let mut tick = |names: &[EventName], state, alerts: &[T]| {
                step(&mut machine, &mut events, names, state, alerts)
            };
            tick(&[ButtonEnable], Enabled, &[Permanent, Enable, Warning]);
            tick(
                &[SteerOverride, GasPressedOverride, DriverDistracted3],
                Overriding,
                &[Permanent, OverrideLateral, OverrideLongitudinal, Warning],
            );
            tick(
                &[SteerOverride, SensorDataInvalid],
                SoftDisabling,
                &[Permanent, SoftDisable, Warning],
            );
            tick(
                &[SteerOverride, SensorDataInvalid, CanError, fault],
                Disabled,
                &[Permanent, reason],
            );
            tick(&[], Disabled, &[Permanent]);
            tick(&[ButtonEnable, WrongGear], Disabled, &[Permanent, NoEntry]);
            tick(
                &[ButtonEnable, SensorDataInvalid],
                Disabled,
                &[Permanent, NoEntry],
            );
            tick(&[GasPressedOverride], Disabled, &[Permanent]);
            tick(&[ButtonEnable], Enabled, &[Permanent, Enable, Warning]);
        }
    }

    #[test]
    fn transient_sensor_recovery_and_soft_timeout_are_distinct() {
        use State::*;
        use T::{Permanent, SoftDisable, Warning};
        let mut events = Events::new(Catalog::load(true).unwrap());
        let mut machine = StateMachine::default();
        let mut tick = |names: &[EventName], state, alerts: &[T]| {
            step(&mut machine, &mut events, names, state, alerts)
        };
        tick(&[ButtonEnable], Enabled, &[Permanent, T::Enable, Warning]);
        tick(
            &[SensorDataInvalid],
            SoftDisabling,
            &[Permanent, SoftDisable, Warning],
        );
        tick(&[DriverDistracted3], Enabled, &[Permanent, Warning]);
        for _ in 0..300 {
            tick(
                &[SensorDataInvalid, DriverDistracted3],
                SoftDisabling,
                &[Permanent, SoftDisable, Warning],
            );
        }
        tick(&[SensorDataInvalid], Disabled, &[Permanent]);
        tick(&[], Disabled, &[Permanent]);
    }
}
