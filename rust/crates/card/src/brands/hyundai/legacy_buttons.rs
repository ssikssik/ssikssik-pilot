use super::{
    parser_inputs::Channel,
    state::State,
    state_fields::{buttons, byte, extend, CRUISE_BUTTONS},
    Error,
};
use openpilot_cereal::car_capnp::car_state::button_event::Type;

/// Some MODE switches select the stock limiter with a separate CLU11 pulse.
#[derive(Debug, Default)]
pub struct Limiter {
    down: bool,
}

impl Limiter {
    /// Track the switch even when main wins, so a held button cannot cancel on the next frame.
    fn pressed(&mut self, samples: &[f64]) -> bool {
        let mut pressed = false;
        for value in samples {
            let down = *value != 0.;
            pressed |= down && !self.down;
            self.down = down;
        }
        pressed
    }
}

const fn main_enabled(enabled: bool, main_pressed: bool, limiter_pressed: bool) -> bool {
    if main_pressed {
        !enabled
    } else {
        enabled && !limiter_pressed
    }
}

pub fn update(state: &mut State, now: u64) -> Result<Vec<(bool, Type)>, Error> {
    let previous = state.cruise_buttons.back().copied().ok_or(Error::Numeric)?;
    let previous_main = state.main_buttons.back().copied().ok_or(Error::Numeric)?;
    let cruise = if (state.capabilities.alt_lfa_button
        && state
            .inputs
            .signal(Channel::Pt, "CRUISE_BUTTON_LFA", "CruiseSwLfa", now)?
            > 0.)
        || (state.capabilities.lfa_button
            && state
                .inputs
                .signal(Channel::Pt, "BCM_PO_11", "LFA_Pressed", now)?
                == 1.)
    {
        vec![5]
    } else if state.capabilities.alt_cruise_button {
        vec![byte(state.inputs.signal(
            Channel::Pt,
            "CRUISE_BUTTON_ALT",
            "CruiseSwState",
            now,
        )?)?]
    } else {
        state
            .inputs
            .all(Channel::Pt, "CLU11", "CF_Clu_CruiseSwState", now)?
            .into_iter()
            .map(byte)
            .collect::<Result<Vec<_>, _>>()?
    };
    extend(&mut state.cruise_buttons, cruise);
    let main = if state.capabilities.alt_cruise_button {
        state
            .inputs
            .all(Channel::Pt, "CRUISE_BUTTON_ALT", "CruiseSwMain", now)?
    } else {
        state
            .inputs
            .all(Channel::Pt, "CLU11", "CF_Clu_CruiseSwMain", now)?
    };
    extend(
        &mut state.main_buttons,
        main.into_iter().map(byte).collect::<Result<Vec<_>, _>>()?,
    );
    let current = state.cruise_buttons.back().copied().ok_or(Error::Numeric)?;
    let current_main = state.main_buttons.back().copied().ok_or(Error::Numeric)?;
    let mut events = buttons(current, previous, CRUISE_BUTTONS);
    events.extend(buttons(
        current_main,
        previous_main,
        &[(1, Type::MainCruise)],
    ));
    state
        .inputs
        .captures
        .insert("mdps12", (Channel::Pt, "MDPS12"));
    let limiter_pressed = if let Some(limiter) = &mut state.limiter {
        limiter.pressed(
            &state
                .inputs
                .all(Channel::Pt, "CLU11", "CF_Clu_SldMainSW", now)?,
        )
    } else {
        false
    };
    state.main_enabled = main_enabled(
        state.main_enabled,
        previous_main == 0 && current_main != 0,
        limiter_pressed,
    );
    Ok(events)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_button_cycles_cruise_limiter_off_cruise() {
        let mut limiter = Limiter::default();
        let mut enabled = false;
        for (samples, main, want) in [
            (&[0.][..], true, true),
            (&[1.], false, false),
            (&[0., 1.], false, false),
            (&[0.], true, true),
        ] {
            enabled = main_enabled(enabled, main, limiter.pressed(samples));
            assert_eq!(enabled, want);
        }
    }

    #[test]
    fn main_wins_over_simultaneous_and_held_limiter() {
        let mut limiter = Limiter::default();
        let mut enabled = main_enabled(false, true, limiter.pressed(&[1.]));
        assert!(enabled);
        for samples in [&[][..], &[1.]] {
            enabled = main_enabled(enabled, false, limiter.pressed(samples));
            assert!(enabled);
        }
        assert!(!main_enabled(
            enabled,
            false,
            limiter.pressed(&[0., 1., 0.])
        ));
    }
}
