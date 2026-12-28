use super::{data_limit, Context};
use crate::{
    assets::Texture,
    callback::Callback,
    draw::Draw,
    keyboard::{Keyboard, KeyboardOptions},
    list::{ButtonAction, ListItem, MultipleButtonAction, TextAction, ToggleAction},
    scroller_tici::Scroller,
    widget::{Frame, Property, RenderResult, Widget, WidgetHandle, WidgetState},
    Error,
};
use openpilot_wifi::{Command, Event, MeteredType};
use std::{
    cell::{Cell, RefCell},
    collections::VecDeque,
    rc::Rc,
};
#[derive(Clone, Copy)]
pub(super) enum Action {
    Tether,
    Password,
    Cellular,
    DataLimit,
    DataLimitChanged,
    Roaming,
    CellMetered,
    SplitDownload,
    Apn,
    WifiMetered(usize),
    Hidden,
}
pub struct AdvancedNetworkSettings {
    pub state: WidgetState,
    pub show_cell_settings: Property<bool>,
    pub share_cellular: Property<bool>,
    /// False on C3: ModemManager owns that modem and does not read the switch.
    pub cellular_switch: bool,
    pub keyboard: WidgetHandle,
    pub scroller: Scroller,
    pub(super) context: Context,
    pub(super) params: Rc<openpilot_params::Params>,
    pub(super) tether_enabled: Rc<Cell<bool>>,
    pub(super) password_enabled: Rc<Cell<bool>>,
    pub(super) metered_enabled: Rc<Cell<bool>>,
    pub(super) errors: Rc<RefCell<Vec<Error>>>,
    events: Rc<RefCell<VecDeque<Event>>>,
    pub(super) actions: Rc<RefCell<VecDeque<Action>>>,
}
impl AdvancedNetworkSettings {
    pub fn item(&mut self, index: usize) -> Result<&mut ListItem, Error> {
        self.scroller
            .item_mut::<ListItem>(index)
            .ok_or(Error::Contract("network settings item missing"))
    }
    fn network_updated(&mut self) -> Result<(), Error> {
        let snapshot = self.context.session.snapshot();
        self.tether_enabled.set(true);
        self.item(0)?
            .action_mut::<ToggleAction>()
            .ok_or(Error::Contract("tether action missing"))?
            .toggle
            .set_value(snapshot.tethering_active);
        self.password_enabled.set(true);
        let enabled = !snapshot.tethering_active && !snapshot.ipv4_address.is_empty();
        self.metered_enabled.set(enabled);
        self.item(8)?
            .action_mut::<MultipleButtonAction>()
            .ok_or(Error::Contract("metered action missing"))?
            .selected = if enabled {
            match snapshot.current_network_metered {
                MeteredType::Unknown => 0,
                MeteredType::Yes => 1,
                MeteredType::No => 2,
            }
        } else {
            0
        };
        Ok(())
    }
    /// The cellular settings can also be changed from the web.
    pub(super) fn refresh_cellular(&mut self) -> Result<(), Error> {
        for (index, key) in [
            (3, "GsmEnabled"),
            (5, "GsmRoaming"),
            (7, "GsmMetered"),
            (10, "SsikssikSplitDownload"),
        ] {
            let value = self
                .params
                .get_bool(key)
                .map_err(|error| Error::Io(std::io::Error::other(error)))?;
            self.item(index)?
                .action_mut::<ToggleAction>()
                .ok_or(Error::Contract("network toggle missing"))?
                .toggle
                .set_value(value);
        }
        self.refresh_data_limit()
    }
    pub(super) fn data_limit(&self) -> Result<i32, Error> {
        let raw = self
            .params
            .get("GsmDataLimit")
            .map_err(|error| Error::Io(std::io::Error::other(error)))?;
        Ok(raw
            .and_then(|raw| String::from_utf8(raw).ok()?.trim().parse().ok())
            .unwrap_or(0))
    }
    pub(super) fn refresh_data_limit(&mut self) -> Result<(), Error> {
        let text = data_limit::usage_text(self.data_limit()?, data_limit::month_used());
        self.item(4)?
            .action_mut::<ButtonAction>()
            .ok_or(Error::Contract("data limit action missing"))?
            .value = text.into();
        Ok(())
    }
    pub(super) fn toggle_value(&mut self, index: usize) -> Result<bool, Error> {
        Ok(self
            .item(index)?
            .action_mut::<ToggleAction>()
            .ok_or(Error::Contract("network toggle missing"))?
            .toggle
            .value())
    }
}
impl Widget for AdvancedNetworkSettings {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn update(&mut self, _: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        self.context.session.process()?;
        loop {
            let event = self.events.borrow_mut().pop_front();
            match event {
                Some(Event::NetworksUpdated(_)) => self.network_updated()?,
                Some(
                    Event::NeedAuth(_)
                    | Event::Activated
                    | Event::Forgotten(_)
                    | Event::Disconnected,
                ) => {}
                None => break,
            }
        }
        let visible = self.show_cell_settings.get();
        self.context
            .session
            .send(Command::SetIpv4Forward(self.share_cellular.get()))?;
        for index in [3, 4] {
            self.item(index)?.state.visible = self.cellular_switch.into();
        }
        for index in [5, 6, 7] {
            self.item(index)?.state.visible = visible.into();
        }
        if let Some(error) = self.errors.borrow_mut().pop() {
            return Err(error);
        }
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        self.scroller.set_rect(self.state.rect);
        self.scroller.render(frame, draw)?;
        loop {
            let action = self.actions.borrow_mut().pop_front();
            let Some(action) = action else { break };
            self.perform(action, frame)?;
        }
        Ok(RenderResult::None)
    }
}

mod build;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{WifiBackend, WifiSession};
    use openpilot_wifi::Snapshot;

    struct NoWifi;
    impl WifiBackend for NoWifi {
        fn snapshot(&self) -> Result<Snapshot, Error> {
            Ok(Snapshot::default())
        }
        fn drain_events(&self) -> Result<Vec<Event>, Error> {
            Ok(Vec::new())
        }
        fn send(&self, _: Command) -> Result<(), Error> {
            Ok(())
        }
    }

    #[test]
    fn cellular_settings_changed_from_the_web_are_shown() {
        let root = std::env::temp_dir().join(format!("cellular-ui-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let params = Rc::new(openpilot_params::Params::open(&root, "params").unwrap());
        params.put_bool("GsmEnabled", true).unwrap();
        let context = Context {
            session: WifiSession::new(NoWifi).unwrap(),
            translate: Rc::new(str::to_owned),
        };
        let texture = Texture {
            id: 0,
            width: 1.0,
            height: 1.0,
        };
        let mut settings =
            AdvancedNetworkSettings::new(context, params.clone(), |_, _| Ok(texture)).unwrap();
        for (index, title, key) in [
            (3, "Enable Cellular", "GsmEnabled"),
            (5, "Enable Roaming", "GsmRoaming"),
            (7, "Cellular Metered", "GsmMetered"),
            (10, "Wi-Fi + LTE updates", "SsikssikSplitDownload"),
        ] {
            assert_eq!(settings.item(index).unwrap().title.get(), title);
            let changed = !settings.toggle_value(index).unwrap();
            assert_eq!(changed, key != "GsmEnabled");
            params.put_bool(key, changed).unwrap();
            settings.refresh_cellular().unwrap();
            assert_eq!(settings.toggle_value(index).unwrap(), changed);
        }
        let shown = |settings: &mut AdvancedNetworkSettings| {
            let item = settings.item(4).unwrap();
            assert_eq!(item.title.get(), "Monthly Cellular Limit");
            item.action_mut::<ButtonAction>().unwrap().value.get()
        };
        assert!(!shown(&mut settings).contains('/'));
        params.put("GsmDataLimit", b"1500").unwrap();
        settings.refresh_cellular().unwrap();
        assert!(shown(&mut settings).ends_with(" / 1.5 GB"));
        std::fs::remove_dir_all(root).unwrap();
    }
}
