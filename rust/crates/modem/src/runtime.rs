use crate::{
    at,
    config::Config,
    monotonic, observe, ppp,
    state::{registration, Snapshot, State},
    Error,
};
use std::{
    fs,
    io::Write,
    os::unix::fs::PermissionsExt,
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

const CONFIGURE_COMMON: &[&str] = &[
    "AT+CGDCONT=0,\"IP\",\"\"",
    "AT+QNVW=5280,0,\"0102000000000000\"",
    "AT+QNVFW=\"/nv/item_files/ims/IMS_enable\",00",
    "AT+QNVFW=\"/nv/item_files/modem/mmode/ue_usage_setting\",01",
];

const CONFIGURE_TIZI: &[&str] = &[
    "AT+CGDCONT=0,\"IP\",\"\"",
    "AT+QNVW=5280,0,\"0102000000000000\"",
    "AT+QNVFW=\"/nv/item_files/ims/IMS_enable\",00",
    "AT+QNVFW=\"/nv/item_files/modem/mmode/ue_usage_setting\",01",
    "AT+QSIMDET=1,0",
    "AT+QSIMSTAT=1",
];

pub fn configure_commands(device_type: &str, modem_version: &str) -> &'static [&'static str] {
    if !modem_version.starts_with("EC20") && !modem_version.starts_with("EG25") {
        return &[];
    }
    if device_type == "tizi" {
        CONFIGURE_TIZI
    } else {
        CONFIGURE_COMMON
    }
}

pub struct Modem {
    pub config: Config,
    pub snapshot: Snapshot,
    pub session: ppp::Session,
    device_type: String,
    sim_change: bool,
    apn: String,
    roaming_allowed: bool,
    last_iccid_check: f64,
}
impl Modem {
    pub fn new(config: Config) -> Result<Self, Error> {
        let device_type = config.resolve_device_type()?;
        Ok(Self {
            config,
            snapshot: Snapshot::default(),
            session: ppp::Session::default(),
            device_type,
            sim_change: false,
            apn: String::new(),
            roaming_allowed: true,
            last_iccid_check: 0.0,
        })
    }
    pub fn device_type(&self) -> &str {
        &self.device_type
    }
    pub fn publish(&mut self) -> Result<(), Error> {
        self.snapshot.seconds_since_boot = monotonic();
        let parent = self
            .config
            .state
            .parent()
            .ok_or(Error::Contract("state path needs a parent"))?;
        let mut file = tempfile::NamedTempFile::new_in(parent)?;
        serde_json::to_writer_pretty(&mut file, &self.snapshot)?;
        file.flush()?;
        file.as_file()
            .set_permissions(fs::Permissions::from_mode(0o644))?;
        file.persist(&self.config.state)
            .map_err(|error| error.error)?;
        Ok(())
    }
    fn enabled(&self) -> Result<bool, Error> {
        Ok(self.config.param("GsmEnabled")? != "0" && self.config.param("GsmDataBlocked")? != "1")
    }
    fn roaming(&self) -> Result<bool, Error> {
        Ok(self.snapshot.iccid.starts_with("8985235") || self.config.param("GsmRoaming")? == "1")
    }
    fn initializing(&mut self) -> Result<State, Error> {
        if !self.config.at_port.exists() {
            return Ok(State::Initializing);
        }
        self.session.kill(&self.config)?;
        ppp::cleanup(&self.config)?;
        for command in at::INIT {
            at::command(&self.config, command);
        }
        let response = at::command(&self.config, "AT+CGMI");
        if response.first().is_none_or(|line| line.starts_with("AT")) {
            return Ok(State::Initializing);
        }
        let mut identity = self.snapshot.clone();
        observe::identity(&self.config, &mut identity);
        if identity.imei.is_empty() {
            return Ok(State::Initializing);
        }
        for command in configure_commands(&self.device_type, &identity.modem_version) {
            at::command(&self.config, command);
        }
        self.snapshot = identity;
        self.apn = self.config.param("GsmApn")?;
        self.roaming_allowed = self.roaming()?;
        at::command(
            &self.config,
            &format!("AT+CGDCONT=1,\"IP\",\"{}\"", self.apn),
        );
        self.sim_change = false;
        self.publish()?;
        Ok(State::Searching)
    }
    fn idle(&self) -> State {
        if self.sim_change || !self.config.at_port.exists() {
            State::Disconnecting
        } else {
            State::Searching
        }
    }
    fn searching(&mut self) -> Result<State, Error> {
        if self.snapshot.sim_state == "ABSENT" || !self.enabled()? {
            return Ok(self.idle());
        }
        self.roaming_allowed = self.roaming()?;
        let Some(value) = at::value(&self.config, "AT+CREG?", "+CREG:").filter(|v| !v.is_empty())
        else {
            return Ok(self.idle());
        };
        let reg = registration(&value);
        let greg =
            registration(&at::value(&self.config, "AT+CGREG?", "+CGREG:").unwrap_or_default());
        if reg == "roaming" && !self.roaming_allowed {
            self.snapshot.registration = reg.into();
            self.publish()?;
            return Ok(State::Searching);
        }
        if matches!(reg, "home" | "roaming") && matches!(greg, "home" | "roaming") {
            self.snapshot.registration = reg.into();
            self.publish()?;
            return Ok(State::Connecting);
        }
        if reg != self.snapshot.registration {
            self.snapshot.registration = reg.into();
            self.publish()?;
        }
        Ok(self.idle())
    }
    fn connected(&mut self) -> Result<State, Error> {
        if self.session.has_exited()? {
            if self.sim_change || !self.config.at_port.exists() || !self.enabled()? {
                return Ok(State::Disconnecting);
            }
            self.session.fails = self.session.fails.saturating_add(1);
            if self.session.fails >= 3 {
                return Ok(State::Disconnecting);
            }
            at::reset_data_port(&self.config);
            if !self.config.at_port.exists() {
                return Ok(State::Disconnecting);
            }
            self.session.start(&self.config)?;
            return Ok(State::Connected);
        }
        if self.sim_change
            || !self.config.at_port.exists()
            || !self.enabled()?
            || self.config.param("GsmApn")? != self.apn
            || self.roaming()? != self.roaming_allowed
        {
            return Ok(State::Disconnecting);
        }
        if observe::poll(&self.config, &mut self.snapshot, &mut self.session) {
            self.publish()?;
        }
        Ok(State::Connected)
    }
    pub fn check_iccid(&mut self, state: State) {
        if matches!(state, State::Initializing | State::Disconnecting) {
            return;
        }
        let now = monotonic();
        if now - self.last_iccid_check < self.config.iccid_interval {
            return;
        }
        self.last_iccid_check = now;
        let iccid = at::value(&self.config, "AT+QCCID", "+QCCID:")
            .unwrap_or_default()
            .trim_end_matches('F')
            .to_owned();
        if !iccid.is_empty() && iccid != self.snapshot.iccid {
            self.sim_change = true;
        }
    }
    pub fn step(&mut self, state: State) -> Result<State, Error> {
        match state {
            State::Initializing => self.initializing(),
            State::Searching => self.searching(),
            State::Connecting => {
                if !self.enabled()? {
                    return Ok(State::Searching);
                }
                self.session.fails = 0;
                self.sim_change = false;
                self.session.start(&self.config)?;
                Ok(State::Connected)
            }
            State::Connected => self.connected(),
            State::Disconnecting => {
                self.snapshot = Snapshot::default();
                self.publish()?;
                self.session.kill(&self.config)?;
                ppp::cleanup(&self.config)?;
                at::reset_data_port(&self.config);
                self.sim_change = false;
                Ok(State::Initializing)
            }
        }
    }
    pub fn run(&mut self, stop: &AtomicBool) -> Result<(), Error> {
        if openpilot_runtime_core::uses_qmi_modem(&self.device_type) {
            eprintln!("modem: C3 uses ModemManager/QMI");
            return Ok(());
        }
        self.snapshot.state = State::Initializing;
        self.publish()?;
        if self.config.modem_manager.is_file() {
            ppp::run(
                &self.config,
                &["systemctl", "mask", "--runtime", "ModemManager"],
            )?;
            ppp::run(&self.config, &["systemctl", "stop", "ModemManager"])?;
        }
        self.session.kill(&self.config)?;
        let mut state = State::Initializing;
        while !stop.load(Ordering::Relaxed) {
            self.check_iccid(state);
            let result = self.step(state).and_then(|next| {
                if next != state {
                    self.snapshot.state = next;
                    self.publish()?;
                    eprintln!("modem: state transition: {state:?} -> {next:?}");
                }
                Ok(next)
            });
            state = match result {
                Ok(next) => next,
                Err(error) => {
                    eprintln!("modem: error in {state:?}: {error}");
                    State::Disconnecting
                }
            };
            std::thread::sleep(Duration::from_millis(self.config.state_wait_ms));
        }
        Ok(())
    }
    pub fn stop(&mut self) -> Result<(), Error> {
        if openpilot_runtime_core::uses_qmi_modem(&self.device_type) {
            return Ok(());
        }
        self.session.kill(&self.config)?;
        ppp::cleanup(&self.config)?;
        match fs::remove_file(&self.config.state) {
            Ok(()) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(error.into()),
        }
        if self.config.modem_manager.is_file() {
            ppp::run(
                &self.config,
                &["systemctl", "unmask", "--runtime", "ModemManager"],
            )?;
            ppp::run(&self.config, &["systemctl", "start", "ModemManager"])?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{configure_commands, Modem, CONFIGURE_COMMON, CONFIGURE_TIZI};
    use crate::{config::Config, state::State, Error};
    use std::{fs, sync::atomic::AtomicBool};

    #[test]
    fn sim_hot_swap_commands_are_tizi_only() {
        for device_type in ["tici", "tizi", "mici"] {
            for version in ["EC20-test", "EG25-test", "other-modem"] {
                let commands = configure_commands(device_type, version);
                if version == "other-modem" {
                    assert!(
                        commands.is_empty(),
                        "device={device_type} version={version}"
                    );
                } else if device_type == "tizi" {
                    assert_eq!(
                        commands, CONFIGURE_TIZI,
                        "device={device_type} version={version}"
                    );
                    assert!(commands.contains(&"AT+QSIMDET=1,0"));
                    assert!(commands.contains(&"AT+QSIMSTAT=1"));
                    assert_eq!(&commands[..4], CONFIGURE_COMMON);
                    assert_eq!(&commands[4..], &["AT+QSIMDET=1,0", "AT+QSIMSTAT=1"]);
                } else {
                    assert_eq!(
                        commands, CONFIGURE_COMMON,
                        "device={device_type} version={version}"
                    );
                    assert!(!commands.contains(&"AT+QSIMDET=1,0"));
                    assert!(!commands.contains(&"AT+QSIMSTAT=1"));
                }
            }
        }
    }

    #[test]
    fn turning_cellular_off_hangs_up_and_never_dials() {
        let dir = tempfile::tempdir().unwrap();
        let at_port = dir.path().join("at");
        fs::write(&at_port, b"").unwrap();
        let mut modem = Modem::new(Config {
            at_port,
            params: dir.path().into(),
            lock: dir.path().join("lock"),
            state: dir.path().join("state"),
            device_type: Some("mici".into()),
            ..Config::default()
        })
        .unwrap();
        modem.snapshot.sim_state = "READY".into();
        modem.roaming_allowed = false;
        assert!(modem.enabled().unwrap());
        fs::write(dir.path().join("GsmEnabled"), b"0").unwrap();
        assert_eq!(modem.step(State::Connected).unwrap(), State::Disconnecting);
        assert_eq!(modem.step(State::Searching).unwrap(), State::Searching);
        assert_eq!(modem.step(State::Connecting).unwrap(), State::Searching);
        fs::write(dir.path().join("GsmEnabled"), b"1").unwrap();
        assert!(modem.enabled().unwrap());
        fs::write(dir.path().join("GsmDataBlocked"), b"1").unwrap();
        assert!(!modem.enabled().unwrap(), "monthly limit reached");
    }

    #[test]
    fn direct_run_and_stop_do_not_take_c3_tici_modem() {
        let dir = tempfile::tempdir().unwrap();
        let model_path = dir.path().join("model");
        fs::write(&model_path, "comma tici\0").unwrap();
        let modem_manager = dir.path().join("ModemManager.service");
        fs::write(&modem_manager, b"").unwrap();
        let state_path = dir.path().join("modem-state");
        let missing_bin = dir.path().join("must-not-execute");

        let config = Config {
            state: state_path.clone(),
            modem_manager,
            sudo: missing_bin.clone(),
            ip: missing_bin.clone(),
            launcher: missing_bin,
            device_model: model_path,
            device_type: None,
            ..Config::default()
        };

        let stop = AtomicBool::new(false);
        for device_type in [None, Some("C3"), Some("comma c3"), Some("COMMA TICI")] {
            let mut modem = Modem::new(Config {
                device_type: device_type.map(str::to_owned),
                ..config.clone()
            })
            .unwrap();
            assert_eq!(modem.device_type(), device_type.unwrap_or("tici"));
            modem.run(&stop).unwrap();
            assert!(!state_path.exists());

            fs::write(&state_path, b"keep").unwrap();
            modem.stop().unwrap();
            assert_eq!(fs::read(&state_path).unwrap(), b"keep");
            fs::remove_file(&state_path).unwrap();
        }

        let missing_model = Config {
            device_model: dir.path().join("nonexistent-model"),
            device_type: None,
            ..Config::default()
        };
        assert!(matches!(Modem::new(missing_model), Err(Error::Io(_))));
    }
}
