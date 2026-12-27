//! Turn cellular data off for the modem daemon AGNOS runs as a system service.
//!
//! That daemon has no switch and lives on the read-only system partition. A
//! runtime drop-in runs the same daemon without dialing, so SIM information
//! and the modem ports stay available. `/run` is cleared on boot, so this is
//! applied again after each start while `GsmEnabled` is off or the monthly data
//! limit (`GsmDataBlocked`) is reached.
use crate::Error;
use std::{
    io::ErrorKind,
    path::{Path, PathBuf},
    time::Duration,
};

const HOLD: &str = concat!(
    "[Service]\nExecStart=\nExecStart=/usr/bin/python3 -u -c \"",
    "import sys; sys.path.insert(0, '/usr/comma'); import modem as m; ",
    "m.Modem._do_searching = m.Modem._searching_idle; m.main()\"\n",
);
const HOLD_SCRIPT: &str = "mkdir -p \"${1%/*}\" && printf %s \"$2\" > \"$1\" && \
    systemctl daemon-reload && systemctl restart --no-block modem";
const RELEASE_SCRIPT: &str = "rm -f \"$1\" && \
    systemctl daemon-reload && systemctl restart --no-block modem";

pub(crate) struct ModemService {
    service: PathBuf,
    drop_in: PathBuf,
    params: PathBuf,
    /// `None`: unknown, so the switch is applied again. A leftover drop-in does
    /// not prove that the running daemon was restarted with it.
    held: Option<bool>,
}

impl ModemService {
    pub(crate) fn new() -> Self {
        Self::at(
            "/usr/lib/systemd/system/modem.service".into(),
            "/run/systemd/system/modem.service.d/ssikssik-cellular-off.conf".into(),
            "/data/params/d".into(),
        )
    }

    fn at(service: PathBuf, drop_in: PathBuf, params: PathBuf) -> Self {
        Self {
            held: (!drop_in.is_file()).then_some(false),
            service,
            drop_in,
            params,
        }
    }

    /// Match the service to the settings. Returns `true` when it was changed.
    pub(crate) fn update(&mut self) -> Result<bool, Error> {
        self.update_with(|script, drop_in| {
            crate::workers::run_with_timeout(
                "sudo",
                &[
                    "-n",
                    "sh",
                    "-c",
                    script,
                    "sh",
                    &drop_in.to_string_lossy(),
                    HOLD,
                ],
                Duration::from_secs(20),
            )
        })
    }

    fn param_is(&self, key: &str, value: &[u8]) -> Result<bool, Error> {
        match std::fs::read(self.params.join(key)) {
            Ok(raw) => Ok(raw.trim_ascii() == value),
            Err(error) if error.kind() == ErrorKind::NotFound => Ok(false),
            Err(error) => Err(error.into()),
        }
    }

    fn update_with(
        &mut self,
        run: impl FnOnce(&str, &Path) -> Result<(), Error>,
    ) -> Result<bool, Error> {
        if !self.service.is_file() {
            return Ok(false);
        }
        let hold = self.param_is("GsmEnabled", b"0")? || self.param_is("GsmDataBlocked", b"1")?;
        if self.held == Some(hold) {
            return Ok(false);
        }
        self.held = None;
        run(
            if hold { HOLD_SCRIPT } else { RELEASE_SCRIPT },
            &self.drop_in,
        )?;
        self.held = Some(hold);
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn the_service_follows_the_switch_and_a_failed_change_is_retried() {
        let dir = tempfile::tempdir().unwrap();
        let [service, drop_in, param] =
            ["service", "drop-in", "GsmEnabled"].map(|n| dir.path().join(n));
        let unchanged = |_: &str, _: &Path| -> Result<(), Error> { panic!("must not run") };
        let mut modem = ModemService::at(service.clone(), drop_in.clone(), dir.path().into());
        fs::write(&param, b"0").unwrap();
        assert!(
            !modem.update_with(unchanged).unwrap(),
            "no OS modem service"
        );

        fs::write(&service, b"").unwrap();
        fs::remove_file(&param).unwrap();
        assert!(!modem.update_with(unchanged).unwrap(), "on by default");

        fs::write(&param, b"0").unwrap();
        let fail = |_: &str, _: &Path| Err(std::io::Error::other("sudo").into());
        assert!(modem.update_with(fail).is_err());
        assert!(modem
            .update_with(|script, path| {
                assert_eq!((script, path), (HOLD_SCRIPT, drop_in.as_path()));
                Ok(())
            })
            .unwrap());
        assert!(!modem.update_with(unchanged).unwrap());

        // A restarted hardwared applies a leftover drop-in once more.
        fs::write(&drop_in, b"").unwrap();
        let mut modem = ModemService::at(service, drop_in, dir.path().into());
        assert!(modem.update_with(|_, _| Ok(())).unwrap());
        assert!(!modem.update_with(unchanged).unwrap());
        fs::write(&param, b"1").unwrap();
        // The monthly limit holds the modem as well.
        let blocked = dir.path().join("GsmDataBlocked");
        fs::write(&blocked, b"1").unwrap();
        assert!(!modem.update_with(unchanged).unwrap());
        fs::write(&blocked, b"0").unwrap();
        assert!(modem
            .update_with(|script, _| {
                assert_eq!(script, RELEASE_SCRIPT);
                Ok(())
            })
            .unwrap());
    }
}
