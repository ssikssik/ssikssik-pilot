use super::{entry, events::Events, gpu, params::Reader, product_id, Output};
use std::time::Duration;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("cluster autorun interrupted")]
    Interrupted,
    #[error(transparent)]
    Params(#[from] super::params::Error),
    #[error(transparent)]
    Gpu(#[from] gpu::Error),
    #[error(transparent)]
    Io(#[from] std::io::Error),
}

pub trait Platform {
    fn interrupted(&self) -> bool {
        false
    }
    /// # Errors
    /// Returns an outer managed interrupt while preserving the source retry interval.
    fn sleep(&self, duration: Duration) -> Result<(), Error> {
        std::thread::sleep(duration);
        Ok(())
    }
    fn board(&self) -> bool;
    /// # Errors
    /// Returns failure to restore the source offroad scheduling policy.
    fn offroad(&mut self) -> Result<(), Error>;
    /// # Errors
    /// Returns an unrecovered source startup-wait failure.
    fn startup(&mut self, params: &Reader) -> Result<(), Error>;
    fn find(&mut self, product: u16) -> Option<u16>;
    fn dim(&mut self, product: u16, reason: &str) -> bool;
    fn events(&mut self) -> Events;
}

/// # Errors
/// Startup, Params initialization and scheduling failures retain the source outer fatal boundary.
pub fn run(
    params: &Reader,
    platform: &mut impl Platform,
    entrypoint: &mut impl entry::Entrypoint,
) -> Result<(), Error> {
    params.initialize()?;
    loop {
        if platform.interrupted() {
            return Err(Error::Interrupted);
        }
        platform.offroad()?;
        let settings = params.settings();
        let Some(mut expected) = product_id(settings.hud_mode) else {
            println!(
                "[cluster_autorun] ClusterHud={}; stopping cluster HUD",
                settings.hud_mode
            );
            return Ok(());
        };
        if !params.output_allowed() {
            if super::wait::output_allowed(params, platform, expected).is_none() {
                return if platform.interrupted() {
                    Err(Error::Interrupted)
                } else {
                    Ok(())
                };
            }
            continue;
        }
        if params.jetson() {
            super::jetson::serve(params, platform)?;
            continue;
        }
        platform.startup(params)?;
        if params.jetson() {
            continue;
        }
        if platform.find(expected).is_none() {
            if !platform.board() {
                println!(
                    "[cluster_autorun] {} not found on PC; starting window-only HUD",
                    super::usb::label(expected)
                );
                if let Err(error) = entry::run_once(
                    entrypoint,
                    settings.hud_mode,
                    settings.encoder,
                    Output::Window,
                    false,
                    platform.board(),
                ) {
                    eprintln!(
                        "[cluster_autorun] cluster HUD window failed: {error}; retrying in 5s"
                    );
                    eprintln!("{error}");
                    platform.sleep(Duration::from_secs(5))?;
                }
                continue;
            }
            let Some(found) = super::wait::supported_device(params, platform, expected) else {
                continue;
            };
            expected = found;
        }
        println!(
            "[cluster_autorun] found {}; starting cluster HUD",
            super::usb::label(expected)
        );
        let active = params.boolean("UsbGpuActive")?;
        match entry::run_once(
            entrypoint,
            settings.hud_mode,
            settings.encoder,
            Output::Usb,
            active,
            platform.board(),
        ) {
            Ok(()) => {
                let next = params.settings();
                if params.jetson()
                    || next.hud_mode != settings.hud_mode
                    || next.encoder.setting() != settings.encoder.setting()
                    || (next.orientation.is_some() && next.orientation != settings.orientation)
                {
                    println!(
                        "[cluster_autorun] HUD setting changed mode {}->{}, encoder {}->{}, orientation {}->{}; rechecking",
                        settings.hud_mode,
                        next.hud_mode,
                        settings.encoder.setting(),
                        next.encoder.setting(),
                        orientation_name(settings.orientation),
                        orientation_name(next.orientation)
                    );
                    continue;
                }
                println!("[cluster_autorun] cluster HUD exited; retrying in 5s");
            }
            Err(error) => {
                log_retry_failure(&error);
            }
        }
        platform.sleep(Duration::from_secs(5))?;
    }
}

fn orientation_name(value: Option<u8>) -> String {
    value.map_or_else(|| "None".into(), |value| value.to_string())
}

fn log_retry_failure(error: &entry::Failure) {
    if entry::disconnected(error) {
        println!("[cluster_autorun] USB display disconnected; retrying in 5s");
    } else {
        eprintln!("[cluster_autorun] cluster HUD failed: {error}; retrying in 5s");
        eprintln!("{error}");
    }
}

#[cfg(test)]
mod tests {
    use super::{run, Error, Platform};
    use crate::autorun::{
        entry::{self, Entrypoint},
        events::Events,
        params::Reader,
        s3_test_env::{self, CORRUPT_S3_CONFIG_JSON, VALID_S3_CONFIG_JSON},
        Encoder, Output, RunRequest,
    };
    use openpilot_params::Params;
    use std::{collections::VecDeque, os::unix::net::UnixDatagram};

    struct FakePlatform {
        board: bool,
        startup_calls: usize,
        find_results: VecDeque<Option<u16>>,
        find_calls: Vec<u16>,
        event_rx: Option<UnixDatagram>,
    }

    impl Platform for FakePlatform {
        fn board(&self) -> bool {
            self.board
        }

        fn offroad(&mut self) -> Result<(), Error> {
            Ok(())
        }

        fn startup(&mut self, _params: &Reader) -> Result<(), Error> {
            self.startup_calls += 1;
            Ok(())
        }

        fn find(&mut self, product: u16) -> Option<u16> {
            self.find_calls.push(product);
            self.find_results.pop_front().flatten()
        }

        fn dim(&mut self, _product: u16, _reason: &str) -> bool {
            false
        }

        fn events(&mut self) -> Events {
            self.event_rx
                .take()
                .map_or_else(Events::default, |socket| Events::from_socket(socket.into()))
        }
    }

    struct RecordingEntrypoint {
        params: Params,
        requests: Vec<RunRequest>,
    }

    impl Entrypoint for RecordingEntrypoint {
        fn run(&mut self, request: RunRequest) -> Result<(), entry::Failure> {
            self.requests.push(request);
            self.params.put("ClusterHud", b"0").unwrap();
            Ok(())
        }
    }

    #[test]
    fn autorun_drives_usb_panel_directly_when_legacy_or_corrupt_s3_config_exists() {
        for (contents, expect_legacy_valid) in [
            (VALID_S3_CONFIG_JSON, true),
            (CORRUPT_S3_CONFIG_JSON, false),
        ] {
            s3_test_env::with_config_file(contents, || {
                let legacy = openpilot_cluster_wifi::Registration::load(
                    &openpilot_cluster_wifi::config_path(),
                );
                if expect_legacy_valid {
                    assert!(legacy.unwrap().is_some());
                } else {
                    assert!(legacy.is_err());
                }

                let dir = tempfile::tempdir().unwrap();
                let params = Params::open(dir.path(), "d").unwrap();
                params.put("ClusterHud", b"1").unwrap();
                params.put("ClusterHudDebug", b"1").unwrap();
                params.put("ClusterHudEncoder", b"0").unwrap();
                let reader = Reader::new(params.clone());
                let mut platform = FakePlatform {
                    board: true,
                    startup_calls: 0,
                    find_results: VecDeque::from([Some(0x0092)]),
                    find_calls: Vec::new(),
                    event_rx: None,
                };
                let mut entrypoint = RecordingEntrypoint {
                    params,
                    requests: Vec::new(),
                };

                run(&reader, &mut platform, &mut entrypoint).unwrap();

                assert_eq!(platform.startup_calls, 1);
                assert_eq!(platform.find_calls, vec![0x0092]);
                assert_eq!(entrypoint.requests.len(), 1);
                let request = entrypoint.requests[0];
                assert_eq!(request.hud_mode, 1);
                assert!(matches!(request.output, Output::Usb));
                assert!(matches!(request.configured_encoder, Encoder::Auto));
                assert!(matches!(request.active_encoder, Encoder::Hardware));
                assert!(!request.usbgpu_active);
            });
        }
    }

    #[test]
    fn jetson_is_opt_in_and_does_not_change_the_panel_or_screen() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put("ClusterHud", b"1").unwrap();
        params.put("ClusterHudScreenMode", b"9").unwrap();
        let reader = Reader::new(params.clone());
        let local = crate::runtime_preferences::Reader::new(Some(params.clone()));
        assert!(!reader.jetson());
        for (value, jetson) in [("1", true), ("0", false), ("9", false), ("invalid", false)] {
            params.put("ClusterHudOutput", value.as_bytes()).unwrap();
            assert_eq!(reader.jetson(), jetson);
            assert_eq!(reader.hud_mode(), 1);
            let selected = local.snapshot();
            assert_eq!(selected.hud_mode, Some(i64::from(!jetson)));
            assert_eq!(selected.screen_mode, 9);
        }
        params.put("ExternalHudEnabled", b"0").unwrap();
        assert_eq!(reader.hud_mode(), 0);
    }

    #[test]
    fn external_hud_switch_overrides_the_saved_hud_mode() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put("ClusterHud", b"1").unwrap();
        let reader = Reader::new(params.clone());
        assert_eq!(reader.hud_mode(), 1);
        params.put("ExternalHudEnabled", b"0").unwrap();
        assert_eq!(reader.hud_mode(), 0);
        params.put("ExternalHudEnabled", b"1").unwrap();
        assert_eq!(reader.hud_mode(), 1);
    }

    #[test]
    fn autorun_wait_loop_recovers_usb_panel_without_s3_diversion() {
        for contents in [VALID_S3_CONFIG_JSON, CORRUPT_S3_CONFIG_JSON] {
            s3_test_env::with_config_file(contents, || {
                let dir = tempfile::tempdir().unwrap();
                let params = Params::open(dir.path(), "d").unwrap();
                params.put("ClusterHud", b"1").unwrap();
                params.put("ClusterHudDebug", b"1").unwrap();
                params.put("ClusterHudEncoder", b"0").unwrap();
                let reader = Reader::new(params.clone());
                let (tx, rx) = UnixDatagram::pair().unwrap();
                rx.set_nonblocking(true).unwrap();
                tx.send(b"add@/devices/usb\0SUBSYSTEM=usb\0ACTION=add\0PRODUCT=1cbe/92/100\0")
                    .unwrap();
                let mut platform = FakePlatform {
                    board: true,
                    startup_calls: 0,
                    find_results: VecDeque::from([None, Some(0x0092)]),
                    find_calls: Vec::new(),
                    event_rx: Some(rx),
                };
                let mut entrypoint = RecordingEntrypoint {
                    params,
                    requests: Vec::new(),
                };

                run(&reader, &mut platform, &mut entrypoint).unwrap();
                drop(tx);

                assert_eq!(platform.startup_calls, 1);
                assert_eq!(platform.find_calls, vec![0x0092, 0x0092]);
                assert_eq!(entrypoint.requests.len(), 1);
                assert!(matches!(entrypoint.requests[0].output, Output::Usb));
            });
        }
    }
}
