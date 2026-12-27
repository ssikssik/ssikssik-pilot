use super::{run::run, Error, HelperConfig, Result};
use crate::{
    autorun,
    runtime_args::{Output, ParseError, RuntimeArgs},
    runtime_preferences::Reader,
};
use openpilot_managed_entry::StepError;
use std::{
    env,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
};

fn root_arguments() -> Result<(PathBuf, Vec<String>)> {
    let mut root = env::var_os("OPENPILOT_BASEDIR")
        .map_or_else(env::current_dir, |path| Ok(PathBuf::from(path)))?;
    let mut args = env::args().skip(1);
    let mut forwarded = Vec::new();
    while let Some(arg) = args.next() {
        if arg == "--root" {
            root = PathBuf::from(
                args.next()
                    .ok_or_else(|| Error::Invalid("--root requires a checkout path".into()))?,
            );
        } else if let Some(path) = arg.strip_prefix("--root=") {
            root = PathBuf::from(path);
        } else {
            forwarded.push(arg);
        }
    }
    Ok((root, forwarded))
}
fn helpers(root: &Path, autorun: bool) -> Result<HelperConfig> {
    let executable = env::current_exe()?;
    Ok(HelperConfig {
        program: if autorun {
            executable.with_file_name("openpilot-cluster")
        } else {
            executable.clone()
        },
        launcher: executable.with_file_name("openpilot-process-child"),
        cwd: root.to_owned(),
    })
}
fn dispatch_helper(args: &[String]) -> Result<bool> {
    if args
        .first()
        .is_some_and(|arg| arg == "--replay-tools-helper")
    {
        let [_, socket, config] = args else {
            return Err(Error::Invalid(
                "--replay-tools-helper requires socket and config".into(),
            ));
        };
        crate::replay_tools::run_helper(Path::new(socket), config)?;
        return Ok(true);
    }
    if args
        .first()
        .is_some_and(|arg| arg == "--route-preload-helper")
    {
        let [_, socket, corner] = args else {
            return Err(Error::Invalid(
                "--route-preload-helper requires socket and corner source".into(),
            ));
        };
        let source = match corner.as_str() {
            "live" => crate::runtime_args::CornerSource::Live,
            "raw" => crate::runtime_args::CornerSource::Raw,
            "stable" => crate::runtime_args::CornerSource::Stable,
            _ => return Err(Error::Invalid("invalid route helper corner source".into())),
        };
        crate::route_replay::preload::run_helper(Path::new(socket), source)?;
        return Ok(true);
    }
    Ok(false)
}
fn parsed(root: &Path, arguments: &[String]) -> Result<Option<RuntimeArgs>> {
    match RuntimeArgs::parse_from(&root.join("openpilot"), arguments) {
        Ok(args) => Ok(Some(args)),
        Err(ParseError::Help(help)) => {
            println!("{help}");
            Ok(None)
        }
        Err(error) => Err(Error::Invalid(error.to_string())),
    }
}
fn select_output_with(
    args: &mut RuntimeArgs,
    board: bool,
    mut find: impl FnMut(u16) -> Option<u16>,
) {
    if args.usb_output() && !board {
        let available = match args.cluster_hud_mode.and_then(autorun::product_id) {
            Some(product) => find(product).is_some(),
            None => find(0x0092).is_some() || find(0x0123).is_some(),
        };
        if !available {
            println!("TURZX USB cluster display not found on PC; rendering to window only.");
            args.output = Output::Window;
        }
    }
}
fn resolve_demo_args(
    root: &Path,
    arguments: &[String],
    reader: &Reader,
    board: bool,
    find: impl FnMut(u16) -> Option<u16>,
) -> Result<Option<(RuntimeArgs, &'static str)>> {
    let Some(mut args) = parsed(root, arguments)? else {
        return Ok(None);
    };
    select_output_with(&mut args, board, find);
    let encoder_source = reader.apply_encoder(&mut args);
    if args.transport.usb_async && args.usb_codec != crate::runtime_args::Codec::Jpeg {
        return Err(Error::Invalid(
            "--usb-async only supports --usb-codec jpeg".into(),
        ));
    }
    Ok(Some((args, encoder_source)))
}
fn demo(
    root: &Path,
    arguments: &[String],
    helpers: &HelperConfig,
    interrupt: Option<&AtomicBool>,
) -> Result<()> {
    let reader = Reader::for_runtime();
    let board = Path::new("/TICI").is_file();
    let mut scanner = autorun::usb::Usb::new(root, Path::new("/tmp/carrot_usbgpu_bus.lock"));
    let Some((args, encoder_source)) =
        resolve_demo_args(root, arguments, &reader, board, |product| {
            scanner.find(product)
        })?
    else {
        return Ok(());
    };
    println!(
        "Refreshing native raylib cluster UI input={} output={} usb_codec={} encoder_source={encoder_source}",
        format!("{:?}", args.input).to_ascii_lowercase(),
        format!("{:?}", args.output).to_ascii_lowercase(),
        format!("{:?}", args.usb_codec).to_ascii_lowercase()
    );
    if interrupt.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
        return Err(Error::Interrupted);
    }
    match run(root, &args, helpers) {
        Err(Error::Interrupted) => {
            if let Some(flag) = interrupt {
                flag.store(false, Ordering::Relaxed);
            }
            println!("\nStopped.");
        }
        result => {
            result?;
        }
    }
    Ok(())
}
struct Entrypoint {
    root: PathBuf,
    helpers: HelperConfig,
    interrupt: Option<Arc<AtomicBool>>,
}
impl autorun::entry::Entrypoint for Entrypoint {
    fn run(
        &mut self,
        request: autorun::RunRequest,
    ) -> std::result::Result<(), autorun::entry::Failure> {
        let result = demo(
            &self.root,
            &request.args(),
            &self.helpers,
            self.interrupt.as_deref(),
        );
        openpilot_startup_ui::graphics_cleanup::trim_unused_heap();
        match result {
            Ok(()) => Ok(()),
            Err(Error::H264Initialization(error)) => Err(
                autorun::entry::Failure::H264Initialization(crate::Error::Io(error)),
            ),
            Err(error) => Err(autorun::entry::Failure::Runtime(crate::Error::Io(
                std::io::Error::other(error),
            ))),
        }
    }
}
#[derive(Debug, thiserror::Error)]
pub enum CommandError {
    #[error(transparent)]
    Runtime(#[from] Error),
    #[error(transparent)]
    Managed(#[from] openpilot_managed_entry::RuntimeError),
    #[error(transparent)]
    Io(#[from] std::io::Error),
}
/// # Errors
/// Preserves helper, managed-entry, argument and full-runtime failures.
pub fn command_line(autorun_mode: bool) -> std::result::Result<(), CommandError> {
    crate::runtime_locale::configure()?;
    if Path::new("/TICI").is_file() {
        let lib = env::current_exe()?
            .parent()
            .ok_or_else(|| std::io::Error::other("HUD executable directory absent"))?
            .join("lib");
        let provider = env::var_os("STARTUP_UI_RAYLIB_LIBRARY")
            .map_or_else(|| lib.join("libopenpilot-raylib.so"), PathBuf::from);
        openpilot_startup_ui::graphics_cleanup::install(
            &provider,
            &lib.join("libopenpilot-hud-gbm.so"),
            env::var_os("DRM_FD").is_none(),
        )
        .map_err(std::io::Error::other)?;
    }
    let (root, args) = root_arguments()?;
    if dispatch_helper(&args)? {
        return Ok(());
    }
    let helpers = helpers(&root, autorun_mode)?;
    openpilot_managed_entry::runtime("ssikssik_cluster", "ssikssik_cluster", || {
        let result = if autorun_mode {
            if args.iter().any(|arg| arg == "--help" || arg == "-h") {
                println!("openpilot-cluster-autorun [--root CHECKOUT]");
                return Ok(());
            }
            if !args.is_empty() {
                return Err(StepError::raised(Error::Invalid(
                    "autorun accepts only --root".into(),
                )));
            }
            (|| -> Result<()> {
                let params = autorun::params::Reader::new(
                    openpilot_params::Params::for_runtime().map_err(crate::Error::from)?,
                );
                let mut platform =
                    autorun::native::Native::new(&root).map_err(std::io::Error::other)?;
                let interrupt = if env::var_os("MANAGER_DAEMON").is_some() {
                    Some(super::stop::ManagedInterrupt::install()?)
                } else {
                    None
                };
                if let Some(interrupt) = &interrupt {
                    platform.set_interrupt(interrupt.flag());
                }
                let mut entry = Entrypoint {
                    root: root.clone(),
                    helpers,
                    interrupt: interrupt.as_ref().map(super::stop::ManagedInterrupt::flag),
                };
                autorun::controller::run(&params, &mut platform, &mut entry).map_err(|error| {
                    match error {
                        autorun::controller::Error::Interrupted
                        | autorun::controller::Error::Gpu(autorun::gpu::Error::Interrupted) => {
                            Error::Interrupted
                        }
                        error => Error::Io(std::io::Error::other(error)),
                    }
                })?;
                Ok(())
            })()
        } else {
            demo(&root, &args, &helpers, None)
        };
        match result {
            Err(Error::Interrupted) => Err(StepError::Interrupted),
            result => result.map_err(StepError::raised),
        }
    })?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::resolve_demo_args;
    use crate::{
        autorun::s3_test_env::{self, CORRUPT_S3_CONFIG_JSON, VALID_S3_CONFIG_JSON},
        config::CLUSTER_ENCODER_PARAM,
        runtime_args::{Codec, H264Backend, Output},
        runtime_preferences::Reader,
    };
    use openpilot_params::Params;
    use std::path::Path;

    fn strings(values: &[&str]) -> Vec<String> {
        values.iter().map(|value| (*value).to_owned()).collect()
    }

    #[test]
    fn demo_args_ignore_legacy_and_corrupt_s3_config_on_board() {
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
                params.put(CLUSTER_ENCODER_PARAM, b"0").unwrap();
                let reader = Reader::new(Some(params));
                let cli = strings(&[
                    "--input",
                    "live",
                    "--output",
                    "usb",
                    "--cluster-hud-mode",
                    "1",
                    "--cluster-hud-encoder",
                    "0",
                ]);

                let (args, encoder_source) =
                    resolve_demo_args(Path::new("."), &cli, &reader, true, |_| {
                        panic!("board mode must not scan PC USB fallback")
                    })
                    .unwrap()
                    .unwrap();

                assert_eq!(args.output, Output::Usb);
                assert_eq!(args.usb_codec, Codec::H264);
                assert_eq!(args.usb_h264_backend, H264Backend::Native);
                assert_eq!(args.usb_jpeg_quality, 68);
                assert_eq!(args.usb_h264_bitrate, "auto");
                assert_eq!(args.usb_h264_gop, 1);
                assert!(!args.transport.usb_async);
                assert_eq!(encoder_source, CLUSTER_ENCODER_PARAM);

                let normal_rate = args.output_rate(true, 10.0).unwrap();
                assert_eq!(normal_rate.fps_source, "fixed USB policy");
                assert_eq!(normal_rate.target_fps.to_bits(), 10.0_f64.to_bits());
                assert_eq!(normal_rate.usb_display_fps, 10);

                let egpu_rate = args.output_rate(true, 5.0).unwrap();
                assert_eq!(egpu_rate.fps_source, "fixed USB policy");
                assert_eq!(egpu_rate.target_fps.to_bits(), 5.0_f64.to_bits());
                assert_eq!(egpu_rate.usb_display_fps, 5);
            });
        }
    }

    #[test]
    fn demo_args_preserve_pc_usb_scan_and_window_fallback_with_s3_config() {
        for contents in [VALID_S3_CONFIG_JSON, CORRUPT_S3_CONFIG_JSON] {
            s3_test_env::with_config_file(contents, || {
                let reader = Reader::new(None);
                let argv = strings(&[
                    "--input",
                    "live",
                    "--output",
                    "usb",
                    "--usb-codec",
                    "h264",
                    "--usb-h264-backend",
                    "ffmpeg",
                    "--usb-h264-ffmpeg-threads",
                    "1",
                    "--cluster-hud-mode",
                    "1",
                ]);

                let mut scanned_missing = Vec::new();
                let (window_args, window_source) =
                    resolve_demo_args(Path::new("."), &argv, &reader, false, |product| {
                        scanned_missing.push(product);
                        None
                    })
                    .unwrap()
                    .unwrap();
                assert_eq!(scanned_missing, vec![0x0092]);
                assert_eq!(window_args.output, Output::Window);
                assert_eq!(window_source, "disabled");

                let mut scanned_present = Vec::new();
                let (usb_args, usb_source) =
                    resolve_demo_args(Path::new("."), &argv, &reader, false, |product| {
                        scanned_present.push(product);
                        (product == 0x0092).then_some(product)
                    })
                    .unwrap()
                    .unwrap();
                assert_eq!(scanned_present, vec![0x0092]);
                assert_eq!(usb_args.output, Output::Usb);
                assert_eq!(usb_args.usb_codec, Codec::H264);
                assert_eq!(usb_args.usb_h264_backend, H264Backend::Ffmpeg);
                assert_eq!(usb_args.usb_h264_ffmpeg_threads, 1);
                assert_eq!(usb_source, "--usb-codec");
            });
        }
    }
}
