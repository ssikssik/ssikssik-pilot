use crate::{process, Options};
use openpilot_cereal::{car_capnp::car_params, custom_capnp::carrot_man, log_capnp::event};
use openpilot_desire::{command::CommandReader, helper::DesireHelper};
use openpilot_driving_modeld::{
    bus::{self, Inputs},
    diagnostics::{thread_cpu, FrameTiming},
    indicator, internal_model, jetlink, noo, noo_aux, parallax, parameters,
    publication::{Output, Publication, Sources},
    ssikssik,
    state::State,
    usb_selection, Error,
};
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
    runtime::RuntimeDiagnostics,
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::Options as SubscriberOptions,
};
use openpilot_model_runtime::catalog::Catalog;
use openpilot_modeld::{
    calibration::DrivingCalibration,
    camera::{receive_pair_traced, CameraSource},
    inputs::DropTracker,
    model_wire::ModelTiming,
    turn_guide::{hipass::HiPassGuide, TurnGuide},
};
use std::{
    env,
    io::Cursor,
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

pub struct Configuration {
    pub options: Options,
    pub usb: usb_selection::Configuration,
}

pub fn run(
    config: Configuration,
    logger: &mut Logger,
    stop: &Arc<AtomicBool>,
) -> Result<(), Error> {
    let Configuration {
        options,
        usb: usb_config,
    } = config;
    let params = parameters::open()?;
    let Some((mut main, mut extra, main_wide)) =
        process::cameras(stop, parameters::use_wide(&params)?, logger)?
    else {
        return Ok(());
    };
    let layout = main
        .client
        .layout()
        .ok_or(Error::Contract("connected camera has no layout"))?;
    let camera = [
        u32::try_from(layout.width).map_err(|_| Error::Contract("camera width"))?,
        u32::try_from(layout.height).map_err(|_| Error::Contract("camera height"))?,
    ];
    let mut load_error = None;
    let (wanted, standby, catalog, mut selection_error) = if options.ssikssik {
        let selected = ssikssik::selected()?;
        let standby = ssikssik::standby(selected, camera);
        let reason =
            (standby.id != selected.id).then(|| format!("no {}x{} graph", camera[0], camera[1]));
        let catalog = if standby.id == "scarab" {
            None
        } else {
            ssikssik::load(&options.catalog, standby)
                .map_err(|error| load_error = Some(error))
                .ok()
        };
        (selected, standby, catalog, reason)
    } else {
        let selected = internal_model::selected(
            parameters::integer(&params, "InternalDrivingModel").unwrap_or(0),
        );
        let catalog = Some(Catalog::load(&options.catalog)?);
        (selected, &internal_model::CD210, catalog, None)
    };
    let usb_selection::Initial {
        model,
        mut recovery,
    } = usb_selection::initial(&usb_config, &params, camera)?;
    if stop.load(Ordering::Acquire) {
        return Ok(());
    }
    let alternative = if options.ssikssik || wanted.directory == internal_model::CD210.directory {
        None
    } else {
        let path = options.catalog.with_file_name(wanted.directory);
        Catalog::load(&path)
            .map_err(|error| selection_error = Some(format!("model files: {error}")))
            .ok()
    };
    let loaded = if let Some(error) = load_error {
        Err(error)
    } else if let Some(catalog) = &catalog {
        match alternative
            .as_ref()
            .map(|alternative| process::model(alternative, &layout, logger))
        {
            Some(Ok(runtime)) => Ok(runtime),
            Some(Err(error)) => {
                selection_error = Some(format!("load: {error}"));
                process::model(catalog, &layout, logger)
            }
            None => process::model(catalog, &layout, logger),
        }
    } else if (layout.width, layout.height) != (1344, 760) {
        Err(Error::Contract("Scarab requires comma 4"))
    } else {
        openpilot_driving_modeld::runtime::DrivingRuntime::scarab(&options.catalog)
    };
    let spare;
    let mut runtime = match loaded {
        Ok(runtime) => runtime,
        // Same rule as the Python modeld: a model that cannot load gives way
        // to CD210 for the rest of the boot. The saved choice is kept.
        Err(error) if options.ssikssik && standby.id != internal_model::CD210.id => {
            eprintln!("internal model {} cannot load: {error}", standby.id);
            spare = ssikssik::load(&options.catalog, &internal_model::CD210)?;
            let runtime = process::model(&spare, &layout, logger)?;
            selection_error = Some(format!("load: {error}"));
            if let Err(error) = ssikssik::mark_failed(wanted) {
                eprintln!("cannot record the internal model failure: {error}");
            }
            runtime
        }
        Err(error) => return Err(error),
    };
    if let Some(error) = &selection_error {
        logger.emit(
            log_site!(),
            Record::text(
                Level::Error,
                format!("{} unavailable, using CD210: {error}", wanted.name),
            ),
        )?;
    }
    params.put(
        "InternalDrivingModelStatus",
        serde_json::json!({
            "selected": wanted.id,
            "running": runtime.model_id(),
            "error": selection_error,
        })
        .to_string()
        .as_bytes(),
    )?;
    let usb_discovery =
        usb_selection::monitor(usb_config, params.clone(), camera, recovery.is_some())
            .map_err(|error| eprintln!("eGPU discovery unavailable: {error}"))
            .ok();
    if let Some(model) = model {
        // Warm the fallback on one main-camera buffer, without publishing
        // synthetic history or waiting for the wide stream to catch up.
        // Scarab already runs three passes when its graph is loaded.
        let mut ready = runtime.model_id() == "scarab";
        if !ready {
            let deadline = Instant::now() + Duration::from_secs(2);
            loop {
                if stop.load(Ordering::Acquire) {
                    usb_selection::clear_activity(&params)?;
                    return Ok(());
                }
                if let Some(frame) = main.receive()? {
                    runtime.validate_frame(&frame.buffer.layout)?;
                    runtime.warm_internal(&frame.buffer)?;
                    ready = true;
                    break;
                }
                if Instant::now() >= deadline {
                    usb_selection::clear_activity(&params)?;
                    eprintln!("eGPU startup: no standby camera frame, deferring to recovery");
                    if let Some(candidate) = &mut recovery {
                        candidate.policy.startup();
                    }
                    break;
                }
            }
        }
        if ready {
            runtime.enable_usb(model);
            eprintln!("eGPU startup: selected for first live frame, internal model on standby");
        }
    }
    let mut usb_first_publication = runtime.uses_usb();
    let mut cold_usb_frame = runtime.uses_usb();
    let mut subscribers = SubMaster::for_runtime(bus::TOPICS, SubscriberOptions::default())?;
    let mut publishers = PubMaster::for_runtime(bus::OUTPUTS)?;
    let Some(car_params) = process::car_params(&params, stop)? else {
        return Ok(());
    };
    let car_params = capnp::serialize::read_message(
        Cursor::new(car_params),
        capnp::message::ReaderOptions::new(),
    )?;
    let longitudinal_delay = f64::from(
        car_params
            .get_root::<car_params::Reader>()?
            .get_longitudinal_actuator_delay(),
    );
    logger.emit(
        log_site!(),
        Record::text(
            Level::Info,
            format!(
                "modeld got CarParams: {}",
                car_params
                    .get_root::<car_params::Reader>()?
                    .get_brand()?
                    .to_str()?
            ),
        ),
    )?;
    let mut state = State::new(
        longitudinal_delay,
        parameters::stopping_speed(&params)?,
        parameters::float(&params, "CameraYawTrimDeg")? * 0.01,
    );
    state.settings.jetlink_join_driving = parameters::jetlink_join_driving(&params)?;
    let mut calibration = DrivingCalibration::default();
    let mut px_mic = MicSlot::default();
    let mut px_strips = openpilot_driving_modeld::parallax_sensors::SideStrips::default();
    let mut next_wide_fov_poll = 0.0_f64;
    let mut drops = DropTracker::default();
    let mut first_camera_frame = true;
    let fingerprint = car_params
        .get_root::<car_params::Reader>()?
        .get_car_fingerprint()?
        .to_str()?
        .to_owned();
    let profile = openpilot_drive_profiles::drive_profile(&fingerprint);
    let support = indicator::Support::read(car_params.get_root::<car_params::Reader>()?)?;
    let supported = support.any();
    let (tesla_signals, native_voice) = {
        let cp = car_params.get_root::<car_params::Reader>()?;
        let brand = cp.get_brand()?.to_str()?;
        let flags = cp.get_flags();
        // carrot voice_indicator.native_indicator: EA_02 or Hyundai SPAS2.
        const HYUNDAI_NATIVE: u32 = (1 << 13) | 1 | (1 << 5); // CANFD | CANFD_HDA2 | ENABLE_BLINKERS
                                                              // carrot 2accb1fa3: a Kick car has no native voice route.
        let native = !cp.get_passive()
            && !support.kick
            && !support.kick_no_lever
            && ((brand == "volkswagen" && flags & 16384 != 0)
                || (brand == "hyundai" && flags & HYUNDAI_NATIVE == HYUNDAI_NATIVE));
        (brand == "tesla" && flags & 32 != 0, native) // TeslaFlags.AUTO_TURN_SIGNALS
    };
    let cp = car_params.get_root::<car_params::Reader>()?;
    let mut hipass = extra
        .as_ref()
        .map(|_| HiPassGuide::new(f64::from(cp.get_min_steer_speed())));
    let mut turn_guide = extra
        .as_ref()
        .map(|_| TurnGuide::new(f64::from(cp.get_min_steer_speed())));
    let hda1 =
        openpilot_ssikssik::peripherals::hda1_ccnc(cp.get_brand()?.to_str()?, cp.get_flags());
    let mut lane_reader = openpilot_ssikssik::lane_input::LaneReader::default();
    let mut lane_enabled = false;
    let mut publication = Publication::new(
        DesireHelper::new(
            supported,
            if supported {
                indicator::startup_journal()
            } else {
                None
            },
        )
        .with_oem_bsm(
            openpilot_ssikssik::peripherals::has_oem_rear_bsm(
                cp.get_brand()?.to_str()?,
                cp.get_flags(),
                cp.get_ext_flags(),
                cp.get_enable_bsm(),
            ),
            openpilot_ssikssik::peripherals::requires_live_rear_bsm(
                cp.get_brand()?.to_str()?,
                cp.get_flags(),
            ),
        )
        .with_lane_support(profile.lane_clear_s > 0., profile.hyundai_city_signal)
        .with_kick(support.kick)
        .with_tesla(tesla_signals, (process::monotonic() * 1e9) as u64)
        .with_assistant(&fingerprint, native_voice),
    );
    let mut commands = CommandReader::new(
        Path::new("/dev/shm/carrot-bluetooth"),
        "lane",
        process::monotonic(),
    );
    let raw = env::var_os("SEND_RAW_PRED").is_some_and(|value| !value.is_empty());
    let simulation = env::var("SIMULATION")
        .unwrap_or_else(|_| "0".to_owned())
        .trim()
        .parse::<i64>()
        .map_err(|_| Error::Contract("invalid SIMULATION"))?
        != 0;
    let mut navigation_input =
        openpilot_driving_modeld::navigation::NavigationInput::new(runtime.model_id() == "k-model");
    let socket = Path::new("/dev/shm/carrot-jetlink.sock");
    let mut external = if options.ssikssik {
        openpilot_jetlink::runtime::Runtime::for_ssikssik(socket, &params)?
    } else {
        openpilot_jetlink::runtime::Runtime::new(socket)?
    };
    let mut external_stored = None;
    let mut external_display = jetlink::ModelStatusWriter::new(std::path::Path::new(
        openpilot_jetlink::status::MODEL_STATUS,
    ));
    let mut frame_count = 0u64;
    let mut noo_aux_filter = noo_aux::Filter::default();
    // Set while frames are answered by the peer model only.
    let mut internal_stale = false;
    let mut camera_gap = openpilot_driving_modeld::camera_gap::CameraGapTrace::default();
    let mut diagnostics = RuntimeDiagnostics::new(
        "modeld",
        openpilot_logging::runtime::DEFAULT_DAEMON_INTERVAL_S,
    );
    // Reuse an empty instruction after carrotMan stops publishing.
    let mut empty = capnp::message::Builder::new_default();
    empty.init_root::<carrot_man::Builder>();
    let idle_navigation = empty.get_root_as_reader::<carrot_man::Reader>()?;
    while !stop.load(Ordering::Relaxed) {
        if let Some(candidate) = usb_discovery.as_ref().and_then(|rx| rx.try_recv().ok()) {
            recovery = Some(candidate);
        }
        let loop_start = process::monotonic();
        let cpu_start = thread_cpu();
        if state.begin_iteration() {
            state.refresh(parameters::settings(&params)?);
        }
        camera_gap.received.clear();
        let Some(pair) =
            receive_pair_traced(&mut main, extra.as_mut(), Some(&mut camera_gap.received))?
        else {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Debug,
                    "camera pair unavailable or out of sync".into(),
                ),
            )?;
            continue;
        };
        let camera_ready = process::monotonic();
        let frame = pair.main();
        let extra_frame = pair.extra();
        runtime.validate_frame(&frame.buffer.layout)?;
        runtime.validate_frame(&extra_frame.buffer.layout)?;
        subscribers.update(Duration::ZERO)?;
        let sources = Inputs::read(&subscribers.state)?;
        if loop_start >= next_wide_fov_poll {
            next_wide_fov_poll = loop_start + 0.25;
            calibration
                .set_wide_fov_selection(parameters::integer(&params, "ModelWideFov").unwrap_or(0));
            if let Some(guide) = turn_guide.as_mut() {
                guide.select(parameters::integer(&params, "WideTurnGuide").unwrap_or(0));
            }
            if let Some(guide) = hipass.as_mut() {
                guide.select(parameters::integer(&params, "HiPassGuide").unwrap_or(0));
            }
        }
        sources.update_calibration(
            &subscribers.state,
            &mut calibration,
            state.settings.camera_yaw_trim,
            main_wide,
            extra.is_some(),
        )?;
        let dropped = drops.observe(frame.metadata.frame_id);
        // Preserve history/pose validity on startup. Only gaps between two
        // observed frames belong in diagnostics, even across a model switch.
        let observed_gap = if std::mem::take(&mut first_camera_frame) {
            eprintln!("first model camera frame={}", frame.metadata.frame_id);
            0
        } else {
            dropped.dropped
        };
        if observed_gap > 0 {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Error,
                    format!("camera dropped {observed_gap} frames; advancing model history"),
                ),
            )?;
        }
        let (lateral, longitudinal) = state.action_times();
        let model_controls = openpilot_driving_modeld::usb_model::Controls {
            desire: i32::from(publication.desire.model_desire()),
            is_rhd: sources.monitoring.get_is_r_h_d(),
            lateral_time: lateral,
            longitudinal_time: longitudinal,
            speed: f64::from(sources.car.get_v_ego()),
        };
        let live_delay = f64::from(sources.delay.get_lateral_delay());
        let start = Instant::now();
        let inference_started = process::monotonic();
        let camera_age_at_run_ms =
            (process::monotonic() - frame.metadata.timestamp_eof as f64 * 1e-9) * 1000.0;
        let inference_cpu_start = thread_cpu();
        let join_now = process::monotonic();
        let mut join_valid = [false; 3];
        let mut join_received = [0.; 3];
        for (index, name) in ["carState", "selfdriveState", "carControl"]
            .into_iter()
            .enumerate()
        {
            let topic = subscribers.state.topic(name)?;
            join_valid[index] = topic.valid && topic.alive;
            join_received[index] = topic.receive_time;
        }
        let controls = openpilot_jetlink::transition::ControlState {
            join_allowed: openpilot_driving_modeld::recovery::may_join(
                join_now,
                join_valid,
                join_received,
                sources.car.get_standstill(),
                f64::from(sources.car.get_v_ego()),
                sources.car.get_steering_pressed(),
            ),
            warm_join: openpilot_driving_modeld::recovery::may_join_warm(
                state.settings.jetlink_join_driving,
                join_now,
                join_valid,
                join_received,
                f64::from(sources.car.get_v_ego()),
                f64::from(sources.car.get_steering_angle_deg()),
                sources.car.get_left_blinker() || sources.car.get_right_blinker(),
                publication.desire.desire,
            ),
        };
        let mut desire = [0.0; 8];
        let desire_index = usize::from(u16::from(publication.desire.model_desire()));
        if let Some(value) = desire.get_mut(desire_index) {
            *value = 1.0;
        }
        let traffic = if sources.monitoring.get_is_r_h_d() {
            [0.0, 1.0]
        } else {
            [1.0, 0.0]
        };
        let usb_navigation = runtime.usb_navigation_model();
        // NOO input v0: built at 5 Hz for the log, every frame for NavModelCommand 3.
        let v_ego = f64::from(sources.car.get_v_ego());
        let noo_now = process::monotonic();
        let rpy = sources
            .calibration
            .get_rpy_calib()
            .ok()
            .filter(|rpy| rpy.len() == 3)
            .map(|rpy| [rpy.get(0), rpy.get(1), rpy.get(2)].map(f64::from));
        let noo_log = frame_count.is_multiple_of(4);
        let navi_only = || noo::Inputs {
            navi: noo::read_navi(&subscribers.state, noo_now).unwrap_or(None),
            recog: None,
        };
        let noo_inputs = if noo_log {
            Some(noo::read(&subscribers.state, rpy, v_ego, noo_now))
        } else {
            (navigation_input.mode() == 3).then(navi_only)
        };
        let noo_vector = noo_inputs.as_ref().map(noo::vector);
        if let Some(inputs) = noo_inputs.as_ref() {
            noo_aux_filter.set_turn(noo_aux::turn(inputs), noo_now);
            let lanes = inputs.navi.as_ref().and_then(|n| n.lanes.as_ref());
            noo_aux_filter
                .set_map_lanes(lanes.map_or(0, |l| l.count), lanes.map_or(0, |l| l.current));
        }
        let noo_v8 = external.navigation_model() && external.parallax_selected();
        let navigation = navigation_input.update(
            usb_navigation.is_some() || external.navigation_model(),
            noo_v8,
            v_ego,
            Some(&subscribers.state),
            || match noo_vector {
                Some(vector) => noo::without_recognizer(vector),
                // The mode can change in update() on the same frame.
                None => noo::model_vector(&navi_only()),
            },
        );
        let nav_source = navigation.is_ok().then_some(&navigation_input);
        let navigation = navigation.unwrap_or([0.; openpilot_modeld::navigation::NAVIGATION_LEN]);
        if let (true, Some(inputs), Some(vector)) =
            (noo_log, noo_inputs.as_ref(), noo_vector.as_ref())
        {
            if inputs.navi.is_some() || inputs.recog.is_some() {
                publishers.send(
                    "nooInput",
                    &noo::message(
                        vector,
                        inputs,
                        (noo_now * 1e9) as u64,
                        navigation_input.mode(),
                    )?,
                )?;
            }
        }
        // The v0 command layout is only confirmed for the T6w5 Jetson graph.
        // All other models keep their map and the original command contract.
        let usb_nav = select_usb_navigation(navigation_input.mode(), navigation);
        if let Some(model) = usb_navigation {
            model.set_navigation(&usb_nav)?;
        }
        let px_selected = external.parallax_selected();
        let px_mode = if px_selected {
            parameters::integer(&params, "SsikssikCruiseMode").unwrap_or(0)
        } else {
            0
        };
        let px_calibrated = extra.is_some() && calibration.calibrated() && !dropped.prepare_only;
        let px_frame = parallax::FrameMeta {
            frame_id: frame.metadata.frame_id,
            timestamp_eof: frame.metadata.timestamp_eof,
            main_sof: frame.metadata.timestamp_sof,
            extra_sof: extra_frame.metadata.timestamp_sof,
        };
        let mut parallax_wide = Vec::new();
        let mut parallax_motion = if px_selected {
            parallax::request(
                px_mode,
                &subscribers.state,
                sources.car,
                px_frame,
                px_calibrated,
                inference_started,
            )
            .and_then(|mut sample| {
                let mut angles = rpy?;
                angles[2] = (angles[2] - state.settings.camera_yaw_trim.to_radians()) as f32 as f64;
                let layout = &extra_frame.buffer.layout;
                if external.local_wide_requested() {
                    parallax_wide.resize(openpilot_jetlink::parallax::WIDE_WORDS, 0.);
                }
                px_strips.fill(
                    &mut sample,
                    &mut parallax_wide,
                    extra_frame.buffer.bytes(),
                    [layout.width, layout.height, layout.stride],
                    angles,
                )?;
                Some(sample)
            })
        } else {
            None
        };
        let (mic, mic_failed) = px_mic.update(
            px_selected && matches!(px_mode, 1..=3),
            loop_start,
            openpilot_driving_modeld::parallax_audio::Microphone::open,
        );
        if mic_failed {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Warning,
                    format!("Parallax microphone unavailable; retrying every {MIC_RETRY_INTERVAL_S:.1} s"),
                ),
            )?;
        }
        if let Some(mic) = mic {
            mic.update(parallax_motion.as_mut().map(|m| m.as_mut_slice()));
        }
        external.begin(
            openpilot_jetlink::runtime::FrameInput {
                drop_ratio: dropped.ratio,
                engaged: !join_valid.into_iter().all(|v| v) || sources.engaged(&subscribers.state),
                controls,
                frame: frame.metadata.frame_id,
                source_sof: frame.metadata.timestamp_sof,
                prepare_only: dropped.prepare_only,
                camera_ready: calibration.seen() && !runtime.uses_usb(),
                desire,
                traffic,
                action: [lateral as f32, longitudinal as f32],
                navigation: select_jetlink_navigation(
                    navigation_input.mode(),
                    external.selected_sha(),
                    navigation,
                ),
                parallax_motion,
                parallax_wide,
                noo_map: nav_source
                    .filter(|_| noo_v8)
                    .and_then(|input| input.noo_map()),
                noo_motion: if px_selected {
                    parallax::valid_motion(
                        1,
                        &subscribers.state,
                        sources.car,
                        px_frame,
                        px_calibrated,
                        inference_started,
                    )
                    .map(|(v, k)| (px_frame.frame_id, px_frame.timestamp_eof, v, k))
                } else {
                    None
                },
            },
            |warped| {
                runtime
                    .warp_for_jetlink(
                        &frame.buffer,
                        &extra_frame.buffer,
                        [calibration.main(), calibration.extra()],
                        warped,
                    )
                    .map_err(|error| openpilot_jetlink::Error::Native(error.to_string()))
            },
        );
        jetlink::persist(&params, &mut external_stored, &external.status)?;
        // carrot's JoiningModel.run: a frame the peer model answers is not also
        // run on the internal model. The internal model's history goes stale
        // meanwhile and is cleared before its next run.
        let external_frame = external.awaiting_frame() && !runtime.uses_usb();
        let prediction = if external_frame {
            internal_stale = true;
            Ok(None)
        } else {
            if internal_stale {
                runtime.reset_internal()?;
                internal_stale = false;
            }
            runtime.update_camera_inputs(model_controls, live_delay, nav_source);
            runtime.set_usb_live_frame(frame.metadata.timestamp_eof as f64 * 1e-9);
            runtime.infer(
                &frame.buffer,
                &extra_frame.buffer,
                [calibration.main(), calibration.extra()],
                dropped.prepare_only,
            )
        };
        // First-use initialization can outlive its camera pair. Never publish
        // that stale prediction or finish startup until a fresh pair arrives.
        if runtime.uses_usb()
            && matches!(prediction, Ok(Some(_)))
            && std::mem::take(&mut cold_usb_frame)
        {
            let age = process::monotonic() - frame.metadata.timestamp_eof as f64 * 1e-9;
            if !(0. ..0.15).contains(&age) {
                eprintln!("eGPU startup: skipping stale first result ({age:.3}s)");
                continue;
            }
        }
        let prediction = match prediction {
            Ok(prediction) => prediction,
            Err(error) if runtime.uses_usb() => {
                logger.emit(
                    log_site!(),
                    Record::text(
                        Level::Error,
                        format!("eGPU model failed, falling back to internal GPU: {error}"),
                    ),
                )?;
                if let Some(active_recovery) = &mut recovery {
                    if let Err(arm_error) =
                        active_recovery.failed(process::monotonic(), &error.to_string())
                    {
                        eprintln!("eGPU recovery could not be armed: {arm_error}");
                        recovery = None;
                    }
                }
                usb_selection::fail(&params)?;
                usb_first_publication = false;
                cold_usb_frame = false;
                runtime.disable_usb();
                runtime.reset_internal_after_usb()?;
                drops.reset_warmup();
                // A failed USB wait can outlive this camera pair. The consumed
                // frame is already accounted for by DropTracker; receive a fresh
                // synchronized pair before native inference or publication.
                continue;
            }
            Err(error) => return Err(error),
        };
        let mut prediction = external.finish(prediction);
        if external_frame && prediction.is_none() {
            // "Jetlink failed; restoring local model": the peer's frame was
            // lost (the fault file already asks for disengagement), so this
            // frame is answered by the internal model from a cleared history.
            runtime.reset_internal()?;
            runtime.update_camera_inputs(model_controls, live_delay, nav_source);
            internal_stale = false;
            prediction = runtime.infer(
                &frame.buffer,
                &extra_frame.buffer,
                [calibration.main(), calibration.extra()],
                dropped.prepare_only,
            )?;
            if prediction.is_some() {
                external.count_native_output();
            }
        }
        jetlink::persist(&params, &mut external_stored, &external.status)?;
        external_display.update_selected(
            &external.status,
            &external.detail,
            openpilot_jetlink::now_ns() as f64 / 1e9,
            external.selected_sha(),
        )?;
        let model_execution_time = start.elapsed().as_secs_f64();
        let inference_finished = process::monotonic();
        let inference_cpu_ms = (thread_cpu() - inference_cpu_start) * 1000.0;
        let published = prediction.is_some();
        let mut model_valid = false;
        if let Some(prediction) = prediction {
            // Use the current lines for desire, but commit the filter only once
            // this frame has passed the same publication deadline as modelV2.
            let mut noo_line_block = [false; 2];
            let aux_now = process::monotonic();
            let pending_aux = step_noo_aux(
                &mut noo_aux_filter,
                prediction.noo_aux.as_ref(),
                v_ego,
                aux_now,
            )
            .map(|(aux, next, out)| {
                noo_line_block = out.line_block;
                (aux, next, out, (aux_now * 1e9) as u64, noo_aux::boot_ns())
            });
            let config = if (publication.desire.frame + 1).is_multiple_of(100)
                || publication.desire.frame == 0
            {
                Some(parameters::desire_config_for_profile(
                    &params,
                    profile,
                    publication.desire.kick_supported,
                )?)
            } else {
                None
            };
            let now = process::timestamp()?;
            if hda1 && (publication.desire.frame == 0 || config.is_some()) {
                // Generic lane settings normally load on frame 100. Do not
                // apply the default mode 0 to a mode 1/2 car during startup.
                lane_enabled = openpilot_ssikssik::peripherals::lane_rate(&params)? > 0
                    && match &config {
                        Some(settings) => settings.line_check == 0,
                        None => parameters::integer(&params, "LaneLineCheck")? == 0,
                    };
            }
            // Type is display-only. It cannot create a lane-line edge or authorize a change.
            publication.desire.set_lane_colors(lane_enabled.then(|| {
                lane_reader
                    .read(&subscribers.state, now)
                    .map(|line| line.color)
            }));
            let desire_now = now as f64 * 1e-9;
            let navigation = if subscribers.state.topic("carrotMan")?.fresh(desire_now, 1.) {
                sources.navigation
            } else {
                idle_navigation
            };
            let previous_action = state.previous_action;
            let mut messages = publication.build(
                &mut state,
                Output {
                    prediction: &prediction,
                    timing: ModelTiming {
                        log_mono_time: now,
                        frame_id: frame.metadata.frame_id,
                        frame_id_extra: extra_frame.metadata.frame_id,
                        camera_state_frame_id: sources.road.get_frame_id(),
                        frame_drop: dropped.ratio,
                        timestamp_eof: frame.metadata.timestamp_eof,
                        model_execution_time,
                        valid: calibration.seen(),
                    },
                    simulation,
                    dropped: dropped.dropped,
                    raw_predictions: jetlink::raw_predictions(
                        raw,
                        external.status.decision.source,
                        runtime.raw_predictions(),
                    )?,
                },
                Sources {
                    params: &params,
                    car: sources.car,
                    navigation,
                    lane: bus::nav_lane(&subscribers.state).unwrap_or(None),
                    // 12-09 drive (00000d14): the aux head's stop line jumped 8-24 m and
                    // held left turns past TMAP's point, and its lines held right turns
                    // to the end; turn timing is the recognizer's line and TMAP again.
                    stop_line: bus::stop_line(&subscribers.state, rpy, v_ego, desire_now),
                    radar: sources.radar,
                    car_state_ns: subscribers.state.topic("carState")?.log_mono_time,
                    radar_state_ns: subscribers.state.topic("radarState")?.log_mono_time,
                    radar_display_fresh: subscribers
                        .state
                        .topic("radarState")?
                        .fresh(desire_now, 0.35),
                    noo_line_block,
                    // Off since the 12-09 drive (see stop_line above); logged in nooAux.
                    noo_turn_lines: None,
                    lateral_active: sources.control.get_lat_active(),
                    live_lateral_delay: sources.delay.get_lateral_delay().into(),
                    indicator: indicator::inputs(
                        &subscribers.state,
                        sources.control,
                        &params,
                        &publication.desire,
                        support.kick_no_lever,
                        desire_now,
                    )?,
                    parallax: (external.status.decision.source
                        == openpilot_jetlink::transition::Source::Jetlink
                        && external.parallax_selected())
                    .then_some(parallax::PublishContext {
                        mode: px_mode,
                        state: &subscribers.state,
                        car: sources.car,
                        frame: px_frame,
                        calibrated: px_calibrated,
                        started: inference_started,
                    }),
                },
                || config.clone().unwrap_or_default(),
                |allowed| commands.read(allowed, process::monotonic()),
            )?;
            model_valid = messages
                .model
                .get_root_as_reader::<event::Reader>()?
                .get_valid();
            if let Some(guide) = turn_guide.as_mut().filter(|g| g.enabled()) {
                if model_valid && px_calibrated {
                    if let event::ModelV2(model) =
                        messages.model.get_root::<event::Builder>()?.which()?
                    {
                        openpilot_driving_modeld::turn_guide::publish(
                            guide,
                            model?,
                            &subscribers.state,
                            &sources,
                            frame.metadata,
                            extra_frame,
                            calibration.stock_extra(),
                        );
                    }
                } else {
                    guide.reset();
                }
            }
            if let Some(guide) = hipass.as_mut().filter(|g| g.enabled()) {
                if model_valid && px_calibrated {
                    if let event::ModelV2(model) =
                        messages.model.get_root::<event::Builder>()?.which()?
                    {
                        openpilot_driving_modeld::turn_guide::publish_hipass(
                            guide,
                            model?,
                            &subscribers.state,
                            &sources,
                            frame.metadata,
                            extra_frame,
                            calibration.stock_extra(),
                        );
                    }
                } else {
                    guide.reset();
                }
            }
            let mut fresh = true;
            if let Some((aux, next, mut out, mono_ns, boot_ns)) = pending_aux {
                fresh = external.valid_at_publish();
                out.valid &= model_valid && fresh;
                if out.valid {
                    noo_aux_filter = next;
                }
                publishers.send(
                    "nooAux",
                    &noo_aux::message(aux, &out, frame.metadata.frame_id, mono_ns, boot_ns)?,
                )?;
            }
            fresh = fresh && external.valid_at_publish();
            // A Jetlink frame may expire while publication is built.
            model_valid &= fresh;
            if model_valid {
                if prediction.noo_aux.is_some() {
                    noo_aux_filter.lane_change(
                        match publication.desire.lane_change_state {
                            openpilot_desire::types::State::Off => 0,
                            openpilot_desire::types::State::PreLaneChange => 1,
                            openpilot_desire::types::State::Starting => 2,
                            openpilot_desire::types::State::Finishing => 3,
                        },
                        publication.desire.lane_change_direction,
                    );
                }
            } else {
                // Never smooth the next action against a rejected model frame.
                state.previous_action = previous_action;
                if let Some(guide) = hipass.as_mut() {
                    guide.reset();
                }
                if let Some(guide) = turn_guide.as_mut() {
                    guide.reset();
                }
            }
            jetlink::persist(&params, &mut external_stored, &external.status)?;
            jetlink::publication(
                &mut messages,
                &external.status,
                fresh,
                jetlink::MapInputs {
                    jetlink: external.navigation_map(),
                    usb: runtime
                        .usb_navigation_model()
                        .map(|model| model.map_valid()),
                },
            )?;
            navigation_input.observe_camera(messages.model.get_root_as_reader::<event::Reader>()?);
            publishers.send(
                "modelV2",
                &capnp::serialize::write_message_to_words(&messages.model),
            )?;
            publishers.send(
                "drivingModelData",
                &capnp::serialize::write_message_to_words(&messages.driving),
            )?;
            publishers.send(
                "cameraOdometry",
                &capnp::serialize::write_message_to_words(&messages.pose),
            )?;
            if usb_first_publication && runtime.uses_usb() {
                usb_selection::published(&params)?;
                usb_first_publication = false;
            }
        }
        if !runtime.uses_usb() {
            if let Some(active_recovery) = &mut recovery {
                let now = process::monotonic();
                let camera_age = now - frame.metadata.timestamp_eof as f64 * 1e-9;
                let healthy = model_valid && !external_frame && (0. ..0.15).contains(&camera_age);
                let join_topics = ["carState", "selfdriveState", "carControl"];
                let mut valid = [false; 3];
                let mut received = [0.; 3];
                for (index, name) in join_topics.into_iter().enumerate() {
                    let topic = subscribers.state.topic(name)?;
                    valid[index] = topic.valid && topic.alive;
                    received[index] = topic.receive_time;
                }
                let join = openpilot_driving_modeld::recovery::may_join(
                    now,
                    valid,
                    received,
                    sources.car.get_standstill(),
                    f64::from(sources.car.get_v_ego()),
                    sources.car.get_steering_pressed(),
                );
                let join = join
                    && !external_frame
                    && !sources.control.get_lat_active()
                    && !sources.control.get_long_active();
                let previous = active_recovery.policy.state;
                let recovered = active_recovery
                    .observe(now, healthy, now - camera_ready, dropped.dropped > 0)
                    .and_then(|()| {
                        active_recovery.tick(
                            now,
                            params.get_bool("UsbGpuPresent")?
                                && params.get_bool("UsbGpuCompiled")?,
                            join,
                            join && sources.car.get_standstill()
                                && sources.car.get_v_ego().abs() < 0.01
                                && !sources.engaged(&subscribers.state),
                        )
                    });
                match recovered {
                    Ok(Some(model)) => {
                        runtime.enable_usb(model);
                        usb_first_publication = true;
                        cold_usb_frame = true;
                        params.put_bool("UsbGpuStartupFailed", false)?;
                        params.put_bool("UsbGpuActive", true)?;
                        params.put_bool("UsbGpuLoading", true)?;
                        drops.reset_warmup();
                    }
                    Ok(None) if previous != active_recovery.policy.state => {
                        use openpilot_driving_modeld::recovery_policy::State;
                        match active_recovery.policy.state {
                            State::Recovering | State::Ready => {
                                params.put_bool("UsbGpuLoading", true)?
                            }
                            State::Stopped => usb_selection::fail(&params)?,
                            _ => params.put_bool("UsbGpuLoading", false)?,
                        }
                    }
                    Ok(None) => {}
                    Err(error) => {
                        usb_selection::fail(&params)?;
                        eprintln!("eGPU recovery disabled; retaining internal model: {error}");
                        recovery = None;
                    }
                }
            }
        }
        {
            let now = process::monotonic();
            let backend = if external.status.decision.source
                == openpilot_jetlink::transition::Source::Jetlink
            {
                "jetlink"
            } else if runtime.uses_usb() {
                "usbgpu"
            } else {
                "internal"
            };
            camera_gap.record(
                logger,
                now,
                frame.metadata.frame_id,
                observed_gap,
                backend,
                &[
                    ("camera_wait", (camera_ready - loop_start) * 1000.0),
                    (
                        "before_inference",
                        (inference_started - camera_ready) * 1000.0,
                    ),
                    ("inference", model_execution_time * 1000.0),
                    ("postprocess", (now - inference_finished) * 1000.0),
                    ("loop", (now - loop_start) * 1000.0),
                ],
            );
        }
        FrameTiming {
            frame_id: frame.metadata.frame_id,
            loop_start,
            cpu_start,
            camera_ready,
            camera_age_at_run_ms,
            inference_seconds: model_execution_time,
            inference_cpu_ms,
            inference_finished,
            postprocess_end: process::monotonic(),
            loop_end: process::monotonic(),
            cpu_end: thread_cpu(),
            dropped: observed_gap,
            published,
            jetlink: external.frame_stages_ms(),
        }
        .record(&mut diagnostics, logger);
        frame_count += 1;
        if options.frames == Some(frame_count) {
            break;
        }
    }
    Ok(())
}

const MIC_RETRY_INTERVAL_S: f64 = 2.0;

struct MicSlot<T> {
    mic: Option<T>,
    next_retry_s: f64,
    failed: bool,
}

impl<T> Default for MicSlot<T> {
    fn default() -> Self {
        Self {
            mic: None,
            next_retry_s: f64::NEG_INFINITY,
            failed: false,
        }
    }
}

impl<T> MicSlot<T> {
    /// Returns `(active_mic, newly_failed)` while throttling repeated open failures.
    fn update(
        &mut self,
        enabled: bool,
        now: f64,
        open: impl FnOnce() -> Option<T>,
    ) -> (Option<&mut T>, bool) {
        if !enabled {
            self.mic = None;
            self.next_retry_s = f64::NEG_INFINITY;
            self.failed = false;
            return (None, false);
        }
        let mut newly_failed = false;
        if self.mic.is_none() && now >= self.next_retry_s {
            if let Some(mic) = open() {
                self.mic = Some(mic);
                self.failed = false;
                self.next_retry_s = f64::NEG_INFINITY;
            } else {
                self.next_retry_s = now + MIC_RETRY_INTERVAL_S;
                newly_failed = !self.failed;
                self.failed = true;
            }
        }
        (self.mic.as_mut(), newly_failed)
    }
}

fn step_noo_aux<'a>(
    filter: &mut noo_aux::Filter,
    aux: Option<&'a [f32; openpilot_modeld::prediction::NOO_AUX_LEN]>,
    v_ego: f64,
    now: f64,
) -> Option<(
    &'a [f32; openpilot_modeld::prediction::NOO_AUX_LEN],
    noo_aux::Filter,
    noo_aux::Output,
)> {
    match aux {
        Some(aux) => {
            let mut next = filter.clone();
            let out = next.update(aux, v_ego, now);
            Some((aux, next, out))
        }
        None => {
            *filter = noo_aux::Filter::default();
            None
        }
    }
}

fn select_usb_navigation(
    mode: i64,
    navigation: [f32; openpilot_modeld::navigation::NAVIGATION_LEN],
) -> [f32; openpilot_modeld::navigation::NAVIGATION_LEN] {
    if mode == 3 {
        [0.; openpilot_modeld::navigation::NAVIGATION_LEN]
    } else {
        navigation
    }
}

fn select_jetlink_navigation(
    mode: i64,
    selected_sha: &str,
    navigation: [f32; openpilot_modeld::navigation::NAVIGATION_LEN],
) -> [f32; openpilot_modeld::navigation::NAVIGATION_LEN] {
    if mode == 3 && selected_sha != openpilot_jetlink::jetson_pick::T6W5_SHA {
        [0.; openpilot_modeld::navigation::NAVIGATION_LEN]
    } else {
        navigation
    }
}

#[cfg(test)]
mod navigation_gating_tests {
    use super::*;
    use openpilot_jetlink::jetson_pick::T6W5_SHA;
    use openpilot_modeld::navigation::NAVIGATION_LEN;

    #[test]
    fn noo_47_command_layout_only_reaches_compatible_t6w5_jetlink_model() {
        let zeros = [0.0f32; NAVIGATION_LEN];
        let mut non_zero = [0.0f32; NAVIGATION_LEN];
        non_zero[0] = 1.0;
        non_zero[29] = 0.5;
        non_zero[46] = 0.25;

        // Mode 3 (NOO v0 47 floats) is strictly restricted to Jetlink T6W5_SHA.
        assert_eq!(select_jetlink_navigation(3, T6W5_SHA, non_zero), non_zero);
        for other_sha in ["", "n16-other-sha", "kr-v5-sha", "kr-v8-sha"] {
            assert_eq!(select_jetlink_navigation(3, other_sha, non_zero), zeros);
        }
        // USB backend never receives mode-3 NOO vector.
        assert_eq!(select_usb_navigation(3, non_zero), zeros);

        // Ordinary navigation modes (0, 1, 2) pass through unchanged on all backends.
        for mode in [0, 1, 2] {
            assert_eq!(select_usb_navigation(mode, non_zero), non_zero);
            assert_eq!(
                select_jetlink_navigation(mode, T6W5_SHA, non_zero),
                non_zero
            );
            assert_eq!(
                select_jetlink_navigation(mode, "n16-other-sha", non_zero),
                non_zero
            );
        }
    }

    #[test]
    fn noo_aux_filter_resets_cleanly_when_model_drops_noo_aux() {
        use openpilot_modeld::prediction::NOO_AUX_LEN;

        let mut filter = noo_aux::Filter::default();
        filter.set_map_lanes(3, 0);
        let mut active = [-10.0_f32; NOO_AUX_LEN];
        active[0] = 10.0; // light visible
        active[1] = 10.0; // red
        active[6] = 10.0; // stop line visible
        active[7] = 0.5; // 25 m
        active[10] = 10.0; // left solid
        active[14] = 10.0; // left yellow

        let mut t = 10.0;
        let mut last_out = noo_aux::Output::default();
        for _ in 0..25 {
            let (_, next, out) = step_noo_aux(&mut filter, Some(&active), 10.0, t).unwrap();
            filter = next;
            last_out = out;
            t += 0.05;
        }
        assert_eq!(last_out.light, noo_aux::RED);
        assert!(last_out.stop_m.is_some());
        assert_eq!(last_out.line_block, [true, false]);
        assert_eq!(last_out.lane, 1);

        // Switching to a model without noo_aux resets all filter memory.
        assert!(step_noo_aux(&mut filter, None, 10.0, t).is_none());

        // Immediately (within 0.05 s < 0.5 s hold window), a neutral aux frame must see clean state.
        let neutral = [-10.0_f32; NOO_AUX_LEN];
        let (_, _, reset_out) = step_noo_aux(&mut filter, Some(&neutral), 10.0, t + 0.05).unwrap();
        assert_eq!(reset_out.light, noo_aux::NONE);
        assert_eq!(reset_out.stop_m, None);
        assert_eq!(reset_out.line_block, [false, false]);
        assert_eq!(reset_out.lane, 0);
        assert_eq!(reset_out.map_lanes, [0, 0]);
    }

    #[test]
    fn parallax_mic_open_retries_are_backed_off_and_logged_once_per_transition() {
        let mut slot = MicSlot::default();
        let mut attempts = 0usize;

        // First failure logs once and sets the retry cooldown.
        let (mic, failed) = slot.update(true, 10.0, || {
            attempts += 1;
            None
        });
        assert!(mic.is_none());
        assert!(failed);
        assert_eq!(attempts, 1);

        // Within the cooldown window, open() is not called again.
        let (mic, failed) = slot.update(true, 11.9, || {
            attempts += 1;
            Some(1u8)
        });
        assert!(mic.is_none());
        assert!(!failed);
        assert_eq!(attempts, 1);

        // After the cooldown, retry runs; continued failure stays silent.
        let (mic, failed) = slot.update(true, 12.0, || {
            attempts += 1;
            None
        });
        assert!(mic.is_none());
        assert!(!failed);
        assert_eq!(attempts, 2);

        // Next retry succeeds and clears failure state.
        let (mic, failed) = slot.update(true, 14.0, || {
            attempts += 1;
            Some(7u8)
        });
        assert_eq!(mic.map(|v| *v), Some(7u8));
        assert!(!failed);
        assert_eq!(attempts, 3);

        // Disabling drops the handle and resets cooldown so re-enabling opens immediately.
        let (mic, failed) = slot.update(false, 14.1, || {
            attempts += 1;
            Some(8u8)
        });
        assert!(mic.is_none());
        assert!(!failed);
        let (mic, failed) = slot.update(true, 14.2, || {
            attempts += 1;
            None
        });
        assert!(mic.is_none());
        assert!(failed);
        assert_eq!(attempts, 4);
    }
}
