#pragma once

// EV4 camera harness only. These bits have separate meanings in classic CAN.
#define HYUNDAI_PARAM_CANFD_EV4_ALT2 8192U
#define HYUNDAI_PARAM_CANFD_EV4_ALWAYS_LATERAL 16384U
#define HYUNDAI_EV4_RX_TIMEOUT_US 120000U  // three ALT2 periods
#define HYUNDAI_EV4_GAS_TAP_MAX_US 440000U  // <400 ms host tap + 50 Hz CAN margin
#define HYUNDAI_EV4_RESUME_HOST_WINDOW_US 200000U
#define HYUNDAI_EV4_MAIN 8U
#define HYUNDAI_EV4_LFA 0x80U
#define HYUNDAI_EV4_WAIT_NEUTRAL 0xffU

static RxCheck hyundai_ev4_rx_checks[] = {
  {.msg = {{0x35,  0, 32, .max_counter = 0x7fU, .frequency = 50U}}},
  {.msg = {{0x175, 0, 24, .max_counter = 0xffU, .frequency = 50U}}},
  {.msg = {{0xa0,  0, 24, .max_counter = 0xffU, .frequency = 100U}}},
  {.msg = {{0xea,  0, 24, .max_counter = 0xffU, .frequency = 100U}}},
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)  // retain the existing 0x1AA watchdog
  {.msg = {{0x10b, 0, 16, .max_counter = 0x7fU, .frequency = 25U}}},
};

// A release can only resume the preceding driver-authorized session or a
// complete physical short gas tap. Neither an SCC packet nor a heartbeat alone
// can create or extend this opportunity.
typedef enum {
  EV4_RESUME_IDLE,
  EV4_RESUME_BRAKING,
  EV4_RESUME_WAIT_HOST,
  EV4_RESUME_GAS_TAPPING,
  EV4_RESUME_GAS_WAIT_HOST,
  EV4_RESUME_ACTIVE,
} Ev4ResumeState;

typedef struct {
  Ev4ResumeState resume;
  uint32_t resume_us;
  uint32_t tcs_us;
  uint8_t tcs_counter;
  uint32_t accel_us;
  uint8_t accel_counter;
  bool resume_stopped;
  bool enabled;
  bool always_lateral;
  bool drive;
  bool angle_pending;
  bool lateral_cancelled;
  bool cruise_cancelled;
  bool neutral_seen;
  uint8_t pressed;
  uint8_t counter;
  uint32_t button_us;
} HyundaiEv4;
static HyundaiEv4 hyundai_ev4;

static void hyundai_ev4_init(uint16_t param) {
  const bool enabled = GET_FLAG(param, HYUNDAI_PARAM_CANFD_EV4_ALT2) && hyundai_canfd_hda2 && hyundai_camera_scc &&
                       hyundai_longitudinal && hyundai_canfd_alt_buttons && hyundai_ev_gas_signal;
  hyundai_canfd_ev4_enabled = enabled;
  hyundai_ev4 = (HyundaiEv4){
    .enabled = enabled,
    .always_lateral = enabled && GET_FLAG(param, HYUNDAI_PARAM_CANFD_EV4_ALWAYS_LATERAL),
  };
}

// The 1 Hz watchdog is too slow for a button release or a queued command.
// Require recent, validated inputs even when longitudinal control is off.
static bool hyundai_ev4_inputs_fresh(void) {
  if (relay_malfunction || safety_rx_checks_invalid) {
    return false;
  }
  const uint32_t now = microsecond_timer_get();
  for (int i = 0; i < current_safety_config.rx_checks_len; i++) {
    const RxStatus *status = &current_safety_config.rx_checks[i].status;
    if (!status->msg_seen || !status->valid_checksum || !status->valid_quality_flag || status->lagging ||
        (status->wrong_counters >= MAX_WRONG_COUNTERS) || (get_ts_elapsed(now, status->last_timestamp) >= HYUNDAI_EV4_RX_TIMEOUT_US)) {
      return false;
    }
  }
  return true;
}

static bool hyundai_ev4_motion_inhibited(void) {
  return !hyundai_ev4.drive || regen_braking ||
         (gas_pressed && !GET_FLAG(alternative_experience, ALT_EXP_DISABLE_DISENGAGE_ON_GAS));
}

static bool hyundai_ev4_ready(void) {
  return hyundai_ev4.neutral_seen && !brake_pressed && !hyundai_ev4_motion_inhibited() && hyundai_ev4_inputs_fresh();
}

// An inactive packet or loss of permission must also retire the last-packet
// reuse slot. Keep the normal FIFO timing when streaming inactive packets.
static void hyundai_ev4_drop_angle(void) {
  if (hyundai_ev4.angle_pending) {
    CanfdBufferedFwd *angle = canfd_bfwd_find(0xCB, 0);
    if (angle != NULL) {
      canfd_bfwd_reset(angle);
    }
    hyundai_ev4.angle_pending = false;
  }
}

static void hyundai_ev4_revoke(void) {
  if (hyundai_ev4.enabled) {
    controls_allowed = false;
    hyundai_ev4.resume = EV4_RESUME_IDLE;
    hyundai_ev4.neutral_seen = false;
    hyundai_ev4.angle_pending = false;
    hyundai_ev4.pressed = 0U;
    hyundai_canfd_reset_commands(false);
  }
}

// Only the original ECAN RX reaches here. Host ALT2 intent and the forwarded
// copy are never input to this state machine. A held button at startup, a gap,
// or a transition between buttons cannot stand in for a press and release.
static void hyundai_ev4_buttons(const CANPacket_t *pkt) {
  const uint32_t now = microsecond_timer_get();
  const uint8_t counter = hyundai_canfd_get_counter(pkt);
  const uint8_t button = GET_BYTE(pkt, 10) & 0x8fU;
  if ((button != HYUNDAI_BTN_NONE) && (hyundai_ev4.resume != EV4_RESUME_ACTIVE)) {
    hyundai_ev4.resume = EV4_RESUME_IDLE;
  }
  if ((counter != ((hyundai_ev4.counter + 1U) & 0x7fU)) ||
      (get_ts_elapsed(now, hyundai_ev4.button_us) >= HYUNDAI_EV4_RX_TIMEOUT_US)) {
    hyundai_ev4_revoke();
  }
  hyundai_ev4.counter = counter;
  hyundai_ev4.button_us = now;
  if ((button & 0xfU) == HYUNDAI_EV4_MAIN) {
    hyundai_ev4.lateral_cancelled = true;
    hyundai_ev4.cruise_cancelled = true;
    hyundai_ev4_revoke();
  } else if ((button & 0xfU) == HYUNDAI_BTN_CANCEL) {
    // As on origin/main, CANCEL ends only longitudinal authority. An existing
    // always-on angle stream continues; the host withdraws it if configured.
    hyundai_ev4.cruise_cancelled = true;
    hyundai_ev4.resume = EV4_RESUME_IDLE;
    hyundai_ev4.pressed = HYUNDAI_EV4_WAIT_NEUTRAL;
    controls_allowed = false;
  } else if (button == HYUNDAI_BTN_NONE) {
    const uint8_t released = hyundai_ev4.pressed;
    hyundai_ev4.pressed = 0U;
    hyundai_ev4.neutral_seen = true;
    if ((released != 0U) && (released != HYUNDAI_EV4_WAIT_NEUTRAL) && hyundai_ev4_ready()) {
      hyundai_ev4.lateral_cancelled = false;
      if ((released == HYUNDAI_BTN_RESUME) || (released == HYUNDAI_BTN_SET)) {
        hyundai_ev4.cruise_cancelled = false;
        hyundai_ev4.resume = EV4_RESUME_IDLE;
        controls_allowed = true;
      }
    }
  } else if (((button == HYUNDAI_BTN_RESUME) || (button == HYUNDAI_BTN_SET) || (button == HYUNDAI_EV4_LFA)) &&
             ((hyundai_ev4.pressed == 0U) || (hyundai_ev4.pressed == button)) && hyundai_ev4_ready()) {
    hyundai_ev4.pressed = button;
  } else {
    // GAP, a chord or a changed press cannot request a new grant. Keep the
    // existing authority intact while the driver adjusts following distance.
    hyundai_ev4.pressed = HYUNDAI_EV4_WAIT_NEUTRAL;
  }
}

// A brake press may continue an existing stream, never start one or
// resurrect it after an inactive packet, a stop or a host timeout.
static bool hyundai_ev4_brake_continuation(void) {
  if (!hyundai_ev4.always_lateral || hyundai_ev4.lateral_cancelled || !hyundai_ev4.angle_pending) {
    return false;
  }
  const CanfdBufferedFwd *angle = canfd_bfwd_find(0xCB, 0);
  return (angle != NULL) && (get_ts_elapsed(microsecond_timer_get(), angle->last_push_us) < HYUNDAI_EV4_RX_TIMEOUT_US);
}

static bool hyundai_ev4_angle_allowed(void) {
  const bool permitted = brake_pressed ? hyundai_ev4_brake_continuation() :
                         (controls_allowed || (hyundai_ev4.always_lateral && !hyundai_ev4.lateral_cancelled));
  return permitted && vehicle_moving && hyundai_ev4.neutral_seen && !hyundai_ev4_motion_inhibited() && hyundai_ev4_inputs_fresh();
}

static void hyundai_ev4_check_interlocks(void) {
  // A brake or shift lasting less than one button period also invalidates
  // a pending release. Coming to rest does not cancel normal SCC hold.
  const bool inhibited = hyundai_ev4_motion_inhibited();
  // A stopped resume is a hold only. A gas tap releases the hold, not
  // permission for an automatic launch after the driver lifts the pedal.
  if ((hyundai_ev4.resume == EV4_RESUME_ACTIVE) && hyundai_ev4.resume_stopped && gas_pressed) {
    controls_allowed = false;
    hyundai_ev4.resume = EV4_RESUME_IDLE;
  }
  if (inhibited) {
    hyundai_ev4.resume = EV4_RESUME_IDLE;
  }
  if (gas_pressed && ((hyundai_ev4.resume == EV4_RESUME_BRAKING) ||
                      (hyundai_ev4.resume == EV4_RESUME_WAIT_HOST) ||
                      (hyundai_ev4.resume == EV4_RESUME_GAS_WAIT_HOST))) {
    hyundai_ev4.resume = EV4_RESUME_IDLE;
  }
  if (((hyundai_ev4.resume == EV4_RESUME_GAS_TAPPING) || (hyundai_ev4.resume == EV4_RESUME_GAS_WAIT_HOST)) &&
      (brake_pressed || !vehicle_moving || hyundai_ev4.lateral_cancelled || hyundai_ev4.cruise_cancelled ||
       !hyundai_ev4.neutral_seen || (hyundai_ev4.pressed != 0U))) {
    hyundai_ev4.resume = EV4_RESUME_IDLE;
  }
  if (brake_pressed || inhibited) {
    controls_allowed = false;
    if (hyundai_ev4.pressed != 0U) {
      hyundai_ev4.pressed = HYUNDAI_EV4_WAIT_NEUTRAL;
    }
  }
  if (!vehicle_moving || inhibited || (brake_pressed && !hyundai_ev4_brake_continuation())) {
    hyundai_ev4_drop_angle();
  }
}

// Invoked on validated original ECAN TCS, after generic brake disengagement.
// Require continuous pedal samples, an actual disengaged heartbeat during the
// press and a *new* host engagement within two 10 Hz periods after release.
static bool hyundai_ev4_resume_rx(const CANPacket_t *pkt, bool was_allowed, bool was_braking) {
  const uint32_t now = microsecond_timer_get();
  const uint8_t counter = hyundai_canfd_get_counter(pkt);
  const bool continuous = (counter == (uint8_t)(hyundai_ev4.tcs_counter + 1U)) &&
                          (get_ts_elapsed(now, hyundai_ev4.tcs_us) < HYUNDAI_EV4_RX_TIMEOUT_US);
  hyundai_ev4.tcs_counter = counter;
  hyundai_ev4.tcs_us = now;
  const uint32_t elapsed = get_ts_elapsed(now, hyundai_ev4.resume_us);
  bool resumed = false;
  if ((hyundai_ev4.resume == EV4_RESUME_GAS_TAPPING) || (hyundai_ev4.resume == EV4_RESUME_GAS_WAIT_HOST)) {
    if (!continuous || brake_pressed || !hyundai_ev4_inputs_fresh()) {
      hyundai_ev4.resume = EV4_RESUME_IDLE;
    }
    return false;
  }
  if ((hyundai_ev4.resume == EV4_RESUME_ACTIVE) && !brake_pressed) {
    // Do not lend the released session to a later automatic request.
    if (!heartbeat_engaged || !controls_allowed) {
      controls_allowed = false;
      hyundai_ev4.resume = EV4_RESUME_IDLE;
    }
  } else if (!continuous || !GET_FLAG(alternative_experience, ALT_EXP_EV4_BRAKE_RESUME) ||
      !hyundai_ev4.neutral_seen || (hyundai_ev4.pressed != 0U) || gas_pressed ||
      hyundai_ev4_motion_inhibited() || !hyundai_ev4_inputs_fresh()) {
    hyundai_ev4.resume = EV4_RESUME_IDLE;
  } else if (brake_pressed && !was_braking) {
    hyundai_ev4.resume = (was_allowed && heartbeat_engaged) ? EV4_RESUME_BRAKING : EV4_RESUME_IDLE;
    hyundai_ev4.resume_us = now;
  } else if (hyundai_ev4.resume == EV4_RESUME_BRAKING) {
    if ((elapsed >= 60000000U) || ((elapsed >= 200000U) && heartbeat_engaged)) {
      hyundai_ev4.resume = EV4_RESUME_IDLE;
    } else if (!brake_pressed) {
      hyundai_ev4.resume = ((elapsed >= 200000U) && !heartbeat_engaged && was_braking) ? EV4_RESUME_WAIT_HOST : EV4_RESUME_IDLE;
      hyundai_ev4.resume_us = now;
      hyundai_ev4.resume_stopped = !vehicle_moving;
    }
  } else if (hyundai_ev4.resume == EV4_RESUME_WAIT_HOST) {
    if (brake_pressed || (elapsed >= HYUNDAI_EV4_RESUME_HOST_WINDOW_US) || (vehicle_moving == hyundai_ev4.resume_stopped)) {
      hyundai_ev4.resume = EV4_RESUME_IDLE;
    } else if (heartbeat_engaged) {
      hyundai_ev4.resume = EV4_RESUME_ACTIVE;
      controls_allowed = true;
      resumed = true;
    }
  } else {
    // No pending physical brake cycle.
  }
  return resumed;
}

// Invoked on validated original ECAN ACCELERATOR (0x35) after interlocks.
// Require continuous 7-bit 0x35 counters, a complete short press->release while
// moving in Drive with no cancel latch, and a new host engagement within 200 ms.
static bool hyundai_ev4_gas_resume_rx(const CANPacket_t *pkt, bool was_allowed, bool was_gas) {
  const uint32_t now = microsecond_timer_get();
  const uint8_t counter = hyundai_canfd_get_counter(pkt);
  const bool continuous = (counter == ((hyundai_ev4.accel_counter + 1U) & 0x7fU)) &&
                          (get_ts_elapsed(now, hyundai_ev4.accel_us) < HYUNDAI_EV4_RX_TIMEOUT_US);
  hyundai_ev4.accel_counter = counter;
  hyundai_ev4.accel_us = now;
  if ((hyundai_ev4.resume == EV4_RESUME_BRAKING) || (hyundai_ev4.resume == EV4_RESUME_WAIT_HOST) ||
      (hyundai_ev4.resume == EV4_RESUME_ACTIVE)) {
    return false;
  }
  const uint32_t elapsed = get_ts_elapsed(now, hyundai_ev4.resume_us);
  bool resumed = false;
  if (!continuous || !GET_FLAG(alternative_experience, ALT_EXP_EV4_GAS_RESUME) ||
      !GET_FLAG(alternative_experience, ALT_EXP_DISABLE_DISENGAGE_ON_GAS) ||
      !hyundai_ev4.neutral_seen || hyundai_ev4.lateral_cancelled || hyundai_ev4.cruise_cancelled ||
      (hyundai_ev4.pressed != 0U) || brake_pressed || !vehicle_moving ||
      hyundai_ev4_motion_inhibited() || !hyundai_ev4_inputs_fresh()) {
    hyundai_ev4.resume = EV4_RESUME_IDLE;
  } else if (gas_pressed && !was_gas) {
    hyundai_ev4.resume = (!was_allowed && !controls_allowed && !heartbeat_engaged) ? EV4_RESUME_GAS_TAPPING : EV4_RESUME_IDLE;
    hyundai_ev4.resume_us = now;
  } else if (hyundai_ev4.resume == EV4_RESUME_GAS_TAPPING) {
    if ((elapsed >= HYUNDAI_EV4_GAS_TAP_MAX_US) || controls_allowed || heartbeat_engaged) {
      hyundai_ev4.resume = EV4_RESUME_IDLE;
    } else if (!gas_pressed) {
      hyundai_ev4.resume = ((elapsed > 0U) && was_gas) ? EV4_RESUME_GAS_WAIT_HOST : EV4_RESUME_IDLE;
      hyundai_ev4.resume_us = now;
      hyundai_ev4.resume_stopped = false;
    }
  } else if (hyundai_ev4.resume == EV4_RESUME_GAS_WAIT_HOST) {
    if (gas_pressed || (elapsed >= HYUNDAI_EV4_RESUME_HOST_WINDOW_US) || controls_allowed) {
      hyundai_ev4.resume = EV4_RESUME_IDLE;
    } else if (heartbeat_engaged) {
      hyundai_ev4.resume = EV4_RESUME_ACTIVE;
      hyundai_ev4.resume_stopped = false;
      controls_allowed = true;
      resumed = true;
    }
  } else {
    // No pending physical gas tap cycle.
  }
  return resumed;
}
