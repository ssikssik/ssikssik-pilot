#pragma once

// EV4 camera harness only. These bits have separate meanings in classic CAN.
#define HYUNDAI_PARAM_CANFD_EV4_ALT2 8192U
#define HYUNDAI_PARAM_CANFD_EV4_ALWAYS_LATERAL 16384U
#define HYUNDAI_EV4_RX_TIMEOUT_US 120000U  // three ALT2 periods
#define HYUNDAI_EV4_1BB_ARM_MIN_US 30000U
#define HYUNDAI_EV4_1BB_ARM_MAX_US 70000U
#define HYUNDAI_EV4_1BB_MIN_US 20000U
#define HYUNDAI_EV4_1BB_TIMEOUT_US 150000U
#define HYUNDAI_EV4_1BB_ARM_COUNT 3U
#define HYUNDAI_EV4_MAIN 8U
#define HYUNDAI_EV4_WAIT_NEUTRAL 0xffU

static RxCheck hyundai_ev4_rx_checks[] = {
  {.msg = {{0x35,  0, 32, .max_counter = 0x7fU, .frequency = 50U}}},
  {.msg = {{0x175, 0, 24, .max_counter = 0xffU, .frequency = 50U}}},
  {.msg = {{0xa0,  0, 24, .max_counter = 0xffU, .frequency = 100U}}},
  {.msg = {{0xea,  0, 24, .max_counter = 0xffU, .frequency = 100U}}},
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)  // retain the existing 0x1AA watchdog
  {.msg = {{0x10b, 0, 16, .max_counter = 0x7fU, .frequency = 25U}}},
};

typedef struct {
  uint32_t vehicle_us;
  uint8_t seen;
} HyundaiEv4Source;

typedef struct {
  HyundaiEv4Source src_1bb;
  bool enabled;
  bool always_lateral;
  bool drive;
  bool angle_pending;
  bool cancel_held;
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

// Only the observed constant standard FD frame qualifies. The message's
// semantics are unknown, so even a one-bit change restores normal forwarding.
static bool hyundai_ev4_1bb_match(const CANPacket_t *pkt) {
  bool match = !pkt->extended && (pkt->fd != 0U) && !pkt->returned && !pkt->rejected &&
               (GET_LEN(pkt) == 32U) && (GET_BYTES(pkt, 0, 2) == 0xFFFFU);
  for (int i = 2; match && (i < 32); i++) {
    match = GET_BYTE(pkt, i) == 0U;
  }
  return match;
}

// Called only for EV4 0x1BB physical RX on buses 0 and 2. Vehicle (bus 0) and
// camera (bus 2) emit independent 20 Hz streams that drift in phase across a
// full 50 ms period. Latch once bus 0 shows three consecutive 20 Hz matching
// frames, then suppress matching bus 2 copies regardless of arrival order
// until bus 0 goes silent (>150 ms) or either bus sends a different frame.
static bool hyundai_ev4_1bb_duplicate(const CANPacket_t *pkt, uint32_t now) {
  HyundaiEv4Source *src = &hyundai_ev4.src_1bb;
  bool duplicate = false;
  if (!hyundai_ev4_1bb_match(pkt)) {
    *src = (HyundaiEv4Source){0};
  } else if (GET_BUS(pkt) == 0U) {
    if (src->seen == 0U) {
      src->seen = 1U;
      src->vehicle_us = now;
    } else {
      const uint32_t elapsed = get_ts_elapsed(now, src->vehicle_us);
      if (src->seen < HYUNDAI_EV4_1BB_ARM_COUNT) {
        if ((elapsed >= HYUNDAI_EV4_1BB_ARM_MIN_US) && (elapsed <= HYUNDAI_EV4_1BB_ARM_MAX_US)) {
          src->seen++;
        } else {
          src->seen = 1U;
        }
      } else if ((elapsed < HYUNDAI_EV4_1BB_MIN_US) || (elapsed > HYUNDAI_EV4_1BB_TIMEOUT_US)) {
        src->seen = 1U;
      } else {
        // Stay latched while bus 0 remains within [20 ms, 150 ms].
      }
      src->vehicle_us = now;
    }
  } else if (src->seen == HYUNDAI_EV4_1BB_ARM_COUNT) {
    if (get_ts_elapsed(now, src->vehicle_us) <= HYUNDAI_EV4_1BB_TIMEOUT_US) {
      duplicate = true;
    } else {
      *src = (HyundaiEv4Source){0};
    }
  } else {
    // Bus 2 frame before bus 0 is latched: forward normally.
  }
  return duplicate;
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
  if ((counter != ((hyundai_ev4.counter + 1U) & 0x7fU)) ||
      (get_ts_elapsed(now, hyundai_ev4.button_us) >= HYUNDAI_EV4_RX_TIMEOUT_US)) {
    hyundai_ev4_revoke();
  }
  hyundai_ev4.counter = counter;
  hyundai_ev4.button_us = now;
  hyundai_ev4.cancel_held = ((button & 0xfU) == HYUNDAI_EV4_MAIN) || ((button & 0xfU) == HYUNDAI_BTN_CANCEL);
  if (hyundai_ev4.cancel_held) {
    // Like other Hyundai/Kia cars, MAIN and CANCEL end only longitudinal
    // authority. An existing always-on angle stream continues; the host
    // withdraws it if configured. The host owns the MAIN and cancel states.
    hyundai_ev4.pressed = HYUNDAI_EV4_WAIT_NEUTRAL;
    controls_allowed = false;
  } else if (button == HYUNDAI_BTN_NONE) {
    const uint8_t released = hyundai_ev4.pressed;
    hyundai_ev4.pressed = 0U;
    hyundai_ev4.neutral_seen = true;
    if (((released == HYUNDAI_BTN_RESUME) || (released == HYUNDAI_BTN_SET)) && hyundai_ev4_ready()) {
      controls_allowed = true;
    }
  } else if (((button == HYUNDAI_BTN_RESUME) || (button == HYUNDAI_BTN_SET)) &&
             ((hyundai_ev4.pressed == 0U) || (hyundai_ev4.pressed == button)) && hyundai_ev4_ready()) {
    hyundai_ev4.pressed = button;
  } else {
    // GAP, LFA, a chord or a changed press cannot request a new grant. Keep the
    // existing authority intact while the driver adjusts following distance.
    hyundai_ev4.pressed = HYUNDAI_EV4_WAIT_NEUTRAL;
  }
}

// A brake press may continue an existing stream, never start one or
// resurrect it after an inactive packet, a stop or a host timeout.
static bool hyundai_ev4_brake_continuation(void) {
  if (!hyundai_ev4.always_lateral || !hyundai_ev4.angle_pending) {
    return false;
  }
  const CanfdBufferedFwd *angle = canfd_bfwd_find(0xCB, 0);
  return (angle != NULL) && (get_ts_elapsed(microsecond_timer_get(), angle->last_push_us) < HYUNDAI_EV4_RX_TIMEOUT_US);
}

static bool hyundai_ev4_angle_allowed(void) {
  const bool permitted = brake_pressed ? hyundai_ev4_brake_continuation() :
                         (controls_allowed || hyundai_ev4.always_lateral);
  return permitted && vehicle_moving && hyundai_ev4.neutral_seen && !hyundai_ev4_motion_inhibited() && hyundai_ev4_inputs_fresh();
}

static void hyundai_ev4_check_interlocks(void) {
  // A brake or shift lasting less than one button period also invalidates
  // a pending release. Coming to rest does not cancel normal SCC hold.
  const bool inhibited = hyundai_ev4_motion_inhibited();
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

// Like other Hyundai/Kia cars, a host cruise command grants longitudinal
// authority, so pedal and automatic engagement follow the same host rules.
// Braking, another gear, regen, stale inputs or a held CANCEL/MAIN still block it.
static void hyundai_ev4_host_engage(const CANPacket_t *pkt) {
  const uint32_t mode = (GET_BYTE(pkt, 8) >> 4U) & 7U;
  if (((mode == 1U) || (mode == 2U) || (mode == 4U)) && !hyundai_ev4.cancel_held && hyundai_ev4_ready()) {
    controls_allowed = true;
  }
}
