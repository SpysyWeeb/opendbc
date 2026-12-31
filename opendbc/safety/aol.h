#ifndef SAFETY_AOL_H
#define SAFETY_AOL_H

#include "opendbc/safety/declarations.h"

// Sometimes-On-Lateral (SOL, "aol" in the code): openpilot may steer while the driver controls the speed with the pedals or with
// the car's own cruise control. Only for SAFETY_HYUNDAI without openpilot longitudinal control, and only with ALT_EXP_AOL_ENABLE.
//
// lateral_allowed needs both sides: the driver, seen here on CAN, and openpilot, which confirms it with its heartbeat.
// On:  the driver presses the lane keeping button or turns on the main switch of the cruise control with its button. CAN is faster
//      than openpilot's heartbeat, so the request waits for it, but not for long. openpilot alone never gets the permission.
// Off: the main switch is turned off, openpilot's heartbeat says off or is lost, or an RX check fails. Only a new request turns it on again.
// The pedals and the cruise control do not change it. It allows steering within the same limits as controls_allowed, and nothing else.
// Where SOL is possible it is the only permission to steer: controls_allowed, from the car's cruise control, does not count there.

#define ALT_EXP_AOL_ENABLE 1024

static uint32_t safety_ts;

static bool aol_possible(void) {
  return (safety_setup.current_safety_mode == SAFETY_HYUNDAI) && !safety_setup.hyundai_longitudinal &&
         GET_FLAG(safety_setup.alternative_experience, ALT_EXP_AOL_ENABLE);
}

static bool steering_allowed(void) {
  return aol_possible() ? safety.lateral_allowed : safety.controls_allowed;
}

static void aol_exit(void) {
  safety.lateral_allowed = false;
  safety.aol_requested = false;
}

static void aol_request(void) {
  safety.aol_requested = true;
  safety.aol_request_ts = safety_ts;
}

// the button of the main switch, on the steering wheel
static void aol_main_button(bool pressed) {
  if (pressed) {
    safety.aol_main_button = true;
    safety.aol_main_button_ts = safety_ts;
  }
}

// the main switch of the car's cruise control. It can also go on by itself, when the car starts: only with its button is it a request
static void aol_main_switch(bool on) {
  if (safety.aol_main_button && on && !safety.acc_main_on) {
    aol_request();
  }
  if (!on && safety.acc_main_on) {
    aol_exit();
  }
  safety.acc_main_on = on;
}

// runs on every message, after the hook of the car
static void aol_rx(const CANPacket_t *msg) {
  const uint32_t AOL_REQUEST_TIMEOUT = 1000000U;  // 1s, openpilot's heartbeat comes every 100ms
  const uint32_t AOL_MAIN_BUTTON_TIME = 1000000U;  // 1s, the main switch follows its button within this time

  if (aol_possible()) {
    // BCM_PO_11, the lane keeping button. Not every car has it, so it is not one of the RX checks
    if (msg_matches(msg, 0x391U, 0U, 8U)) {
      const bool pressed = GET_BIT(msg, 4U);
      if (pressed && !safety.aol_button_prev) {
        aol_request();
      }
      safety.aol_button_prev = pressed;
    }

    if (safety_get_ts_elapsed(safety_ts, safety.aol_main_button_ts) > AOL_MAIN_BUTTON_TIME) {
      safety.aol_main_button = false;
    }
    if (safety_get_ts_elapsed(safety_ts, safety.aol_request_ts) > AOL_REQUEST_TIMEOUT) {
      safety.aol_requested = false;
    }
    if (safety.aol_requested && safety.heartbeat_engaged_aol && !safety.safety_rx_checks_invalid) {
      safety.lateral_allowed = true;
      safety.aol_requested = false;
    }
  } else {
    aol_exit();
  }
}

#endif  // SAFETY_AOL_H
