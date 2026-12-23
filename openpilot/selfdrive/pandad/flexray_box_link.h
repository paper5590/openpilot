#pragma once

#include "openpilot/cereal/gen/cpp/car.capnp.h"
#include "selfdrive/pandad/panda.h"

// The FlexRay box's CAN-FD link is on the OBD pins. Stock panda firmware connects bus 1 to the normal pins in every car
// safety mode, and sends classic CAN until it receives a CAN-FD frame, which the box only sends once it got a CAN-FD
// SUBSCRIBE. So pandad sets up both. If this fails there is no box heartbeat, and the panda allows no controls.

// VOLVO_FLAG_FLEXRAY_BOX in opendbc/safety/modes/volvo.h
constexpr uint16_t VOLVO_FLAG_FLEXRAY_BOX = 2U;
constexpr uint16_t FLEXRAY_BOX_BUS = 1U;
constexpr uint16_t FLEXRAY_BOX_DATA_SPEED_KBPS = 2000U;

inline bool uses_flexray_box(cereal::CarParams::SafetyModel safety_model, uint16_t safety_param) {
  return safety_model == cereal::CarParams::SafetyModel::VOLVO && (safety_param & VOLVO_FLAG_FLEXRAY_BOX) != 0U;
}

// Call regularly: the panda resets the pins and CAN-FD together, on a safety mode or harness orientation change
inline void update_flexray_box_link(Panda *panda) {
  auto can_health = panda->get_can_state(FLEXRAY_BOX_BUS);
  if (can_health && !can_health->canfd_enabled) {
    panda->set_obd_can_mode(true);
    panda->set_can_data_speed(FLEXRAY_BOX_BUS, FLEXRAY_BOX_DATA_SPEED_KBPS);
  }
}
