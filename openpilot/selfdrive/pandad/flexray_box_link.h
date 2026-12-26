#pragma once

#include <algorithm>
#include <string>
#include <vector>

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
// data_speed_kbps: the rate the box's link is at, 2 Mbit/s until flexray_box_rate.h switched it
inline void update_flexray_box_link(Panda *panda, uint16_t data_speed_kbps = FLEXRAY_BOX_DATA_SPEED_KBPS) {
  auto can_health = panda->get_can_state(FLEXRAY_BOX_BUS);
  if (can_health && !can_health->canfd_enabled) {
    panda->set_obd_can_mode(true);
    panda->set_can_data_speed(FLEXRAY_BOX_BUS, data_speed_kbps);
  }
}

// Adds a copy of the FlexRay frames forwarded on bus 1 to the log, in the layout of the box's USB stream (see
// unpack_flexray_buffer): address = frame ID, data = cycle count + payload, bus 5 = ECU side, 6 = vehicle side, and
// 7 while the box is in bypass and can't tell the side. Unlike over USB, payloads can end in CAN-FD padding.
class FlexrayBoxCopy {
public:
  void update(std::vector<can_frame> &frames) {
    const size_t received = frames.size();
    for (size_t i = 0; i < received; i++) {
      const long address = frames[i].address;
      const long tag = address >> 19, source = (address >> 17) & 0x3, frame_id = (address >> 6) & 0x7FF;
      if (frames[i].src != FLEXRAY_BOX_BUS || (tag != 1 && tag != 2) || source == 2 || frame_id == 0) {
        continue;
      }
      const std::string dat = frames[i].dat;
      if (tag == 1) {
        add(frames, address, dat);
      } else if (!dat.empty()) {
        // [index << 4 | count] + up to 63 bytes, sent back to back
        const int index = (uint8_t)dat[0] >> 4, count = dat[0] & 0xF;
        if (index == 0) {
          segments_address = address;
          segments_count = count;
          segments_next = 0;
          segments.clear();
        }
        if (address != segments_address || count != segments_count || index != segments_next || index >= count) {
          segments_address = -1;
          continue;
        }
        segments += dat.substr(1);
        segments_next++;
        if (segments_next == count) {
          add(frames, address, segments);
          segments_address = -1;
        }
      }
    }
  }

private:
  static void add(std::vector<can_frame> &frames, long address, const std::string &payload) {
    constexpr long source_bus[] = {6, 5, -1, 7};
    frames.push_back({(address >> 6) & 0x7FF, (std::string(1, (char)(address & 0x3F)) + payload).substr(0, 255), source_bus[(address >> 17) & 0x3]});
  }

  long segments_address = -1;
  int segments_count = 0, segments_next = 0;
  std::string segments;
};
