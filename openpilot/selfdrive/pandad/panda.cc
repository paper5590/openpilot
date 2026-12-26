#include "selfdrive/pandad/panda.h"

#include <unistd.h>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <vector>

#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"
#include "common/util.h"

const bool PANDAD_MAXOUT = getenv("PANDAD_MAXOUT") != nullptr;

Panda::Panda(std::string serial, uint32_t bus_offset) : bus_offset(bus_offset) {
  // try SPI first, then USB: with no serial given, the internal panda is the one we want
#ifndef __APPLE__
  try {
    handle = std::make_unique<PandaSpiHandle>(serial);
    LOGW("connected to %s over SPI", serial.c_str());
  } catch (std::exception &e) {
    handle = std::make_unique<PandaUsbHandle>(serial);
    LOGW("connected to %s over USB", serial.c_str());
  }
#else
  handle = std::make_unique<PandaUsbHandle>(serial);
  LOGW("connected to %s over USB", serial.c_str());
#endif

  hw_type = get_hw_type();

  // v1.0 firmware answers the packet versions with two uint32 hashes, older firmware with three bytes
  uint8_t versions[8] = {};
  legacy_abi = handle->control_read(0xdd, 0, 0, versions, sizeof(versions)) == 3;

  // a real panda always has a firmware signature
  auto fw_sig = get_firmware_version();
  emulated = fw_sig && std::all_of(fw_sig->begin(), fw_sig->end(), [](uint8_t b) { return b == 0; });
  if (legacy_abi || emulated) {
    LOGW("panda %s: legacy health packet %d, emulated %d", hw_serial().c_str(), legacy_abi, emulated);
  }

  can_reset_communications();

  if (emulated) {
    start_flexray_recorder();
  }
}

Panda::~Panda() {
  flexray_exit = true;
  if (flexray_thread.joinable()) {
    flexray_thread.join();
  }
}

bool Panda::connected() {
  return handle->connected;
}

std::string Panda::hw_serial() {
  return handle->hw_serial;
}

// the internal panda (SPI) first, so it gets buses 0-2, then the USB pandas
std::vector<std::string> Panda::list(bool usb_only) {
  std::vector<std::string> serials;

#ifndef __APPLE__
  if (!usb_only) {
    serials = PandaSpiHandle::list();
  }
#endif

  for (const auto &s : PandaUsbHandle::list()) {
    if (std::find(serials.begin(), serials.end(), s) == serials.end()) {
      serials.push_back(s);
    }
  }

  return serials;
}

void Panda::set_safety_model(cereal::CarParams::SafetyModel safety_model, uint16_t safety_param) {
  if (emulated) return;
  handle->control_write(0xdc, (uint16_t)safety_model, safety_param);
}

void Panda::set_alternative_experience(uint16_t alternative_experience) {
  if (emulated) return;
  handle->control_write(0xdf, alternative_experience, 0);
}

std::string Panda::serial_read(int port_number) {
  std::string ret;
  if (emulated) return ret;
  char buffer[USBPACKET_MAX_SIZE] = {};

  while (true) {
    // pre-v1.0 firmware reads its debug log with 0xe0
    int bytes_read = handle->control_read(legacy_abi ? 0xe0 : 0xb6, port_number, 0, (unsigned char *)buffer, USBPACKET_MAX_SIZE);
    if (bytes_read <= 0) {
      break;
    }
    ret.append(buffer, bytes_read);
  }

  return ret;
}


cereal::PandaState::PandaType Panda::get_hw_type() {
  unsigned char hw_query[1] = {0};

  handle->control_read(0xc1, 0, 0, hw_query, 1);
  return (cereal::PandaState::PandaType)(hw_query[0]);
}

void Panda::set_fan_speed(uint16_t fan_speed) {
  handle->control_write(0xb1, fan_speed, 0);
}

uint16_t Panda::get_fan_speed() {
  uint16_t fan_speed_rpm = 0;
  handle->control_read(0xb2, 0, 0, (unsigned char*)&fan_speed_rpm, sizeof(fan_speed_rpm));
  return fan_speed_rpm;
}

void Panda::set_ir_pwr(uint16_t ir_pwr) {
  handle->control_write(0xb0, ir_pwr, 0);
}

std::optional<health_t> Panda::get_state() {
  health_t health {0};
  if (emulated) {
    // not its own: a pico-flexray always reports the ignition on, which would keep the device onroad, and ALL_OUTPUT
    health.safety_mode_pkt = (uint8_t)cereal::CarParams::SafetyModel::NO_OUTPUT;
    return health;
  }
  if (legacy_abi) {
    health_legacy_t legacy {0};
    int err = handle->control_read(0xd2, 0, 0, (unsigned char*)&legacy, sizeof(legacy));
    if (err < 0) {
      return std::nullopt;
    }

    health.uptime_pkt = legacy.uptime_pkt;
    health.voltage_pkt = (uint16_t)std::min(legacy.voltage_pkt, (uint32_t)UINT16_MAX);
    health.current_pkt = (uint16_t)std::min(legacy.current_pkt, (uint32_t)UINT16_MAX);
    health.safety_tx_blocked_pkt = legacy.safety_tx_blocked_pkt;
    health.safety_rx_invalid_pkt = legacy.safety_rx_invalid_pkt;
    health.tx_buffer_overflow_pkt = legacy.tx_buffer_overflow_pkt;
    health.rx_buffer_overflow_pkt = legacy.rx_buffer_overflow_pkt;
    health.faults_pkt = legacy.faults_pkt;
    health.flags_pkt = (legacy.ignition_line_pkt ? HEALTH_FLAG_IGNITION_LINE : 0U) |
                       (legacy.ignition_can_pkt ? HEALTH_FLAG_IGNITION_CAN : 0U) |
                       (legacy.controls_allowed_pkt ? HEALTH_FLAG_CONTROLS_ALLOWED : 0U) |
                       (legacy.power_save_enabled_pkt ? HEALTH_FLAG_POWER_SAVE_ENABLED : 0U) |
                       (legacy.heartbeat_lost_pkt ? HEALTH_FLAG_HEARTBEAT_LOST : 0U) |
                       (legacy.safety_rx_checks_invalid_pkt ? HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID : 0U) |
                       (legacy.som_reset_triggered ? HEALTH_FLAG_SOM_RESET_TRIGGERED : 0U);
    health.car_harness_status_pkt = legacy.car_harness_status_pkt;
    health.safety_mode_pkt = legacy.safety_mode_pkt;
    health.safety_param_pkt = legacy.safety_param_pkt;
    health.fault_status_pkt = legacy.fault_status_pkt;
    health.alternative_experience_pkt = legacy.alternative_experience_pkt;
    health.interrupt_load_pkt = (uint8_t)std::clamp(std::lround(legacy.interrupt_load_pkt * 255.0f), 0L, 255L);
    health.fan_power = legacy.fan_power;
    health.spi_error_count_pkt = legacy.spi_error_count_pkt;
    health.sbu1_voltage_mV = legacy.sbu1_voltage_mV;
    health.sbu2_voltage_mV = legacy.sbu2_voltage_mV;
    return health;
  }

  int err = handle->control_read(0xd2, 0, 0, (unsigned char*)&health, sizeof(health));
  return err >= 0 ? std::make_optional(health) : std::nullopt;
}

std::optional<can_health_t> Panda::get_can_state(uint16_t can_number) {
  can_health_t can_health {0};
  if (emulated) return can_health;
  int err = handle->control_read(0xc2, can_number, 0, (unsigned char*)&can_health, sizeof(can_health));
  return err >= 0 ? std::make_optional(can_health) : std::nullopt;
}

void Panda::set_loopback(bool loopback) {
  handle->control_write(0xe5, loopback, 0);
}

std::optional<std::vector<uint8_t>> Panda::get_firmware_version() {
  std::vector<uint8_t> fw_sig_buf(128);
  int read_1 = handle->control_read(0xd3, 0, 0, &fw_sig_buf[0], 64);
  int read_2 = handle->control_read(0xd4, 0, 0, &fw_sig_buf[64], 64);
  return ((read_1 == 64) && (read_2 == 64)) ? std::make_optional(fw_sig_buf) : std::nullopt;
}


bool Panda::up_to_date() {
  // there's no panda firmware to update on a panda-compatible device
  if (emulated) {
    return true;
  }
  if (auto fw_sig = get_firmware_version()) {
    for (auto fn : { "panda.bin.signed", "panda_h7.bin.signed" }) {
      auto content = util::read_file(std::string("../../../panda/board/obj/") + fn);
      if (content.size() >= fw_sig->size() &&
          memcmp(content.data() + content.size() - fw_sig->size(), fw_sig->data(), fw_sig->size()) == 0) {
        return true;
      }
    }
  }
  return false;
}

void Panda::set_power_saving(bool power_saving) {
  if (emulated) return;
  handle->control_write(0xe7, power_saving, 0);
}


void Panda::send_heartbeat(bool engaged) {
  if (emulated) return;
  handle->control_write(0xf3, engaged, 0);
}


void Panda::set_can_fd_auto(uint16_t bus, bool enabled) {
  if (emulated) return;
  handle->control_write(0xe8, bus, enabled);
}

void Panda::set_can_data_speed(uint16_t bus, uint16_t speed_kbps) {
  handle->control_write(0xf9, bus, speed_kbps * 10);
}

void Panda::set_obd_can_mode(bool enabled) {
  handle->control_write(0xdb, enabled, 0);
}


static uint8_t len_to_dlc(uint8_t len) {
  if (len <= 8) {
    return len;
  }
  if (len <= 24) {
    return 8 + ((len - 8) / 4) + ((len % 4) ? 1 : 0);
  } else {
    return 11 + (len / 16) + ((len % 16) ? 1 : 0);
  }
}

void Panda::pack_can_buffer(const capnp::List<cereal::CanData>::Reader &can_data_list,
                            std::function<void(uint8_t *, size_t)> write_func) {
  int32_t pos = 0;
  uint8_t send_buf[2 * USB_TX_SOFT_LIMIT];

  for (const auto &cmsg : can_data_list) {
    // check if the message is intended for this panda
    uint8_t bus = cmsg.getSrc();
    if (bus < bus_offset || bus >= (bus_offset + PANDA_BUS_OFFSET)) {
      continue;
    }
    auto can_data = cmsg.getDat();
    uint8_t data_len_code = len_to_dlc(can_data.size());
    assert(can_data.size() <= 64);
    assert(can_data.size() == dlc_to_len[data_len_code]);

    can_header header = {};
    header.addr = cmsg.getAddress();
    header.extended = (cmsg.getAddress() >= 0x800) ? 1 : 0;
    header.data_len_code = data_len_code;
    header.bus = bus - bus_offset;
    header.checksum = 0;

    memcpy(&send_buf[pos], (uint8_t *)&header, sizeof(can_header));
    memcpy(&send_buf[pos + sizeof(can_header)], (uint8_t *)can_data.begin(), can_data.size());
    uint32_t msg_size = sizeof(can_header) + can_data.size();

    // set checksum
    ((can_header *) &send_buf[pos])->checksum = calculate_checksum(&send_buf[pos], msg_size);

    pos += msg_size;

    if (pos >= USB_TX_SOFT_LIMIT) {
      write_func(send_buf, pos);
      pos = 0;
    }
  }

  // send remaining packets
  if (pos > 0) write_func(send_buf, pos);
}

void Panda::can_send(const capnp::List<cereal::CanData>::Reader &can_data_list) {
  if (emulated) return;
  pack_can_buffer(can_data_list, [=](uint8_t* data, size_t size) {
    handle->bulk_write(3, data, size);
  });
}

void Panda::start_flexray_recorder() {
  emulated = true;
  flexray_thread = std::thread(&Panda::flexray_recorder_thread, this);
}

void Panda::flexray_recorder_thread() {
  util::set_thread_name("pandad_flexray");

  constexpr unsigned int TIMEOUT_MS = 100;
  constexpr size_t MAX_FRAMES = 20000;  // about 2 s, if nobody calls can_receive
  std::vector<uint8_t> buffer(RECV_SIZE + 512);  // a read, and an incomplete record from the previous one
  uint32_t size = 0;
  std::vector<can_frame> frames;

  while (!flexray_exit && handle->connected) {
    int recv = handle->bulk_read(0x81, &buffer[size], RECV_SIZE, TIMEOUT_MS);
    if (recv <= 0) {
      util::sleep_for(1);  // don't spin on errors
      continue;
    }

    size += recv;
    frames.clear();
    const uint32_t skipped = unpack_flexray_buffer(buffer.data(), size, bus_offset, frames);
    if (skipped > 0) {
      LOGW("FlexRay recorder: skipped %u bytes", skipped);
    }

    std::lock_guard lk(flexray_lock);
    if (flexray_frames.size() + frames.size() > MAX_FRAMES) {
      LOGE("FlexRay recorder: dropped %zu frames", flexray_frames.size());
      flexray_frames.clear();
    }
    std::move(frames.begin(), frames.end(), std::back_inserter(flexray_frames));
  }

  if (!flexray_exit) {
    LOGE("FlexRay recorder: lost connection");
  }
}

uint32_t unpack_flexray_buffer(uint8_t *data, uint32_t &size, uint32_t bus_offset, std::vector<can_frame> &out_vec) {
  // record: [u16 length of the rest][source][5 byte frame header][payload][3 byte frame CRC]
  constexpr uint32_t HEAD_SIZE = 2 + 1 + 5;
  constexpr uint32_t CRC_SIZE = 3;
  uint32_t pos = 0, skipped = 0;

  while (size - pos >= HEAD_SIZE) {
    const uint8_t *r = &data[pos];
    const uint8_t source = r[2];
    const uint8_t *header = &r[3];
    const uint32_t payload_len = header[2] & 0xFEU;  // in 16-bit words, from bit 1
    const uint32_t record_size = HEAD_SIZE + payload_len + CRC_SIZE;
    if (source == 0 || (uint32_t)(r[0] | (r[1] << 8)) + 2 != record_size) {
      // not the start of a record
      pos++;
      skipped++;
      continue;
    }
    if (size - pos < record_size) {
      break;
    }

    const bool null_frame = (header[0] & 0x20U) == 0;
    if (!null_frame) {
      can_frame &frame = out_vec.emplace_back();
      frame.address = ((header[0] & 0x07) << 8) | header[1];
      frame.src = bus_offset + (source < PANDA_BUS_OFFSET ? source : 0);
      frame.dat.reserve(1 + payload_len);
      frame.dat.push_back((char)(header[4] & 0x3FU));
      frame.dat.append((const char *)&r[HEAD_SIZE], payload_len);
    }
    pos += record_size;
  }

  memmove(data, &data[pos], size - pos);
  size -= pos;
  return skipped;
}

bool Panda::can_receive(std::vector<can_frame>& out_vec) {
  if (emulated) {
    std::lock_guard lk(flexray_lock);
    std::move(flexray_frames.begin(), flexray_frames.end(), std::back_inserter(out_vec));
    flexray_frames.clear();
    return true;
  }

  // Check if enough space left in buffer to store RECV_SIZE data
  assert(receive_buffer_size + RECV_SIZE <= sizeof(receive_buffer));

  int recv = handle->bulk_read(0x81, &receive_buffer[receive_buffer_size], RECV_SIZE);

  if (PANDAD_MAXOUT) {
    static uint8_t junk[RECV_SIZE];
    handle->bulk_read(0xab, junk, RECV_SIZE - recv);
  }

  bool ret = true;
  if (recv > 0) {
    receive_buffer_size += recv;
    ret = unpack_can_buffer(receive_buffer, receive_buffer_size, out_vec);
  }
  return ret;
}

void Panda::can_reset_communications() {
  handle->control_write(0xc0, 0, 0);
}

bool Panda::unpack_can_buffer(uint8_t *data, uint32_t &size, std::vector<can_frame> &out_vec) {
  int pos = 0;

  while (pos <= size - sizeof(can_header)) {
    can_header header;
    memcpy(&header, &data[pos], sizeof(can_header));

    const uint8_t data_len = dlc_to_len[header.data_len_code];
    if (pos + sizeof(can_header) + data_len > size) {
      // we don't have all the data for this message yet
      break;
    }

    if (calculate_checksum(&data[pos], sizeof(can_header) + data_len) != 0) {
      LOGE("Panda CAN checksum failed");
      size = 0;
      can_reset_communications();
      return false;
    }

    can_frame &canData = out_vec.emplace_back();
    canData.address = header.addr;
    canData.src = header.bus + bus_offset;
    if (header.rejected) {
      canData.src += CAN_REJECTED_BUS_OFFSET;
    }
    if (header.returned) {
      canData.src += CAN_RETURNED_BUS_OFFSET;
    }

    canData.dat.assign((char *)&data[pos + sizeof(can_header)], data_len);

    pos += sizeof(can_header) + data_len;
  }

  // move the overflowing data to the beginning of the buffer for the next round
  memmove(data, &data[pos], size - pos);
  size -= pos;

  return true;
}

uint8_t Panda::calculate_checksum(uint8_t *data, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= data[i];
  }
  return checksum;
}
