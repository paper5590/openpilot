#pragma once

#include <atomic>
#include <cstdint>
#include <ctime>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "openpilot/cereal/gen/cpp/car.capnp.h"
#include "openpilot/cereal/gen/cpp/log.capnp.h"
#include "panda/board/health.h"
#include "panda/board/can.h"
#include "selfdrive/pandad/panda_comms.h"

#define USB_TX_SOFT_LIMIT   (0x100U)
#define USBPACKET_MAX_SIZE  (0x40)

#define RECV_SIZE (0x4000U)

#define CAN_REJECTED_BUS_OFFSET   0xC0U
#define CAN_RETURNED_BUS_OFFSET 0x80U

#define PANDA_BUS_OFFSET 4

struct __attribute__((packed)) can_header {
  uint8_t reserved : 1;
  uint8_t bus : 3;
  uint8_t data_len_code : 4;
  uint8_t rejected : 1;
  uint8_t returned : 1;
  uint8_t extended : 1;
  uint32_t addr : 29;
  uint8_t checksum : 8;
};

// health packet of the panda firmware before the v1.0 health cleanup (HEALTH_PACKET_VERSION 17).
// Panda-compatible devices like the pico-flexray still speak it, see Panda::legacy_abi
struct __attribute__((packed)) health_legacy_t {
  uint32_t uptime_pkt;
  uint32_t voltage_pkt;
  uint32_t current_pkt;
  uint32_t safety_tx_blocked_pkt;
  uint32_t safety_rx_invalid_pkt;
  uint32_t tx_buffer_overflow_pkt;
  uint32_t rx_buffer_overflow_pkt;
  uint32_t faults_pkt;
  uint8_t ignition_line_pkt;
  uint8_t ignition_can_pkt;
  uint8_t controls_allowed_pkt;
  uint8_t car_harness_status_pkt;
  uint8_t safety_mode_pkt;
  uint16_t safety_param_pkt;
  uint8_t fault_status_pkt;
  uint8_t power_save_enabled_pkt;
  uint8_t heartbeat_lost_pkt;
  uint16_t alternative_experience_pkt;
  float interrupt_load_pkt;
  uint8_t fan_power;
  uint8_t safety_rx_checks_invalid_pkt;
  uint16_t spi_error_count_pkt;
  uint16_t sbu1_voltage_mV;
  uint16_t sbu2_voltage_mV;
  uint8_t som_reset_triggered;
};

struct can_frame {
  long address;
  std::string dat;
  long src;
};


// Unpacks the raw FlexRay stream of a pico-flexray, keeping an incomplete record at the start of data for the next call.
// A FlexRay frame becomes a can_frame with address = frame ID, src = bus_offset + side of the box (1 = ECU, 2 = vehicle)
// and dat = cycle count + payload, so up to 255 bytes. Null frames carry no data and are left out.
// Returns how many bytes it had to skip to find the next record.
uint32_t unpack_flexray_buffer(uint8_t *data, uint32_t &size, uint32_t bus_offset, std::vector<can_frame> &out_vec);

class Panda {
private:
  std::unique_ptr<PandaCommsHandle> handle;

  // see start_flexray_recorder
  std::thread flexray_thread;
  std::atomic<bool> flexray_exit = false;
  std::mutex flexray_lock;
  std::vector<can_frame> flexray_frames;
  void flexray_recorder_thread();

public:
  Panda(std::string serial="", uint32_t bus_offset=0);
  ~Panda();

  cereal::PandaState::PandaType hw_type = cereal::PandaState::PandaType::UNKNOWN;
  // CAN buses of this panda are bus_offset + 0..PANDA_BUS_OFFSET-1
  const uint32_t bus_offset;
  // firmware with the pre-v1.0 health packet: 0xdd answers 3 version bytes, not 8
  bool legacy_abi = false;
  // a panda-compatible device that isn't a panda (e.g. pico-flexray): no firmware signature, never flashed.
  // It is only listened to: its FlexRay frames are received, and nothing is sent to it
  bool emulated = false;

  bool connected();
  std::string hw_serial();

  // Static functions
  static std::vector<std::string> list(bool usb_only=false);

  // Panda functionality
  cereal::PandaState::PandaType get_hw_type();
  void set_safety_model(cereal::CarParams::SafetyModel safety_model, uint16_t safety_param=0U);
  void set_alternative_experience(uint16_t alternative_experience);
  std::string serial_read(int port_number = 0);
  void set_fan_speed(uint16_t fan_speed);
  uint16_t get_fan_speed();
  void set_ir_pwr(uint16_t ir_pwr);
  std::optional<health_t> get_state();
  std::optional<can_health_t> get_can_state(uint16_t can_number);
  void set_loopback(bool loopback);
  std::optional<std::vector<uint8_t>> get_firmware_version();
  bool up_to_date();
  void set_power_saving(bool power_saving);
  void send_heartbeat(bool engaged);
  void set_can_fd_auto(uint16_t bus, bool enabled);
  void set_can_data_speed(uint16_t bus, uint16_t speed_kbps);  // also enables CAN-FD
  void set_obd_can_mode(bool enabled);  // bus 1 on the OBD pins
  void can_send(const capnp::List<cereal::CanData>::Reader &can_data_list);
  bool can_receive(std::vector<can_frame>& out_vec);
  void can_reset_communications();

protected:
  // for unit tests
  uint8_t receive_buffer[RECV_SIZE + sizeof(can_header) + 64];
  uint32_t receive_buffer_size = 0;

  Panda(uint32_t bus_offset, std::unique_ptr<PandaCommsHandle> handle = nullptr) : handle(std::move(handle)), bus_offset(bus_offset) {}
  // The box only buffers about 45 ms, and sends nothing while FlexRay is quiet. So it has its own thread that always
  // has a read pending, instead of being read from the 100 Hz loop that also runs the internal panda.
  void start_flexray_recorder();
  void pack_can_buffer(const capnp::List<cereal::CanData>::Reader &can_data_list,
                         std::function<void(uint8_t *, size_t)> write_func);
  bool unpack_can_buffer(uint8_t *data, uint32_t &size, std::vector<can_frame> &out_vec);
  uint8_t calculate_checksum(uint8_t *data, uint32_t len);
};
