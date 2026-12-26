#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "common/tests/native_test.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "selfdrive/pandad/panda.h"

// a record as the box's firmware sends it: [u16 length][source][5 byte header][payload][3 byte CRC]
std::string record(uint8_t source, uint16_t frame_id, uint8_t cycle, const std::string &payload, bool null_frame = false) {
  const uint16_t len = 1 + 5 + payload.size() + 3;
  std::string r;
  for (int b : {len & 0xFF, len >> 8, (int)source, (null_frame ? 0x00 : 0x20) | (frame_id >> 8), frame_id & 0xFF,
                (int)payload.size() | 1, 0xA5, 0xC0 | cycle}) {
    r.push_back((char)b);
  }
  return r + payload + "crc";
}

std::vector<can_frame> unpack(const std::string &stream, size_t chunk = SIZE_MAX, uint32_t *left = nullptr, uint32_t *skipped = nullptr) {
  std::vector<can_frame> frames;
  std::vector<uint8_t> buf(stream.size() + 1);
  uint32_t size = 0, total_skipped = 0;
  for (size_t pos = 0; pos < stream.size(); pos += std::min(chunk, stream.size() - pos)) {
    const size_t n = std::min(chunk, stream.size() - pos);
    memcpy(&buf[size], &stream[pos], n);
    size += n;
    total_skipped += unpack_flexray_buffer(buf.data(), size, 4, frames);
  }
  if (left) *left = size;
  if (skipped) *skipped = total_skipped;
  return frames;
}

void check_frame(const can_frame &f, long bus, long frame_id, uint8_t cycle, const std::string &payload) {
  CHECK(f.src == bus);
  CHECK(f.address == frame_id);
  CHECK(f.dat == std::string(1, (char)cycle) + payload);
}

void test_unpack() {
  const std::string p32(32, '\x11'), p254(254, '\xff');
  const std::string stream = record(1, 28, 0, p32) + record(2, 2047, 63, p254) + record(1, 14, 4, p32, true) + record(2, 20, 5, "");

  for (size_t chunk : {(size_t)1, (size_t)7, (size_t)64, SIZE_MAX}) {
    uint32_t left, skipped;
    auto frames = unpack(stream, chunk, &left, &skipped);
    CHECK(frames.size() == 3);  // no null frame, it has no data
    check_frame(frames[0], 5, 28, 0, p32);
    check_frame(frames[1], 6, 2047, 63, p254);
    check_frame(frames[2], 6, 20, 5, "");
    CHECK(left == 0 && skipped == 0);
  }

  // a source that isn't one side of the box
  CHECK(unpack(record(12, 28, 0, p32))[0].src == 4);

  // joining mid record, and garbage between records: carries on at the next one
  for (const std::string &garbage : {record(1, 28, 0, p32).substr(9), std::string(50, '\0'), std::string(50, '\xff')}) {
    uint32_t skipped;
    auto frames = unpack(garbage + record(1, 28, 8, p32) + record(2, 14, 8, p32), 64, nullptr, &skipped);
    CHECK(frames.size() == 2);
    check_frame(frames[0], 5, 28, 8, p32);
    check_frame(frames[1], 6, 14, 8, p32);
    CHECK(skipped == garbage.size());
  }
}

struct FakeBox : public PandaCommsHandle {
  std::mutex lock;
  std::string stream;
  std::atomic<int> transfers = 0;

  int control_write(uint8_t, uint16_t, uint16_t, unsigned int) override { return ++transfers, 0; }
  int control_read(uint8_t, uint16_t, uint16_t, unsigned char *, uint16_t, unsigned int) override { return ++transfers, 0; }
  int bulk_write(unsigned char, unsigned char *, int, unsigned int) override { return ++transfers, 0; }
  int bulk_read(unsigned char endpoint, unsigned char *data, int length, unsigned int timeout) override {
    CHECK(endpoint == 0x81);
    CHECK(timeout > 0);  // 0 waits forever, and a quiet box sends nothing
    {
      std::lock_guard lk(lock);
      const int n = std::min((int)stream.size(), std::min(length, 50));  // short transfers
      if (n > 0) {
        memcpy(data, stream.data(), n);
        stream.erase(0, n);
        return n;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return 0;
  }
  void cleanup() override {}
};

struct BoxPanda : public Panda {
  BoxPanda(std::unique_ptr<PandaCommsHandle> handle) : Panda(PANDA_BUS_OFFSET, std::move(handle)) { start_flexray_recorder(); }
};

void test_recorder() {
  auto handle = std::make_unique<FakeBox>();
  FakeBox *box = handle.get();
  BoxPanda panda(std::move(handle));

  // a quiet box doesn't hold up the caller, which also runs the internal panda
  std::vector<can_frame> frames;
  auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 100; i++) CHECK(panda.can_receive(frames));
  CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(100));
  CHECK(frames.empty());

  // more than one transfer's worth between two calls: nothing lost, in order
  std::string stream;
  for (int i = 0; i < 1000; i++) stream += record(1 + i % 2, i, i % 64, std::string(32, (char)i));
  {
    std::lock_guard lk(box->lock);
    box->stream = stream;
  }
  for (int i = 0; i < 200 && frames.size() < 1000; i++) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(panda.can_receive(frames));
  }
  CHECK(frames.size() == 1000);
  for (int i = 0; i < 1000; i++) check_frame(frames[i], 5 + i % 2, i, i % 64, std::string(32, (char)i));

  // the box claims the ignition is on and its safety mode is ALL_OUTPUT, all the time. Neither may reach openpilot
  auto health = panda.get_state();
  CHECK(health && health->flags_pkt == 0);
  CHECK(health->safety_mode_pkt == (uint8_t)cereal::CarParams::SafetyModel::NO_OUTPUT);
  CHECK(panda.get_can_state(0));

  // listen only: nothing is ever sent to it
  MessageBuilder msg;
  auto can = msg.initEvent().initSendcan(1);
  uint8_t dat[8] = {};
  can[0].setAddress(28);
  can[0].setSrc(PANDA_BUS_OFFSET + 1);
  can[0].setDat(kj::arrayPtr(dat, sizeof(dat)));
  panda.can_send(can.asReader());
  panda.set_safety_model(cereal::CarParams::SafetyModel::VOLVO, 2U);
  panda.set_alternative_experience(1);
  panda.set_power_saving(true);
  panda.set_can_fd_auto(1, true);
  panda.send_heartbeat(true);
  panda.serial_read();
  CHECK(box->transfers == 0);
}

int main() {
  return run_native_test([] {
    test_unpack();
    test_recorder();
  });
}
