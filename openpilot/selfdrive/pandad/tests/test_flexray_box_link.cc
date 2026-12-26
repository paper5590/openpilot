#include <array>
#include <memory>
#include <utility>
#include <vector>

#include "common/tests/native_test.h"
#include "selfdrive/pandad/flexray_box_link.h"

using SafetyModel = cereal::CarParams::SafetyModel;
using Write = std::array<uint16_t, 3>;

struct FakeHandle : public PandaCommsHandle {
  FakeHandle(std::vector<Write> &writes, bool &canfd_enabled, bool &fail) : writes(writes), canfd_enabled(canfd_enabled), fail(fail) {}
  int control_write(uint8_t request, uint16_t param1, uint16_t param2, unsigned int) override {
    writes.push_back({request, param1, param2});
    return 0;
  }
  int control_read(uint8_t request, uint16_t param1, uint16_t, unsigned char *data, uint16_t length, unsigned int) override {
    CHECK(request == 0xc2 && param1 == 1 && length == sizeof(can_health_t));
    ((can_health_t *)data)->canfd_enabled = canfd_enabled;
    return fail ? -1 : length;
  }
  int bulk_write(unsigned char, unsigned char *, int, unsigned int) override { return 0; }
  int bulk_read(unsigned char, unsigned char *, int, unsigned int) override { return 0; }
  void cleanup() override {}

  std::vector<Write> &writes;
  bool &canfd_enabled, &fail;
};

struct FakePanda : public Panda {
  FakePanda(std::unique_ptr<PandaCommsHandle> handle) : Panda(0U, std::move(handle)) {}
};

void test_flexray_box_link() {
  // CMA and SPA with the box, and nothing else
  CHECK(uses_flexray_box(SafetyModel::VOLVO, 2U));
  CHECK(uses_flexray_box(SafetyModel::VOLVO, 3U));
  CHECK(!uses_flexray_box(SafetyModel::VOLVO, 0U));
  CHECK(!uses_flexray_box(SafetyModel::VOLVO, 1U));
  CHECK(!uses_flexray_box(SafetyModel::TOYOTA, 2U));
  CHECK(!uses_flexray_box(SafetyModel::NO_OUTPUT, 2U));

  std::vector<Write> writes;
  bool canfd_enabled = false, fail = false;
  FakePanda panda(std::make_unique<FakeHandle>(writes, canfd_enabled, fail));

  // the OBD pins, then CAN-FD at 2 Mbit/s (in the panda's 100 bit/s)
  const std::vector<Write> setup = {{0xdb, 1, 0}, {0xf9, 1, 20000}};
  update_flexray_box_link(&panda);
  CHECK(writes == setup);

  // left alone while it is set up
  canfd_enabled = true;
  update_flexray_box_link(&panda);
  CHECK(writes == setup);

  // the panda went back to its defaults, e.g. after a harness orientation change
  writes.clear();
  canfd_enabled = false;
  update_flexray_box_link(&panda);
  CHECK(writes == setup);

  // state unknown
  writes.clear();
  fail = true;
  update_flexray_box_link(&panda);
  CHECK(writes.empty());

  // after the box switched to 5 Mbit/s, a panda reset gets 5 Mbit/s back, not the default
  writes.clear();
  fail = false;
  update_flexray_box_link(&panda, 5000U);
  CHECK((writes == std::vector<Write>{{0xdb, 1, 0}, {0xf9, 1, 50000}}));
}

void test_flexray_box_copy() {
  auto id = [](long tag, long source, long frame_id, long cycle) { return (tag << 19) | (source << 17) | (frame_id << 6) | cycle; };
  const std::string payload(32, 'x');
  FlexrayBoxCopy copy;

  // the same as over USB: address = frame ID, data = cycle + payload, on the bus of the side it was received on
  std::vector<can_frame> frames = {
    {0x58, "a", 0}, {id(1, 1, 28, 5), payload, 1}, {id(1, 0, 20, 63), payload, 1}, {id(1, 3, 14, 0), payload, 1},
    {id(1, 2, 28, 5), payload, 1},                                      // injected by the box
    {id(1, 1, 28, 5), payload, 0}, {id(1, 1, 28, 5), payload, 129},     // not received on the box's bus
    {0x1FFFF000, "heartbeat", 1}, {0x7ff, "b", 1}, {id(1, 1, 0, 5), payload, 1},
  };
  const size_t n = frames.size();
  copy.update(frames);
  CHECK(frames.size() == n + 3);
  CHECK(frames[1].address == id(1, 1, 28, 5) && frames[1].src == 1);  // the originals stay
  CHECK(frames[n].address == 28 && frames[n].src == 5 && frames[n].dat == std::string(1, 5) + payload);
  CHECK(frames[n + 1].address == 20 && frames[n + 1].src == 6 && frames[n + 1].dat[0] == 63);
  CHECK(frames[n + 2].address == 14 && frames[n + 2].src == 7);

  // long frames come in segments, possibly spread over two updates
  auto segment = [&](int index, int count, char c, long cycle = 9) {
    return can_frame{id(2, 1, 300, cycle), std::string(1, (char)(index << 4 | count)) + std::string(63, c), 1};
  };
  frames = {segment(0, 3, 'a'), segment(1, 3, 'b')};
  copy.update(frames);
  CHECK(frames.size() == 2);
  frames = {{0x58, "a", 0}, segment(2, 3, 'c')};
  copy.update(frames);
  CHECK(frames.size() == 3);
  CHECK(frames[2].address == 300 && frames[2].src == 5);
  CHECK(frames[2].dat == std::string(1, 9) + std::string(63, 'a') + std::string(63, 'b') + std::string(63, 'c'));

  // a lost segment drops the whole frame, and only that one
  frames = {segment(0, 3, 'a'), segment(2, 3, 'c'), segment(1, 2, 'x'), segment(0, 2, 'd'), segment(1, 2, 'e', 10),
            segment(0, 0, 'z'), {id(2, 1, 300, 9), "", 1}, segment(0, 2, 'f'), segment(1, 2, 'g')};
  const size_t m = frames.size();
  copy.update(frames);
  CHECK(frames.size() == m + 1);
  CHECK(frames[m].dat == std::string(1, 9) + std::string(63, 'f') + std::string(63, 'g'));

  // never more than the 255 bytes a message can have elsewhere
  frames.clear();
  for (int i = 0; i < 5; i++) frames.push_back(segment(i, 5, 'a'));
  copy.update(frames);
  CHECK(frames.size() == 6 && frames[5].dat.size() == 255);
}

int main() {
  return run_native_test([] {
    test_flexray_box_link();
    test_flexray_box_copy();
  });
}
