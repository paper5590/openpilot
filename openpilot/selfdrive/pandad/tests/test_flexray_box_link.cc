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
}

int main() {
  return run_native_test(test_flexray_box_link);
}
