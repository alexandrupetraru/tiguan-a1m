// pandad with a simulated panda that loses power. The panda then no longer knows that our messages have to leave
// as CAN FD, and pandad has to tell it again before it can send any of them.
#include <algorithm>
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "common/tests/native_test.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "selfdrive/pandad/pandad.h"

using SafetyModel = cereal::CarParams::SafetyModel;

// from pandad.cc
Panda *connect(std::string serial);
std::optional<bool> send_panda_states(PubMaster *pm, Panda *panda, bool is_onroad, bool spoofing_started);

// what pandad sets in the firmware, with the values after power-up
struct Firmware {
  uint32_t uptime = 0;
  SafetyModel safety_model = SafetyModel::SILENT;
  std::array<bool, PANDA_CAN_CNT> canfd_auto = {};

  bool sends_can_fd() const {
    return std::all_of(canfd_auto.begin(), canfd_auto.end(), [](bool enabled) { return enabled; });
  }
};
static Firmware firmware;

// takes the place of panda.cc and spi.cc
PandaSpiHandle::~PandaSpiHandle() {}
Panda::Panda(std::string serial) {}
std::vector<std::string> Panda::list() { return {}; }
bool Panda::up_to_date() { return true; }
void Panda::set_loopback(bool loopback) {}
void Panda::set_alternative_experience(uint16_t alternative_experience) {}
void Panda::set_fan_speed(uint16_t fan_speed) {}
uint16_t Panda::get_fan_speed() { return 0; }
void Panda::set_ir_pwr(uint16_t ir_pwr) {}
void Panda::set_power_saving(bool power_saving) {}
void Panda::send_heartbeat(bool engaged) {}
void Panda::can_send(const capnp::List<cereal::CanData>::Reader &can_data_list) {}
bool Panda::can_receive(std::vector<can_frame> &out_vec) { return true; }
std::string Panda::serial_read(int port_number) { return ""; }
std::optional<can_health_t> Panda::get_can_state(uint16_t can_number) { return can_health_t{}; }

void Panda::set_can_fd_auto(uint16_t bus, bool enabled) {
  firmware.canfd_auto.at(bus) = enabled;
}

void Panda::set_safety_model(SafetyModel safety_model, uint16_t safety_param) {
  CHECK(firmware.sends_can_fd());  // before any mode that can send
  firmware.safety_model = safety_model;
}

std::optional<health_t> Panda::get_state() {
  health_t health = {};
  health.uptime_pkt = firmware.uptime;
  health.flags_pkt = HEALTH_FLAG_IGNITION_CAN;
  health.safety_mode_pkt = (uint8_t)firmware.safety_model;
  return health;
}

void test_panda_restart() {
  PubMaster pm({"pandaStates"});
  std::unique_ptr<Panda> panda(connect(""));
  CHECK(firmware.sends_can_fd());

  auto drive = [&](uint32_t uptime) {
    firmware.uptime = uptime;
    firmware.safety_model = SafetyModel::VOLKSWAGEN_MQB_EVO;
    send_panda_states(&pm, panda.get(), true, false);
    CHECK(firmware.safety_model == SafetyModel::VOLKSWAGEN_MQB_EVO);
  };

  // loses power during a drive and comes back silent
  drive(100);
  firmware = {};
  send_panda_states(&pm, panda.get(), true, false);
  CHECK(firmware.sends_can_fd());
  CHECK(firmware.safety_model == SafetyModel::NO_OUTPUT);

  // again so soon that the uptime alone doesn't show it
  firmware = {};
  send_panda_states(&pm, panda.get(), true, false);
  CHECK(firmware.sends_can_fd());

  // while pandad was setting a mode, so that it's not silent any more
  drive(100);
  firmware = {};
  firmware.uptime = 1;
  firmware.safety_model = SafetyModel::ELM327;
  send_panda_states(&pm, panda.get(), true, false);
  CHECK(firmware.sends_can_fd());
  CHECK(firmware.safety_model == SafetyModel::ELM327);
}

int main() {
  return run_native_test(test_panda_restart);
}
