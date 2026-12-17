#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>

namespace {
std::atomic<bool> running{true};
std::atomic<unsigned long> samples{0};
void stop(int) { running.store(false); }
class StateMonitor {
 public:
  explicit StateMonitor(const std::string& topic)
      : subscriber_(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>(topic)) {
    subscriber_->InitChannel([](const void* raw) {
      const auto& state = *static_cast<const unitree_go::msg::dds_::SportModeState_*>(raw);
      const auto n = ++samples;
      if (n % 50 == 1) {
        std::cout << "A2 state sample=" << n << " mode=" << state.mode()
                  << " position=" << state.position()[0] << ',' << state.position()[1]
                  << ',' << state.position()[2] << " velocity=" << state.velocity()[0]
                  << ',' << state.velocity()[1] << ',' << state.velocity()[2] << std::endl;
      }
    }, 1);
  }
 private:
  unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::SportModeState_> subscriber_;
};
}
int main(int argc, char** argv) {
  if (argc != 2 || std::string(argv[1]).empty()) {
    std::cerr << "Usage: a2_state_monitor <network-interface>\n"; return 2;
  }
  std::signal(SIGINT, stop); std::signal(SIGTERM, stop);
  unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
  StateMonitor monitor("rt/lf/sportmodestate");
  while (running.load()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  std::cout << "Read-only monitor stopped. Samples=" << samples.load() << std::endl;
  return 0;
}
