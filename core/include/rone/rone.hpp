#ifndef RONE_RONE_HPP
#define RONE_RONE_HPP
#include "rone.h"
#include <array>
namespace rone {
using ModuleConfig = rone_module_config;
using ModuleState = rone_module_state;
using Target = rone_target;
using Limits = rone_limits;
using CanFrame = rone_can_frame;
/* Thin, exception-free C++ facade. The embedded callback context owns the CAN device. */
class Controller {
    rone_controller core_{};

  public:
    int configure(const ModuleConfig *modules, std::size_t count, const Limits &limits,
                  rone_send_fn send, void *user) {
        return rone_controller_init(&core_, modules, count, &limits, send, user);
    }
    int ingest(const CanFrame &frame) {
        return rone_controller_ingest(&core_, &frame);
    }
    int start(double now) {
        return rone_controller_start(&core_, now);
    }
    int stop() {
        return rone_controller_stop(&core_);
    }
    int command(double vx, double vy, double wz, double now) {
        return rone_controller_command(&core_, vx, vy, wz, now);
    }
    int commandTargets(const Target *targets, std::size_t count, double now) {
        return rone_controller_command_targets(&core_, targets, count, now);
    }
    int confirmReference(std::size_t module, double angle) {
        return rone_controller_confirm_reference(&core_, module, angle);
    }
    int tick(double now) {
        return rone_controller_tick(&core_, now);
    }
    rone_run_state state() const {
        return core_.state;
    }
    int fault() const {
        return core_.fault;
    }
    const rone_controller &snapshot() const {
        return core_;
    }
};
template <std::size_t N>
int solve(const std::array<ModuleConfig, N> &modules, const std::array<ModuleState, N> &states,
          const std::array<Target, N> &previous, double vx, double vy, double wz, double dt,
          const Limits &limits, std::array<Target, N> &targets) {
    static_assert(N <= RONE_MAX_MODULES, "too many modules");
    return rone_solve(modules.data(), N, states.data(), previous.data(), vx, vy, wz, dt, &limits,
                      targets.data());
}
} // namespace rone
#endif
