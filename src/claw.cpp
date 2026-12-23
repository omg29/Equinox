#include "claw.hpp"

namespace {
equinox::onStart setup([] {
    claw.name = "claw";
    claw.autoClamp(clawDistance);
    equinox::onPress(pros::E_CONTROLLER_DIGITAL_R1, [] { claw.toggle(); });
});
} // namespace
