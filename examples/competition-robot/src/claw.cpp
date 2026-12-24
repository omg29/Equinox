#include "claw.hpp"

namespace {
echo::onStart setup([] {
    claw.name = "claw";
    claw.autoClamp(clawDistance);
    echo::onPress(pros::E_CONTROLLER_DIGITAL_R1, [] { claw.toggle(); });
});
} // namespace
