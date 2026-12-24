#include "toggles.hpp"

namespace {
echo::onStart setup([] {
    toggleArm.name = "toggle";
    toggleArm.zero();
    echo::onPress(pros::E_CONTROLLER_DIGITAL_R2, [] { toggleArm.flip(); });
});
} // namespace
