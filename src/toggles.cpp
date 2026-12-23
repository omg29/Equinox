#include "toggles.hpp"

namespace {
equinox::onStart setup([] {
    toggleArm.name = "toggle";
    toggleArm.zero();
    equinox::onPress(pros::E_CONTROLLER_DIGITAL_R2, [] { toggleArm.flip(); });
});
} // namespace
