#include "lift.hpp"

namespace {
// runs once at equinox::start()
equinox::onStart setup([] {
    lift.name = "lift";
    lift.zero(); // power on with the lift all the way down
    lift.addPreset("alliance", 450);
    lift.bind(pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2, 8);
    // don't lower past 200 while the claw is rotated
    lift.addInterlock([](float target) { return !clawRotate.isExtended() || target >= 200; });
});
} // namespace
