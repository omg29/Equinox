#include "macros.hpp"

equinox::Sequence score;

namespace {
equinox::onStart setup([] {
    score.step([] { lift.moveTo(0); })
        .until([] { return lift.isDone(); })
        .step([] { claw.open(); });
    score.bind(pros::E_CONTROLLER_DIGITAL_Y);
});
} // namespace
