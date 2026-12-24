#include "macros.hpp"

echo::Sequence score;

void scorePin() {
    // TODO: paste your scorePin body here
    echo::logEvent("scorePin is empty");
}

namespace {
echo::onStart setup([] {
    score.step([] { lift.moveTo(0); })
        .until([] { return lift.isDone(); })
        .step([] { claw.open(); });
    score.bind(pros::E_CONTROLLER_DIGITAL_Y);
});
} // namespace
