#include "subsystems.hpp"

// What the robot looks like in the 3D replay (tools/log_viewer.html). Every number here is a guess: open a run, fix them
// in the Robot tab, then press Copy C++
namespace {
echo::onStart setup([] {
    echo::robotModel()
        .body(14, 15, 9) // width, length, height
        .slide(lift, {.y = -3, .z = 8, .length = 24, .width = 8, .angle = 90, .scale = 0.03})
        .claw(claw, {.y = -1, .z = 9, .length = 6, .width = 5, .on = "lift"})
        .arm(toggleArm, {.x = 6, .y = 4, .z = 10, .length = 7})
        .arm(doinker, {.x = -8, .y = 4, .z = 5, .length = 8, .angle = 90, .scale = -90});
});
} // namespace
