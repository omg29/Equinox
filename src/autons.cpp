#include "autons.hpp"
#include "macros.hpp"
#include "robot.hpp"

using namespace equinox;

void testAuton() {
    bot.setPose(0, 0, 0);
    bot.driveTo(0, 24).slowAt(8_in, 45).after(10_in, [] { lift.moveTo("alliance"); });
    bot.turnTo(90);
    bot.driveTo(0, 0, {.reverse = true});
    bot.wait();
}

void doNothing() {}
