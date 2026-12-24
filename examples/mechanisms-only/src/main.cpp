#include "main.h"
#include "echo/mechanism.hpp"

// Only the mechanisms. Keep using your own drive code or another library for the chassis.

echo::Lift lift({-8, 9}, 10, {.kP = 1.5, .kD = 4, .kG = 8, .minPos = 0, .maxPos = 700});
echo::Intake intake({11}, {.antijam = echo::Antijam {}});
echo::Piston clamp('A');

void initialize() {
    lift.name = "lift";
    lift.zero(); // power on with the lift all the way down
    lift.addPreset("score", 450);
    lift.bind(pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2, 8);
    intake.bind(pros::E_CONTROLLER_DIGITAL_R1, pros::E_CONTROLLER_DIGITAL_R2);
    clamp.bind(pros::E_CONTROLLER_DIGITAL_A, pros::E_CONTROLLER_PARTNER); // binds can use either controller
    echo::start(); // runs everything above. echo::init does this for you when you use Bot
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    lift.moveTo("score").timeout(1500).wait();
    clamp.extend();
    lift.moveTo(0);
}

void opcontrol() {
    while (true) pros::delay(10); // your drive code goes here
}
