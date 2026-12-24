#include "main.h"
#include "echo/api.hpp"

// A blank starter. Change every port and measurement to match your robot.
// Fuller projects are in the examples folder.

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// drivetrain: negative ports are reversed
pros::MotorGroup leftMotors({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({4, 5, 6}, pros::MotorGearset::blue);
echo::Drivetrain drivetrain(&leftMotors, &rightMotors,
                            12, // track width, inches
                            echo::Omniwheel::NEW_325, // wheel size
                            450, // wheel rpm
                            2); // horizontal drift

// odometry: add tracking wheels here if you have them
echo::Imu imu(7);
echo::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &imu);

// kP, kI, kD, anti windup, small error, small timeout, large error, large timeout, slew
echo::ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 20);
echo::ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);

echo::Chassis chassis(drivetrain, linearController, angularController, sensors);
echo::Bot bot(chassis, drivetrain);
echo::AutonSelector selector;

void exampleAuton() {
    bot.setPose(0, 0, 0);
    bot.moveToPoint(0, 24, 2000);
    bot.turnToHeading(90, 1000);
    bot.waitUntilDone();
}

void initialize() {
    echo::init(chassis, bot);
    selector.add("example", exampleAuton);
    selector.add("nothing", [] {});
    selector.start();
}

void disabled() {}

void competition_initialize() {}

void autonomous() { selector.run(); }

void opcontrol() {
    while (true) {
        bot.drive(controller);
        pros::delay(10);
    }
}
