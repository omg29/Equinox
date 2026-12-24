#include "main.h"
#include "echo/chassis/chassis.hpp"

// Only the chassis, used the way LemLib is: no Bot, no shared task, no dashboard, no logging.

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::MotorGroup leftMotors({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({4, 5, 6}, pros::MotorGearset::blue);
pros::Imu imu(7);

echo::Drivetrain drivetrain(&leftMotors, &rightMotors, 12, echo::Omniwheel::NEW_325, 450, 2);
echo::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &imu);
echo::ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 20);
echo::ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);
echo::Chassis chassis(drivetrain, linearController, angularController, sensors);

void initialize() { chassis.calibrate(); }

void disabled() {}

void competition_initialize() {}

void autonomous() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 2000);
    chassis.turnToHeading(90, 1000);
    chassis.waitUntilDone();
}

void opcontrol() {
    while (true) {
        chassis.arcade(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                       controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        pros::delay(10);
    }
}
