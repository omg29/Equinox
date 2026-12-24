#include "main.h"
#include "autons.hpp"
#include "robot.hpp"
#include "subsystems.hpp"

using namespace echo;

// CHECK EVERY PORT AND MEASUREMENT BEFORE RUNNING

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// drivetrain
pros::MotorGroup leftMotors({-13, 1, -11}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({19, -18, 20}, pros::MotorGearset::blue);

// imu and odom pods (wheel size and offsets are placeholders, measure yours)
echo::Imu imu(17);
echo::Rotation horizontalEnc(5);
echo::Rotation verticalEnc(15);
TrackingWheel horizontal(&horizontalEnc, Omniwheel::NEW_2, -4);
TrackingWheel vertical(&verticalEnc, Omniwheel::NEW_2, -1);

Drivetrain drivetrain(&leftMotors, &rightMotors, 12, Omniwheel::NEW_325, 450, 2);
ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 20);
ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);
OdomSensors sensors(&vertical, nullptr, &horizontal, nullptr, &imu);
Chassis chassis(drivetrain, linearController, angularController, sensors);

Bot bot(chassis, drivetrain,
        {.liftHeight = [] { return lift.position() / *lift.settings.maxPos; }});
DistanceReset distanceReset(bot, wallSensors);
Localizer localizer(bot, wallSensors); // off until localizer.start()

AutonSelector selector;

void initialize() {
    // turn features on or off here
    echo::init(chassis, bot, {.controllerDashboard = true, .brainScreen = true, .logging = true});

    selector.add("skills", progSkills);
    selector.add("test", testAuton);
    selector.add("nothing", doNothing);
    selector.add("tune turn", tuneTurn);
    selector.add("tune drive", tuneDrive);
    selector.start();
}

void disabled() {}

void competition_initialize() {}

void autonomous() { selector.run(); }

void opcontrol() {
    DriverProfile driver {.headingHold = 1.5};
    while (true) {
        bot.drive(controller, driver);
        // X runs the selected auton when there's no competition switch
        if (!pros::competition::is_connected() && controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X))
            autonomous();
        pros::delay(10);
    }
}
