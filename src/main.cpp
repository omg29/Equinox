#include "main.h"
#include "equinox/api.hpp" // IWYU pragma: keep

using namespace equinox;

// CHECK EVERY PORT AND MEASUREMENT BEFORE RUNNING

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// drivetrain
pros::MotorGroup leftMotors({-13, 1, -11}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({19, -18, 20}, pros::MotorGearset::blue);
pros::Imu imu(17);
pros::Rotation horizontalEnc(5);
pros::Rotation verticalEnc(15);
// wheel size and offsets are placeholders, measure yours
TrackingWheel horizontal(&horizontalEnc, Omniwheel::NEW_2, -4);
TrackingWheel vertical(&verticalEnc, Omniwheel::NEW_2, -1);
Drivetrain drivetrain(&leftMotors, &rightMotors, 12, Omniwheel::NEW_325, 450, 2);
ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 20);
ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);
OdomSensors sensors(&vertical, nullptr, &horizontal, nullptr, &imu);
Chassis chassis(drivetrain, linearController, angularController, sensors);

// mechanisms. 10 is a placeholder for the lift rotation sensor port
Lift lift({-2, 9}, 10, {.kP = 1.5, .kD = 4, .kG = 8, .minPos = 0, .maxPos = 700});
Claw claw({14}, {.clampMm = 40});
Flipper toggleArm({-3}, -4, {.kP = 1.4});
Piston clawRotate(pros::adi::ext_adi_port_pair_t {13, 'A'});
Piston doinker(static_cast<std::uint8_t>('B'));
pros::Distance clawDistance(11);

// robot
Bot bot(chassis, leftMotors, rightMotors,
        {.trackWidth = 12, .liftHeight = [] { return lift.position() / 700; }});
DistanceReset distanceReset(bot, {{15, -6, 0, -90}, {16, 6, 0, 90}}); // port, x, y, facing

AutonSelector selector;
Sequence score;

void initialize() {
    equinox::start(); // runs all mechanisms
    chassis.calibrate();

    StartupCheck()
        .motors(leftMotors.get_port_all())
        .motors(rightMotors.get_port_all())
        .motors(lift.ports())
        .motors(claw.ports())
        .expect(17, pros::DeviceType::imu)
        .run();

    lift.addPreset("alliance", 450);
    lift.bind(pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2, 8);
    claw.autoClamp(clawDistance);
    // example interlock: don't lower the lift past 200 while the claw is rotated
    lift.addInterlock([](float target) { return !clawRotate.isExtended() || target >= 200; });

    score.step([] { lift.moveTo(0); })
        .until([] { return lift.isDone(); })
        .step([] { claw.open(); });
    score.bind(pros::E_CONTROLLER_DIGITAL_Y);
    bindEmergencyCancel(bot, pros::E_CONTROLLER_DIGITAL_B);
    doinker.bind(pros::E_CONTROLLER_DIGITAL_DOWN);

    selector.add("test", [] {
        bot.setPose(0, 0, 0);
        bot.driveTo(0, 24).slowAt(8_in, 45).after(10_in, [] { lift.moveTo("alliance"); });
        bot.turnTo(90);
        bot.driveTo(0, 0, {.reverse = true});
        bot.wait();
    });
    selector.add("nothing", [] {});
    selector.start();

    lift.name = "lift";
    claw.name = "claw";
    toggleArm.name = "toggle";
    startLogging(bot, leftMotors, rightMotors); // needs an SD card
}

void disabled() {}

void competition_initialize() {}

void autonomous() { selector.run(); }

void opcontrol() {
    DriverProfile driver {.headingHold = 1.5};
    while (true) {
        bot.drive(controller, driver);
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) claw.toggle();
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) toggleArm.flip();
        pros::delay(10);
    }
}
