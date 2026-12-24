#include <cmath>
#include "pros/imu.hpp"
#include "pros/misc.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "echo/logger/logger.hpp"
#include "echo/util.hpp"
#include "echo/chassis/chassis.hpp"
#include "echo/chassis/odom.hpp"
#include "echo/chassis/trackingWheel.hpp"
#include "pros/rtos.hpp"

echo::OdomSensors::OdomSensors(TrackingWheel* vertical1, TrackingWheel* vertical2, TrackingWheel* horizontal1,
                                 TrackingWheel* horizontal2, pros::Imu* imu)
    : vertical1(vertical1),
      vertical2(vertical2),
      horizontal1(horizontal1),
      horizontal2(horizontal2),
      imu(imu) {}

echo::Drivetrain::Drivetrain(pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors, float trackWidth,
                               float wheelDiameter, float rpm, float horizontalDrift)
    : leftMotors(leftMotors),
      rightMotors(rightMotors),
      trackWidth(trackWidth),
      wheelDiameter(wheelDiameter),
      rpm(rpm),
      horizontalDrift(horizontalDrift) {}

echo::Chassis::Chassis(Drivetrain drivetrain, ControllerSettings linearSettings, ControllerSettings angularSettings,
                         OdomSensors sensors, DriveCurve* throttleCurve, DriveCurve* steerCurve)
    : drivetrain(drivetrain),
      lateralSettings(linearSettings),
      angularSettings(angularSettings),
      sensors(sensors),
      throttleCurve(throttleCurve),
      steerCurve(steerCurve),
      lateralPID(linearSettings.kP, linearSettings.kI, linearSettings.kD, linearSettings.windupRange, true),
      angularPID(angularSettings.kP, angularSettings.kI, angularSettings.kD, angularSettings.windupRange, true),
      lateralLargeExit(lateralSettings.largeError, lateralSettings.largeErrorTimeout),
      lateralSmallExit(lateralSettings.smallError, lateralSettings.smallErrorTimeout),
      angularLargeExit(angularSettings.largeError, angularSettings.largeErrorTimeout),
      angularSmallExit(angularSettings.smallError, angularSettings.smallErrorTimeout) {}

namespace {
/**
 * @brief calibrate the IMU given a sensors struct
 *
 * @param sensors reference to the sensors struct
 */
void calibrateIMU(echo::OdomSensors& sensors) {
    int attempt = 1;
    bool calibrated = false;
    // calibrate inertial, and if calibration fails, then repeat 5 times or until successful
    while (attempt <= 5) {
        sensors.imu->reset();
        // wait until IMU is calibrated
        do pros::delay(10);
        while (sensors.imu->get_status() != pros::ImuStatus::error && sensors.imu->is_calibrating());
        // exit if imu has been calibrated
        if (std::isfinite(sensors.imu->get_heading())) {
            calibrated = true;
            break;
        }
        // indicate error
        pros::c::controller_rumble(pros::E_CONTROLLER_MASTER, "---");
        echo::infoSink()->warn("IMU failed to calibrate! Attempt #{}", attempt);
        attempt++;
    }
    // check if calibration attempts were successful
    if (attempt > 5) {
        sensors.imu = nullptr;
        echo::infoSink()->error("IMU calibration failed, defaulting to tracking wheels / motor encoders");
    }
}
} // namespace

void echo::Chassis::calibrate(bool calibrateImu) {
    // calibrate the IMU if it exists and the user doesn't specify otherwise
    if (sensors.imu != nullptr && calibrateImu) calibrateIMU(sensors);
    // initialize odom
    if (sensors.vertical1 == nullptr)
        sensors.vertical1 = new echo::TrackingWheel(drivetrain.leftMotors, drivetrain.wheelDiameter,
                                                      -(drivetrain.trackWidth / 2), drivetrain.rpm);
    if (sensors.vertical2 == nullptr)
        sensors.vertical2 = new echo::TrackingWheel(drivetrain.rightMotors, drivetrain.wheelDiameter,
                                                      drivetrain.trackWidth / 2, drivetrain.rpm);
    sensors.vertical1->reset();
    sensors.vertical2->reset();
    if (sensors.horizontal1 != nullptr) sensors.horizontal1->reset();
    if (sensors.horizontal2 != nullptr) sensors.horizontal2->reset();
    setSensors(sensors, drivetrain);
    startOdometry();
    // rumble to controller to indicate success
    pros::c::controller_rumble(pros::E_CONTROLLER_MASTER, ".");
}

void echo::Chassis::setPose(float x, float y, float theta, bool radians) {
    echo::setPose(echo::Pose(x, y, theta), radians);
}

void echo::Chassis::setPose(Pose pose, bool radians) { echo::setPose(pose, radians); }

echo::Pose echo::Chassis::getPose(bool radians, bool standardPos) {
    Pose pose = echo::getPose(true);
    if (standardPos) pose.theta = M_PI_2 - pose.theta;
    if (!radians) pose.theta = radToDeg(pose.theta);
    return pose;
}

void echo::Chassis::waitUntil(float dist) {
    // do while to give the thread time to start
    do pros::delay(10);
    while (distTraveled <= dist && distTraveled != -1);
}

void echo::Chassis::waitUntilDone() {
    do pros::delay(10);
    while (distTraveled != -1);
}

void echo::Chassis::requestMotionStart() {
    this->flagMutex.take(TIMEOUT_MAX);
    const bool queued = this->motionRunning;
    if (queued) this->motionQueued = true; // indicate a motion is queued
    this->flagMutex.give();

    // wait until this motion is at front of "queue"
    const std::uint8_t compState = pros::competition::get_status();
    this->mutex.take(TIMEOUT_MAX);
    // only now, as a cancelled motion clears this when it stops, up to 10 ms after the cancel
    if (!queued) this->motionRunning = true; // indicate a motion is running
    // don't start a queued motion if the competition mode changed while it waited
    if (pros::competition::get_status() != compState) this->motionRunning = false;

    // this->motionRunning should be true
    // and this->motionQueued should be false
    // indicating this motion is running
}

void echo::Chassis::endMotion() {
    // move the "queue" forward 1
    this->flagMutex.take(TIMEOUT_MAX);
    this->motionRunning = this->motionQueued;
    this->motionQueued = false;
    this->flagMutex.give();

    // permit queued motion to run
    this->mutex.give();
}

void echo::Chassis::cancelMotion() {
    this->motionRunning = false;
    pros::delay(10); // give time for motion to stop
}

void echo::Chassis::cancelAllMotions() {
    this->flagMutex.take(TIMEOUT_MAX);
    this->motionRunning = false;
    this->motionQueued = false;
    this->flagMutex.give();
    pros::delay(10); // give time for motion to stop
}

bool echo::Chassis::isInMotion() const { return this->motionRunning; }

void echo::Chassis::resetLocalPosition() {
    float theta = this->getPose().theta;
    echo::setPose(echo::Pose(0, 0, theta), false);
}

void echo::Chassis::setBrakeMode(pros::motor_brake_mode_e mode) {
    drivetrain.leftMotors->set_brake_mode_all(mode);
    drivetrain.rightMotors->set_brake_mode_all(mode);
}
