#include "pid.hpp"
#include "util.hpp"
#include "pros/rtos.hpp"

namespace equinox {
PID::PID(float kP, float kI, float kD, float windupRange, bool signFlipReset)
    : kP(kP),
      kI(kI),
      kD(kD),
      windupRange(windupRange),
      signFlipReset(signFlipReset) {}

float PID::update(const float error) {
    // time since the last update, in units of 10ms so existing gains still work
    const std::uint32_t now = pros::millis();
    const float dt = (prevTime == 0 || now == prevTime) ? 1 : (now - prevTime) / 10.0f;
    prevTime = now;

    // calculate integral
    integral += error * dt;
    if (sgn(error) != sgn((prevError)) && signFlipReset) integral = 0;
    if (fabs(error) > windupRange && windupRange != 0) integral = 0;

    // calculate derivative
    const float derivative = (error - prevError) / dt;
    prevError = error;

    // calculate output
    return error * kP + integral * kI + derivative * kD;
}

void PID::reset() {
    integral = 0;
    prevError = 0;
    prevTime = 0;
}
} // namespace equinox