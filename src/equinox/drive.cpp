#include <algorithm>
#include <cmath>
#include <mutex>
#include "equinox/drive.hpp"
#include "equinox/pid.hpp"
#include "equinox/util.hpp"

namespace {
constexpr float REF_MV = 11500; // same output on a full or half empty battery

float degError(float target, float current) { return std::remainder(target - current, 360.0f); }
} // namespace

namespace equinox {
// motion options
Motion::~Motion() { launch(); }

void Motion::launch() {
    if (launched) return;
    launched = true;
    spec.compState = pros::competition::get_status();
    std::lock_guard<pros::Mutex> lock(bot->queueMutex);
    // started on first use, because tasks shouldn't be created by global constructors
    if (bot->task == nullptr) bot->task = new pros::Task([b = bot]() { b->run(); });
    bot->queue.push_back(spec);
}

Motion& Motion::speed(float max) {
    spec.maxSpeed = std::fabs(max);
    return *this;
}

Motion& Motion::slowAt(float distance, float speed) {
    spec.zones.push_back({distance, std::fabs(speed)});
    return *this;
}

Motion& Motion::after(float distance, std::function<void()> action) {
    spec.triggers.push_back({distance, 0, action});
    return *this;
}

Motion& Motion::afterMs(std::uint32_t ms, std::function<void()> action) {
    spec.triggers.push_back({-1, ms, action});
    return *this;
}

Motion& Motion::then(std::function<void()> action) {
    spec.done = action;
    return *this;
}

Motion& Motion::timeout(std::uint32_t ms) {
    spec.timeout = ms;
    return *this;
}

Motion& Motion::chain(float minSpeed) {
    spec.minSpeed = std::fabs(minSpeed);
    return *this;
}

Motion& Motion::stallExit(std::uint32_t ms) {
    spec.stall = ms;
    return *this;
}

void Motion::wait() {
    launch();
    bot->wait();
}

// bot
Bot::Bot(Chassis& chassis, const Drivetrain& drivetrain, BotSettings settings)
    : settings(settings),
      chassis(chassis),
      left(*drivetrain.leftMotors),
      right(*drivetrain.rightMotors),
      trackWidth(drivetrain.trackWidth) {
    onStart([this]() {
        for (int p : this->left.get_port_all()) registerDevice(p, pros::DeviceType::motor);
        for (int p : this->right.get_port_all()) registerDevice(p, pros::DeviceType::motor);
    });
}

std::vector<std::int8_t> Bot::motorPorts() const {
    std::vector<std::int8_t> ports = left.get_port_all();
    for (std::int8_t p : right.get_port_all()) ports.push_back(p);
    return ports;
}

Motion Bot::driveTo(float x, float y, DriveParams params) {
    Motion::Spec s;
    s.x = mirrored ? -x : x;
    s.y = y;
    s.hasHeading = params.heading.has_value();
    s.heading = params.heading.value_or(0) * (mirrored ? -1 : 1);
    s.reverse = params.reverse;
    return Motion(this, s);
}

Motion Bot::turnTo(float heading) {
    Motion::Spec s;
    s.type = Motion::Type::TURN;
    s.heading = mirrored ? -heading : heading;
    return Motion(this, s);
}

Motion Bot::face(float x, float y) {
    Motion::Spec s;
    s.type = Motion::Type::FACE;
    s.x = mirrored ? -x : x;
    s.y = y;
    return Motion(this, s);
}

Motion Bot::pivot(float heading, PivotParams params) {
    Motion::Spec s;
    s.type = Motion::Type::PIVOT;
    s.heading = mirrored ? -heading : heading;
    s.pivot = params;
    if (mirrored) s.pivot.side = params.side == Side::LEFT ? Side::RIGHT : Side::LEFT;
    return Motion(this, s);
}

Motion Bot::driveUntil(pros::Distance& sensor, float inches, float speed) {
    Motion::Spec s;
    s.type = Motion::Type::UNTIL;
    s.maxSpeed = std::fabs(speed);
    s.reverse = speed < 0;
    s.until = [&sensor, inches]() { return sensor.get() / 25.4f <= inches; };
    return Motion(this, s);
}

void Bot::follow(const asset& path, float lookahead, int timeout, bool forwards) {
    wait();
    chassis.follow(path, lookahead, timeout, forwards, false);
}

void Bot::setPose(float x, float y, float heading) {
    chassis.setPose(mirrored ? -x : x, y, mirrored ? -heading : heading);
}

void Bot::wait() {
    // calling this from a mid-motion action would deadlock
    if (task == nullptr || onSchedulerTask() || pros::c::task_get_current() == static_cast<pros::task_t>(*task)) return;
    while (true) {
        {
            std::lock_guard<pros::Mutex> lock(queueMutex);
            if (queue.empty() && !busy) return;
        }
        pros::delay(10);
    }
}

void Bot::cancel() {
    std::lock_guard<pros::Mutex> lock(queueMutex);
    queue.clear();
    if (busy) cancelled = true;
}

void Bot::run() {
    while (true) {
        std::optional<Motion::Spec> next;
        {
            std::lock_guard<pros::Mutex> lock(queueMutex);
            if (!queue.empty()) {
                next = queue.front();
                queue.pop_front();
                busy = true;
                cancelled = false;
            }
        }
        if (next) {
            if (next->compState == pros::competition::get_status()) execute(*next);
            busy = false;
        }
        pros::delay(10);
    }
}

void Bot::tank(float l, float r) {
    const float top = std::max(std::fabs(l), std::fabs(r));
    if (top > 127) {
        l *= 127 / top;
        r *= 127 / top;
    }
    left.move_voltage(l / 127 * REF_MV);
    right.move_voltage(r / 127 * REF_MV);
    info.leftPower = l;
    info.rightPower = r;
}

void Bot::execute(Motion::Spec& s) {
    pros::Controller master(pros::E_CONTROLLER_MASTER);
    if (stepMode) {
        while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            if (cancelled || s.compState != pros::competition::get_status()) return;
            pros::delay(20);
        }
    }

    using Type = Motion::Type;
    const bool turning = s.type == Type::TURN || s.type == Type::FACE || s.type == Type::PIVOT;
    const bool isPivot = s.type == Type::PIVOT;
    PID linear(settings.kP, 0, settings.kD);
    PID angular(settings.turnKP, 0, settings.turnKD);
    const Pose start = chassis.getPose();
    Pose last = start;
    float traveled = 0, prevOut = 0, prevError = 0;
    const std::uint32_t begin = pros::millis();
    std::uint32_t settled = 0, stalled = 0;
    const std::uint32_t limit = s.timeout > 0 ? s.timeout : (turning ? 2000 : 4000);
    bool first = true;
    const char* reason = nullptr;
    static const char* const names[] = {"driveTo", "turnTo", "face", "pivot", "driveUntil"};
    info.motion++;
    info.running = true;
    info.targetX = s.x;
    info.targetY = s.y;
    const std::string label = "motion " + std::to_string(info.motion) + " " + names[static_cast<int>(s.type)];
    logEvent(label + " start");

    while (!cancelled && pros::millis() - begin < limit && s.compState == pros::competition::get_status()) {
        const std::uint32_t elapsed = pros::millis() - begin;
        const Pose pose = chassis.getPose(); // degrees, 0 = +y, clockwise
        const float moved = turning ? std::fabs(pose.theta - last.theta) : std::hypot(pose.x - last.x, pose.y - last.y);
        traveled += moved;
        last = pose;

        for (auto& t : s.triggers) {
            if (t.fired) continue;
            if (t.distance >= 0 ? traveled >= t.distance : elapsed >= t.ms) {
                t.fired = true;
                t.action();
            }
        }

        float error = 0, steer = 0, remaining = 0, cap = s.maxSpeed;
        const float dx = s.x - pose.x, dy = s.y - pose.y;
        const float dist = std::hypot(dx, dy);

        if (turning) {
            const float target = s.type == Type::FACE ? std::atan2(dx, dy) * 180 / M_PI : s.heading;
            error = degError(target, pose.theta);
            remaining = std::fabs(error);
        } else if (s.type == Type::POINT) {
            const float facing = pose.theta + (s.reverse ? 180 : 0);
            float aimX = s.x, aimY = s.y;
            const bool close = dist < 7;
            if (s.hasHeading && !close) { // boomerang carrot point
                const float h = s.heading * M_PI / 180;
                const float back = settings.lead * dist * (s.reverse ? -1 : 1);
                aimX -= std::sin(h) * back;
                aimY -= std::cos(h) * back;
            }
            const float aim = std::atan2(aimX - pose.x, aimY - pose.y) * 180 / M_PI;
            float turnError = degError(aim, facing);
            error = dist * std::cos(turnError * M_PI / 180) * (s.reverse ? -1 : 1);
            if (close) turnError = s.hasHeading ? degError(s.heading, pose.theta) : 0;
            steer = angular.update(turnError);
            remaining = dist;
        }

        info.error = turning ? error : remaining;

        // speed zones, then optional deceleration curve
        for (const auto& zone : s.zones)
            if (remaining <= zone.distance) cap = std::min(cap, zone.speed);
        if (settings.decel > 0 && !turning && s.minSpeed == 0 && s.type == Type::POINT)
            cap = std::min(cap, std::max(20.0f, std::sqrt(settings.decel * remaining) * 10));

        float out = s.reverse ? -s.maxSpeed : s.maxSpeed; // used by driveUntil
        if (turning) out = angular.update(error);
        else if (s.type == Type::POINT) out = linear.update(error);
        out = std::clamp(out, -cap, cap);

        // acceleration limit, lower when the lift is up
        float accel = settings.accel;
        if (settings.liftHeight) {
            const float height = std::clamp(settings.liftHeight(), 0.0f, 1.0f);
            accel = accel + (settings.tippyAccel - accel) * height;
        }
        const bool speedingUp = std::fabs(out) > std::fabs(prevOut) || out * prevOut < 0;
        if (speedingUp && accel > 0) out = std::clamp(out, prevOut - accel, prevOut + accel);
        if (s.minSpeed > 0 && std::fabs(out) < s.minSpeed) out = std::copysign(s.minSpeed, turning ? error : out);
        prevOut = out;

        if (isPivot) {
            const float half = trackWidth / 2;
            const float inner = out * (s.pivot.radius - half) / (s.pivot.radius + half);
            // clockwise is positive. Around a left point the wheels run the other way
            if (s.pivot.side == Side::RIGHT) tank(out, inner);
            else tank(-inner, -out);
        } else if (turning) tank(out, -out);
        else {
            steer = std::clamp(steer, -cap, cap);
            if (std::fabs(out) + std::fabs(steer) > cap) out = std::copysign(cap - std::fabs(steer), out);
            tank(out + steer, out - steer);
        }

        // exits
        if (s.until && s.until()) {
            reason = "sensor reached";
            break;
        }
        if (s.type != Type::UNTIL) {
            const float range = turning ? settings.turnSettleRange : settings.settleRange;
            if (s.minSpeed > 0) {
                // chaining: leave when close or once past the target
                if (remaining < (turning ? 5 : 3) || (turning && !first && error * prevError < 0)) {
                    reason = "chained";
                    break;
                }
            } else if (remaining < range) {
                if (settled == 0) settled = pros::millis();
                else if (pros::millis() - settled >= settings.settleTime) {
                    reason = "settled";
                    break;
                }
            } else settled = 0;
        }
        if (s.stall > 0 && elapsed > 300) {
            const float speed = std::fabs(left.get_actual_velocity()) + std::fabs(right.get_actual_velocity());
            if (speed < 10) {
                if (stalled == 0) stalled = pros::millis();
                else if (pros::millis() - stalled > s.stall) {
                    reason = "stalled";
                    break;
                }
            } else stalled = 0;
        }
        prevError = error;
        first = false;
        pros::delay(10);
    }

    if (reason == nullptr) {
        if (cancelled) reason = "cancelled";
        else if (s.compState != pros::competition::get_status()) reason = "mode changed";
        else reason = "TIMEOUT";
    }
    logEvent(label + " " + reason + " error " + std::to_string(info.error).substr(0, 5));
    info.running = false;

    if (s.minSpeed == 0 || cancelled) tank(0, 0);
    if (!cancelled && s.compState == pros::competition::get_status()) {
        // triggers the robot never reached still run, so mechanisms aren't left behind
        for (auto& t : s.triggers)
            if (!t.fired) t.action();
        if (s.done) s.done();
    }
}

void Bot::drive(pros::Controller& controller, const DriverProfile& profile) {
    auto shape = [&](int input) -> float {
        if (std::abs(input) <= profile.deadband) return 0;
        return input * std::pow(profile.curve, std::abs(input) - 127);
    };
    const float forward = shape(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y));
    if (profile.tank) {
        tank(forward, shape(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)));
        return;
    }
    float turn = shape(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)) * profile.turnScale;
    const float heading = chassis.getPose().theta;
    if (profile.headingHold > 0 && turn == 0 && forward != 0) {
        if (!holding) holdHeading = heading;
        holding = true;
        turn = degError(holdHeading, heading) * profile.headingHold;
    } else holding = false;
    float accelForward = forward;
    if (settings.liftHeight) {
        // anti-tip for the driver too
        static float prev = 0;
        const float height = std::clamp(settings.liftHeight(), 0.0f, 1.0f);
        const float accel = 127 + (settings.tippyAccel - 127) * height;
        accelForward = std::clamp(forward, prev - accel, prev + accel);
        prev = accelForward;
    }
    tank(accelForward + turn, accelForward - turn);
}
} // namespace equinox
