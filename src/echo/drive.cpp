#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include "echo/drive.hpp"
#include "echo/pid.hpp"
#include "echo/util.hpp"
#include "saved.hpp"

namespace {
constexpr float REF_MV = 11500; // same output on a full or half empty battery

float degError(float target, float current) { return std::remainder(target - current, 360.0f); }
echo::AngularDirection flip(echo::AngularDirection direction) {
    using echo::AngularDirection;
    if (direction == AngularDirection::CW_CLOCKWISE) return AngularDirection::CCW_COUNTERCLOCKWISE;
    if (direction == AngularDirection::CCW_COUNTERCLOCKWISE) return AngularDirection::CW_CLOCKWISE;
    return direction;
}
} // namespace

namespace echo {
std::vector<Pose> readPath(const asset& path); // in pursuit.cpp

// motion extras
Motion::~Motion() { launch(); }

void Motion::launch() {
    if (launched) return;
    launched = true;
    bot->begin(spec);
}

Motion& Motion::slowBefore(float distance, float speed) {
    spec.zones.push_back({distance, std::fabs(speed)});
    return *this;
}

Motion& Motion::slowAfter(float distance, float speed) {
    spec.zones.push_back({distance, std::fabs(speed), true});
    return *this;
}

Motion& Motion::after(float distance, std::function<void()> action) {
    spec.triggers.push_back({Trigger::When::AFTER, distance, 0, action});
    return *this;
}

Motion& Motion::before(float distance, std::function<void()> action) {
    spec.triggers.push_back({Trigger::When::BEFORE, distance, 0, action});
    return *this;
}

Motion& Motion::afterMs(std::uint32_t ms, std::function<void()> action) {
    spec.triggers.push_back({Trigger::When::TIME, 0, ms, action});
    return *this;
}

Motion& Motion::then(std::function<void()> action) {
    spec.done = action;
    return *this;
}

Motion& Motion::collision(bool enabled, std::uint32_t ms) {
    spec.collision = enabled ? std::max<std::uint32_t>(ms, 10) : 0;
    return *this;
}

void Motion::wait() {
    launch();
    bot->waitUntilDone();
}

// bot
Bot::Bot(Chassis& chassis, const Drivetrain& drivetrain, BotSettings settings)
    : settings(settings),
      chassis(chassis),
      left(*drivetrain.leftMotors),
      right(*drivetrain.rightMotors),
      trackWidth(drivetrain.trackWidth),
      freeSpeed(drivetrain.rpm * M_PI * drivetrain.wheelDiameter / 60) {
    onStart([this]() {
        every([this]() { monitor(); });
        for (int p : this->left.get_port_all()) registerDevice(p, pros::DeviceType::motor);
        for (int p : this->right.get_port_all()) registerDevice(p, pros::DeviceType::motor);
        // what autotune found last time
        for (bool turning : {true, false}) {
            PID& pid = turning ? this->chassis.angularPID : this->chassis.lateralPID;
            const auto gains = savedGains(turning ? "turn gains" : "drive gains", {pid.getKP(), pid.getKI(), pid.getKD()});
            pid.setGains(gains[0], gains[1], gains[2]);
        }
    });
}

std::vector<std::int8_t> Bot::motorPorts() const {
    std::vector<std::int8_t> ports = left.get_port_all();
    for (std::int8_t p : right.get_port_all()) ports.push_back(p);
    return ports;
}

Motion Bot::moveToPoint(float x, float y, int timeout, MoveToPointParams params) {
    if (mirrored) x = -x;
    Motion::Spec s;
    s.type = Motion::Type::POINT;
    s.x = x;
    s.y = y;
    s.timeout = timeout;
    s.start = [=, this]() { chassis.moveToPoint(x, y, timeout, params); };
    return Motion(this, s);
}

Motion Bot::moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params) {
    if (mirrored) {
        x = -x;
        theta = -theta;
    }
    Motion::Spec s;
    s.type = Motion::Type::POSE;
    s.x = x;
    s.y = y;
    s.heading = theta;
    s.timeout = timeout;
    s.start = [=, this]() { chassis.moveToPose(x, y, theta, timeout, params); };
    return Motion(this, s);
}

Motion Bot::turnToHeading(float theta, int timeout, TurnToHeadingParams params) {
    if (mirrored) {
        theta = -theta;
        params.direction = flip(params.direction);
    }
    Motion::Spec s;
    s.type = Motion::Type::HEADING;
    s.direction = params.direction;
    s.heading = theta;
    s.timeout = timeout;
    s.start = [=, this]() { chassis.turnToHeading(theta, timeout, params); };
    return Motion(this, s);
}

Motion Bot::turnToPoint(float x, float y, int timeout, TurnToPointParams params) {
    if (mirrored) {
        x = -x;
        params.direction = flip(params.direction);
    }
    Motion::Spec s;
    s.type = Motion::Type::FACE;
    s.direction = params.direction;
    s.forwards = params.forwards;
    s.x = x;
    s.y = y;
    s.timeout = timeout;
    s.start = [=, this]() { chassis.turnToPoint(x, y, timeout, params); };
    return Motion(this, s);
}

Motion Bot::swingToHeading(float theta, DriveSide lockedSide, int timeout, SwingToHeadingParams params) {
    if (mirrored) {
        theta = -theta;
        lockedSide = lockedSide == DriveSide::LEFT ? DriveSide::RIGHT : DriveSide::LEFT;
        params.direction = flip(params.direction);
    }
    Motion::Spec s;
    s.type = Motion::Type::SWING;
    s.direction = params.direction;
    s.heading = theta;
    s.timeout = timeout;
    s.start = [=, this]() { chassis.swingToHeading(theta, lockedSide, timeout, params); };
    return Motion(this, s);
}

Motion Bot::swingToPoint(float x, float y, DriveSide lockedSide, int timeout, SwingToPointParams params) {
    if (mirrored) {
        x = -x;
        lockedSide = lockedSide == DriveSide::LEFT ? DriveSide::RIGHT : DriveSide::LEFT;
        params.direction = flip(params.direction);
    }
    Motion::Spec s;
    s.type = Motion::Type::SWING_FACE;
    s.direction = params.direction;
    s.forwards = params.forwards;
    s.x = x;
    s.y = y;
    s.timeout = timeout;
    s.start = [=, this]() { chassis.swingToPoint(x, y, lockedSide, timeout, params); };
    return Motion(this, s);
}

Motion Bot::profileDrive(float inches, int timeout) {
    Motion::Spec s;
    s.type = Motion::Type::PROFILE_DRIVE;
    s.speed = inches;
    s.timeout = timeout;
    return Motion(this, s);
}

Motion Bot::profileTurn(float heading, int timeout) {
    Motion::Spec s;
    s.type = Motion::Type::PROFILE_TURN;
    s.heading = mirrored ? -heading : heading;
    s.timeout = timeout;
    return Motion(this, s);
}

Motion Bot::pivot(float heading, int timeout, PivotParams params) {
    Motion::Spec s;
    s.type = Motion::Type::PIVOT;
    s.heading = mirrored ? -heading : heading;
    s.timeout = timeout;
    s.pivot = params;
    if (mirrored) s.pivot.side = params.side == Side::LEFT ? Side::RIGHT : Side::LEFT;
    return Motion(this, s);
}

Motion Bot::driveUntil(pros::Distance& sensor, float inches, int timeout, float speed) {
    Motion::Spec s;
    s.type = Motion::Type::UNTIL;
    s.timeout = timeout;
    s.speed = speed;
    s.distanceLeft = [&sensor, inches]() { return sensor.get() / 25.4f - inches; };
    return Motion(this, s);
}

Motion Bot::follow(const asset& path, float lookahead, int timeout, bool forwards) {
    Motion::Spec s;
    s.type = Motion::Type::FOLLOW;
    s.timeout = timeout;
    s.start = [=, this, mirror = mirrored]() { chassis.follow(path, lookahead, timeout, forwards, true, mirror); };
    // how much of the path is left, so slowBefore and before work
    struct Point {
            float x, y, left;
    };

    auto points = std::make_shared<std::vector<Point>>();
    for (const Pose& p : readPath(path)) {
        points->push_back({mirrored ? -p.x : p.x, p.y, 0});
        if (p.theta == 0) break; // the robot stops at the first point with no speed
    }
    for (int i = static_cast<int>(points->size()) - 2; i >= 0; i--) {
        const Point &a = (*points)[i], &b = (*points)[i + 1];
        (*points)[i].left = b.left + std::hypot(b.x - a.x, b.y - a.y);
    }
    s.distanceLeft = [this, points, at = std::size_t(0)]() mutable {
        if (points->empty()) return 0.0f;
        const Pose robot = chassis.getPose();
        auto away = [&](std::size_t i) { return std::hypot((*points)[i].x - robot.x, (*points)[i].y - robot.y); };
        // only look a little ahead, so a path that crosses itself doesn't skip its middle
        std::size_t best = at;
        for (std::size_t i = at; i < points->size() && (*points)[at].left - (*points)[i].left < 24; i++)
            if (away(i) < away(best)) best = i;
        at = best;
        return (*points)[at].left;
    };
    return Motion(this, s);
}

void Bot::begin(Motion::Spec& spec) {
    const std::uint8_t state = pros::competition::get_status();
    if (onSchedulerTask()) {
        // started from after(), then() or a button. Waiting here would freeze every mechanism, so monitor() starts it
        std::lock_guard<pros::RecursiveMutex> lock(mutex);
        followState = state;
        followUps.push_back(spec);
        return;
    }
    const int seen = cancels;
    while (true) {
        waitUntilDone(); // like LemLib: a new motion waits for the one that's running
        std::lock_guard<pros::RecursiveMutex> lock(mutex);
        if (state != pros::competition::get_status() || seen != cancels) return;
        if (busy() || !followUps.empty()) continue; // another task got in first
        startState = state;
        starting = true;
        break;
    }
    startMotion(spec, state, seen);
}

void Bot::startMotion(const Motion::Spec& spec, std::uint8_t state, int seen) {
    auto stale = [&]() { return state != pros::competition::get_status() || seen != cancels; };
    if (stepMode) {
        pros::Controller master(pros::E_CONTROLLER_MASTER);
        while (!stale() && !master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
    }
    static const char* const names[] = {"moveToPoint",    "moveToPose",     "turnToHeading", "turnToPoint",
                                        "pivot",          "driveUntil",     "swingToHeading", "swingToPoint",
                                        "profileDrive",   "profileTurn",    "follow"};
    {
        std::lock_guard<pros::RecursiveMutex> lock(mutex);
        if (stale()) {
            starting = false;
            return;
        }
        current = spec;
        compState = state;
        cancelled = false;
        aborted = false;
        traveled = 0;
        pushStart = 0;
        info.collided = false;
        cap = 127;
        chassis.speedCap = INFINITY;
        startTime = pros::millis();
        last = chassis.getPose();
        info.motion++;
        // only point targets are drawn as the planned route
        const bool hasPoint = spec.type == Motion::Type::POINT || spec.type == Motion::Type::POSE;
        info.targetX = hasPoint ? spec.x : NAN;
        info.targetY = hasPoint ? spec.y : NAN;
        logEvent("motion " + std::to_string(info.motion) + " " + names[static_cast<int>(spec.type)] + " start");
    }
    if (current.start) {
        current.start(); // the LemLib motion, running in its own task
        if (seen != cancels) chassis.cancelAllMotions(); // cancelled while it was starting
    } else {
        ownRunning = true;
        pros::Task([this]() { runOwn(); });
    }
    std::lock_guard<pros::RecursiveMutex> lock(mutex);
    info.running = true;
    active = true;
    starting = false;
}

void Bot::monitor() {
    std::lock_guard<pros::RecursiveMutex> lock(mutex);
    const std::uint8_t state = pros::competition::get_status();
    if (starting && startState != state) starting = false; // its task was deleted when the mode changed
    if (!followUps.empty() && followState != state) followUps.clear();
    if (!active) {
        if (followUps.empty() || busy()) return;
        startState = state;
        starting = true;
        pros::Task([this, state, spec = followUps.front(), seen = static_cast<int>(cancels)]() {
            startMotion(spec, state, seen);
        });
        followUps.pop_front();
        return;
    }
    using Type = Motion::Type;
    const Type type = current.type;
    const bool turning = type == Type::HEADING || type == Type::FACE || type == Type::PIVOT || type == Type::SWING ||
                         type == Type::SWING_FACE || type == Type::PROFILE_TURN;
    const Pose pose = chassis.getPose();
    traveled += turning ? std::fabs(pose.theta - last.theta) : std::hypot(pose.x - last.x, pose.y - last.y);
    last = pose;
    const std::uint32_t elapsed = pros::millis() - startTime;

    float remaining = std::hypot(current.x - pose.x, current.y - pose.y);
    if (type == Type::HEADING || type == Type::PIVOT || type == Type::SWING || type == Type::PROFILE_TURN)
        remaining = turnLeft(current.heading, pose.theta);
    if (type == Type::FACE || type == Type::SWING_FACE)
        remaining = turnLeft(std::atan2(current.x - pose.x, current.y - pose.y) * 180 / M_PI + (current.forwards ? 0 : 180),
                             pose.theta);
    if (current.distanceLeft) remaining = std::max(0.0f, current.distanceLeft());
    if (type == Type::PROFILE_DRIVE) remaining = std::max(0.0f, std::fabs(current.speed) - traveled);
    info.error = remaining;
    info.leftPower = left.get_voltage() * 127 / 12000.0f;
    info.rightPower = right.get_voltage() * 127 / 12000.0f;

    if (compState != pros::competition::get_status()) return finish("mode changed");

    for (auto& t : current.triggers) {
        if (aborted) break; // an action cancelled the motion
        if (t.fired) continue;
        using When = Motion::Trigger::When;
        if (t.when == When::AFTER    ? traveled >= t.distance
            : t.when == When::BEFORE ? remaining <= t.distance
                                     : elapsed >= t.ms) {
            t.fired = true;
            t.action();
        }
    }

    // ease down to the slow speed instead of jumping to it
    float wanted = 127;
    for (const auto& zone : current.zones)
        if (zone.after ? traveled >= zone.distance : remaining <= zone.distance) wanted = std::min(wanted, zone.speed);
    if (wanted < 127) {
        cap = std::max(wanted, cap - 8);
        chassis.speedCap = cap;
    }

    if (current.collision > 0) {
        // less power than this is only settling on the target, or not enough to move the robot
        const bool pushing = std::max(std::fabs(info.leftPower), std::fabs(info.rightPower)) >= 20;
        const bool moved = std::hypot(pose.x - pushPose.x, pose.y - pushPose.y) > 0.5f ||
                           std::fabs(pose.theta - pushPose.theta) > 2;
        if (!pushing || moved || pushStart == 0) {
            pushStart = pros::millis();
            pushPose = pose;
        } else if (pros::millis() - pushStart >= current.collision) {
            info.collided = true;
            return endEarly("COLLISION");
        }
    }

    const bool running = current.start ? chassis.isInMotion() : ownRunning;
    if (!running) finish(elapsed >= static_cast<std::uint32_t>(current.timeout) ? "TIMEOUT" : "done");
}

float Bot::turnLeft(float heading, float theta) const {
    const float shortest = std::fabs(degError(heading, theta));
    if (current.direction == AngularDirection::AUTO) return shortest;
    const float forced = std::fabs(angleError(heading, theta, false, current.direction));
    // just past the target, the forced way round would be almost a full turn
    return forced > 350 && traveled > 10 ? shortest : forced;
}

void Bot::endEarly(const char* reason) {
    if (current.start) chassis.cancelMotion();
    cancelled = true;
    finish(reason);
}

void Bot::finish(const char* reason) {
    info.running = false;
    chassis.speedCap = INFINITY;
    logEvent("motion " + std::to_string(info.motion) + " " + (aborted ? "cancelled" : reason) + " error " +
             std::to_string(info.error).substr(0, 5));
    if (compState == pros::competition::get_status()) {
        // triggers the robot never reached still run, so mechanisms aren't left behind. Not after a cancel though
        for (auto& t : current.triggers)
            if (!t.fired && !aborted) t.action();
        if (current.done && !aborted) current.done();
    }
    active = false; // last, so motions queued by those actions go before the rest of the auton
}

Pose Bot::getPose() {
    const Pose p = chassis.getPose();
    return mirrored ? Pose(-p.x, p.y, -p.theta) : p;
}

Pose Bot::fieldPose() {
    const Pose p = chassis.getPose();
    const float a = frameRot * M_PI / 180;
    return Pose(frameX + p.x * std::cos(a) + p.y * std::sin(a), frameY - p.x * std::sin(a) + p.y * std::cos(a),
                p.theta + frameRot);
}

void Bot::setFieldPose(float x, float y, float heading) {
    waitUntilDone();
    if (mirrored) {
        x = -x;
        heading = -heading;
    }
    const Pose p = chassis.getPose();
    frameRot = heading - p.theta;
    const float a = frameRot * M_PI / 180;
    frameX = x - (p.x * std::cos(a) + p.y * std::sin(a));
    frameY = y - (-p.x * std::sin(a) + p.y * std::cos(a));
    linked = true;
}

void Bot::setPose(float x, float y, float heading) {
    waitUntilDone(); // finish queued moves first, or they'd run in the wrong coordinates
    const Pose field = fieldPose();
    chassis.setPose(mirrored ? -x : x, y, mirrored ? -heading : heading);
    // the robot didn't move, so the field position has to stay the same
    if (linked) setFieldPose(mirrored ? -field.x : field.x, field.y, mirrored ? -field.theta : field.theta);
}

void Bot::zero() {
    waitUntilDone();
    const float heading = chassis.getPose().theta;
    setPose(0, 0, mirrored ? -heading : heading);
}

void Bot::correctFieldPosition(float x, float y) {
    const float a = frameRot * M_PI / 180;
    const float dx = x - frameX, dy = y - frameY;
    const float heading = chassis.getPose().theta;
    chassis.setPose(dx * std::cos(a) - dy * std::sin(a), dx * std::sin(a) + dy * std::cos(a), heading);
}

void Bot::waitUntilDone() {
    // calling this from a mid-motion action would deadlock
    if (onSchedulerTask()) return;
    while (busy() || !followUps.empty()) pros::delay(10);
}

void Bot::waitUntil(float distance) {
    if (onSchedulerTask()) return;
    // a motion started on the chassis directly isn't tracked here
    if (!active && !starting && followUps.empty()) {
        if (chassis.isInMotion()) chassis.waitUntil(distance);
        return;
    }
    while (!active && (starting || !followUps.empty())) pros::delay(10); // it hasn't started moving yet
    const int motion = info.motion;
    while (active && info.motion == motion && traveled < distance) pros::delay(10);
}

void Bot::cancel() {
    {
        std::lock_guard<pros::RecursiveMutex> lock(mutex);
        cancels = cancels + 1;
        cancelled = true;
        aborted = true;
        followUps.clear();
    }
    chassis.cancelAllMotions();
}

void Bot::endMotion() {
    std::lock_guard<pros::RecursiveMutex> lock(mutex);
    if (!active) return;
    if (current.start) chassis.cancelMotion();
    cancelled = true;
}

void Bot::tank(float l, float r) {
    const float top = std::max(std::fabs(l), std::fabs(r));
    if (top > 127) {
        l *= 127 / top;
        r *= 127 / top;
    }
    left.move_voltage(l / 127 * REF_MV);
    right.move_voltage(r / 127 * REF_MV);
}

void Bot::runProfile() {
    const bool turn = current.type == Motion::Type::PROFILE_TURN;
    const Pose start = chassis.getPose();
    const float inchesPerDeg = M_PI * trackWidth / 360;
    const float total = turn ? degError(current.heading, start.theta) * inchesPerDeg : current.speed;
    const float dir = total < 0 ? -1 : 1, dist = std::fabs(total);
    float vMax = settings.maxVel > 0 ? settings.maxVel : 0.85f * freeSpeed;
    const float accel = settings.maxAccel;
    vMax = std::min(vMax, std::sqrt(accel * dist)); // short moves never reach full speed
    if (vMax <= 0) return;
    const float kV = settings.kV > 0 ? settings.kV : 127 / freeSpeed;
    const float rampTime = vMax / accel;
    const float duration = dist / vMax + rampTime;

    while (!cancelled && pros::millis() - startTime < static_cast<std::uint32_t>(current.timeout) &&
           compState == pros::competition::get_status()) {
        const float t = (pros::millis() - startTime) / 1000.0f;
        float pos = dist, vel = 0, acc = 0; // where we should be right now
        if (t < rampTime) {
            acc = accel;
            vel = accel * t;
            pos = 0.5f * accel * t * t;
        } else if (t < duration - rampTime) {
            vel = vMax;
            pos = vMax * (t - rampTime / 2);
        } else if (t < duration) {
            const float left = duration - t;
            acc = -accel;
            vel = accel * left;
            pos = dist - 0.5f * accel * left * left;
        }
        const Pose p = chassis.getPose();
        const float h = start.theta * M_PI / 180;
        const float actual = turn ? (p.theta - start.theta) * inchesPerDeg
                                  : (p.x - start.x) * std::sin(h) + (p.y - start.y) * std::cos(h);
        const float error = dir * pos - actual;
        float out = dir * (kV * vel + settings.kA * acc) + settings.kX * error;
        if (std::fabs(error) > 0.3f || vel > 0) out += std::copysign(settings.kS, out);
        out = std::clamp(out, -chassis.speedCap, chassis.speedCap);
        const float steer = turn ? 0 : degError(start.theta, p.theta) * settings.turnKP;
        if (turn) tank(out, -out);
        else tank(out + steer, out - steer);
        if (t > duration && std::fabs(error) < 0.5f) break;
        pros::delay(10);
    }
}

void Bot::runOwn() {
    if (current.type == Motion::Type::PROFILE_DRIVE || current.type == Motion::Type::PROFILE_TURN) {
        runProfile();
        tank(0, 0);
        ownRunning = false;
        return;
    }
    const bool isPivot = current.type == Motion::Type::PIVOT;
    PID angular(settings.turnKP, 0, settings.turnKD);
    float prevOut = 0;
    std::uint32_t settled = 0;
    while (!cancelled && pros::millis() - startTime < static_cast<std::uint32_t>(current.timeout) &&
           compState == pros::competition::get_status()) {
        const float error = degError(current.heading, chassis.getPose().theta);
        float out = isPivot ? angular.update(error) : current.speed;
        out = std::clamp(out, -chassis.speedCap, chassis.speedCap);
        float accel = settings.accel;
        if (settings.liftHeight)
            accel += (settings.tippyAccel - accel) * std::clamp(settings.liftHeight(), 0.0f, 1.0f);
        if (std::fabs(out) > std::fabs(prevOut)) out = std::clamp(out, prevOut - accel, prevOut + accel);
        prevOut = out;
        if (isPivot) {
            const float half = trackWidth / 2;
            const float inner = out * (current.pivot.radius - half) / (current.pivot.radius + half);
            // clockwise is positive. Around a left point the wheels run the other way
            if (current.pivot.side == Side::RIGHT) tank(out, inner);
            else tank(-inner, -out);
            if (std::fabs(error) >= settings.turnSettleRange) settled = 0;
            else if (settled == 0) settled = pros::millis();
            else if (pros::millis() - settled >= settings.settleTime) break;
        } else {
            tank(out, out);
            if (current.distanceLeft() <= 0) break;
        }
        pros::delay(10);
    }
    tank(0, 0);
    ownRunning = false;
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
} // namespace echo
