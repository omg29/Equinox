#include <algorithm>
#include <memory>
#include <mutex>
#include "echo/mechanism.hpp"
#include "pros/motors.h"

#define LOCK std::lock_guard<pros::RecursiveMutex> lock(mutex)

namespace {
std::vector<echo::Mechanism*>& all() {
    static std::vector<echo::Mechanism*> list;
    return list;
}

int fires = 0;

std::vector<echo::Piston*>& pistons() {
    static std::vector<echo::Piston*> list;
    return list;
}

bool stalled(pros::MotorGroup& motors) { return std::fabs(motors.get_actual_velocity()) < 5; }
} // namespace

namespace echo {
Mechanism::Mechanism(std::initializer_list<std::int8_t> ports, MechanismSettings settings)
    : settings(settings),
      motors(ports) {
    for (int p : ports) registerDevice(p, pros::DeviceType::motor);
    init();
}

Mechanism::Mechanism(std::initializer_list<std::int8_t> ports, std::int8_t rotationPort, MechanismSettings settings)
    : settings(settings),
      motors(ports) {
    sensor.emplace(rotationPort);
    for (int p : ports) registerDevice(p, pros::DeviceType::motor);
    registerDevice(rotationPort, pros::DeviceType::rotation);
    init();
}

void Mechanism::init() {
    all().push_back(this);
    name = "mech" + std::to_string(all().size());
    every([this]() {
        LOCK;
        update();
    });
}

const std::vector<Mechanism*>& Mechanism::instances() { return all(); }

Mechanism::Stats Mechanism::stats() {
    LOCK;
    Stats s {position(), target, mode == Mode::IDLE ? 0 : lastOutput, static_cast<int>(mode), 0, 0};
    for (int c : motors.get_current_draw_all()) s.current = std::max(s.current, c);
    for (double t : motors.get_temperature_all()) s.temp = std::max(s.temp, t);
    return s;
}

void Mechanism::addMotor(std::int8_t port) {
    LOCK;
    pros::Motor motor(port);
    motors.append(motor);
}

void Mechanism::removeMotor(std::int8_t port) {
    LOCK;
    motors.erase_port(port);
}

float Mechanism::position() {
    if (sensor && !sensorFailed()) return sensor->get_position() / 100.0f;
    return motors.get_position();
}

bool Mechanism::sensorFailed() const { return sensor && sensor->get_position() == PROS_ERR; }

void Mechanism::start(Mode next) {
    mode = next;
    startTime = pros::millis();
    stallStart = 0;
    maxTime = 0;
    integral = 0;
}

Mechanism& Mechanism::move(float speed) {
    LOCK;
    // don't restart the timers if this command is already running
    if (mode != Mode::MANUAL || power != speed) start(Mode::MANUAL);
    power = speed;
    return *this;
}

Mechanism& Mechanism::moveTo(float position) {
    LOCK;
    if (settings.minPos) position = std::max(position, *settings.minPos);
    if (settings.maxPos) position = std::min(position, *settings.maxPos);
    for (auto& rule : interlocks)
        if (!rule(position)) {
            logEvent(name + " blocked by interlock");
            return *this;
        }
    start(Mode::POSITION);
    prevError = position - this->position();
    target = position;
    return *this;
}

Mechanism& Mechanism::moveTo(const std::string& preset) {
    if (presets.count(preset)) moveTo(presets[preset]);
    return *this;
}

Mechanism& Mechanism::nudge(float delta) { return moveTo((mode == Mode::POSITION ? target : position()) + delta); }

Mechanism& Mechanism::moveFor(std::uint32_t ms, float speed) {
    LOCK;
    start(Mode::TIMED);
    power = speed;
    maxTime = ms;
    return *this;
}

Mechanism& Mechanism::moveUntil(std::function<bool()> condition, float speed) {
    LOCK;
    start(Mode::UNTIL);
    power = speed;
    until = condition;
    return *this;
}

Mechanism& Mechanism::timeout(std::uint32_t ms) {
    LOCK;
    maxTime = ms;
    return *this;
}

bool Mechanism::isDone() const {
    if (mode == Mode::POSITION) {
        const float pos = (sensor && !sensorFailed()) ? sensor->get_position() / 100.0f : motors.get_position();
        return std::fabs(target - pos) <= settings.settleRange;
    }
    return mode == Mode::IDLE || mode == Mode::MANUAL;
}

void Mechanism::wait() {
    if (onSchedulerTask()) return; // waiting here would freeze everything
    const std::uint32_t begin = pros::millis();
    while (!isDone() && pros::millis() - begin < 5000) pros::delay(10);
}

void Mechanism::stop() {
    LOCK;
    start(Mode::IDLE);
    motors.move(0);
    motors.brake();
    lastOutput = 0;
}

void Mechanism::stopAll() {
    for (Mechanism* m : all()) m->stop();
}

void Mechanism::zero() {
    LOCK;
    if (sensor) sensor->reset_position();
    motors.tare_position_all();
    target = 0;
}

void Mechanism::home(float speed) {
    LOCK;
    start(Mode::HOME);
    power = -std::fabs(speed);
}

void Mechanism::addPreset(const std::string& name, float position) { presets[name] = position; }

void Mechanism::addInterlock(std::function<bool(float)> rule) { interlocks.push_back(rule); }

bool Mechanism::blocked(float direction) {
    // without the sensor there is no trustworthy position to compare against
    if (direction == 0 || sensorFailed()) return false;
    const float pos = position();
    if (direction > 0 && settings.maxPos && pos >= *settings.maxPos) return true;
    if (direction < 0 && settings.minPos && pos <= *settings.minPos) return true;
    const float next = pos + std::copysign(1.0f, direction);
    const float end = direction > 0 ? settings.maxPos.value_or(1e6f) : settings.minPos.value_or(-1e6f);
    for (auto& rule : interlocks) {
        if (rule(next)) continue;
        // already somewhere unsafe: only allow the direction that leads out
        if (rule(pos) || !rule(end)) return true;
    }
    return false;
}

void Mechanism::setBrakeMode(pros::motor_brake_mode_e_t mode) { motors.set_brake_mode_all(mode); }

std::vector<std::int8_t> Mechanism::ports() { return motors.get_port_all(); }

std::optional<std::int8_t> Mechanism::sensorPort() const {
    if (!sensor) return std::nullopt;
    return sensor->get_port();
}

void Mechanism::bind(pros::controller_digital_e_t forward, pros::controller_digital_e_t reverse, float step,
                     pros::controller_id_e_t from) {
    claimButton(forward, from);
    claimButton(reverse, from);
    auto held = std::make_shared<bool>(false);
    every([=, this]() {
        if (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
            pros::Controller controller(from);
            const bool up = controller.get_digital(forward);
            const bool down = controller.get_digital(reverse);
            if (up || down) {
                // step > 0 moves a position target. A dead sensor falls back to plain power
                if (step > 0 && !sensorFailed()) nudge(up ? step : -step);
                else move(up ? settings.maxSpeed : -settings.downSpeed.value_or(settings.maxSpeed));
                *held = true;
            } else if (*held) {
                if (step <= 0 || sensorFailed()) stop();
                *held = false;
            }
        }
    });
}

void Mechanism::output(float out) {
    out = std::clamp(out, -settings.downSpeed.value_or(settings.maxSpeed), settings.maxSpeed);
    if (settings.slew > 0) out = std::clamp(out, lastOutput - settings.slew, lastOutput + settings.slew);
    lastOutput = out;
    out = filter(out);
    if (settings.maxTemp > 0 && motors.get_temperature() >= settings.maxTemp) out /= 2;
    if (settings.currentLimit > 0) motors.set_current_limit_all(settings.currentLimit);
    motors.move(out);
}

void Mechanism::update() {
    if (pros::competition::is_disabled()) {
        if (mode != Mode::IDLE) start(Mode::IDLE);
        return;
    }
    const std::uint32_t now = pros::millis();
    if (maxTime > 0 && now - startTime >= maxTime && mode != Mode::POSITION) return stop();
    switch (mode) {
        case Mode::IDLE: return;
        case Mode::UNTIL:
            if (until()) return stop();
            break;
        case Mode::HOME:
            if (now - startTime > 250 && stalled(motors)) {
                zero();
                return stop();
            }
            if (now - startTime > 3000) {
                logEvent(name + " homing timed out");
                return stop();
            }
            break;
        case Mode::POSITION: {
            // without its sensor a lift would run away, so stop instead
            if (sensorFailed()) {
                logEvent(name + " sensor failed");
                return stop();
            }
            float error = target - position();
            if (maxTime > 0) {
                if (std::fabs(error) <= settings.settleRange) maxTime = 0; // made it in time
                else if (now - startTime >= maxTime) {
                    logEvent(name + " moveTo timed out");
                    maxTime = 0;
                    target = position();
                    error = prevError = integral = 0;
                }
            }
            integral += error;
            const float p = (error < 0 && settings.downKP) ? *settings.downKP : settings.kP;
            output(error * p + integral * settings.kI + (error - prevError) * settings.kD + settings.kG);
            prevError = error;
            return;
        }
        default: break;
    }
    if (mode != Mode::HOME && blocked(power)) {
        logEvent(name + " at limit");
        if (mode == Mode::UNTIL) return stop(); // it can't get any closer to its condition
        return output(settings.kG); // hold it up, but go no further
    }
    if (settings.stallStopMs > 0 && power != 0 && stalled(motors)) {
        if (stallStart == 0) stallStart = now;
        else if (now - stallStart > settings.stallStopMs) {
            logEvent(name + " stall stop");
            return stop();
        }
    } else stallStart = 0;
    output(power);
}

// intake
Intake::Intake(std::initializer_list<std::int8_t> ports, IntakeSettings config)
    : Mechanism(ports, config.motor),
      jam(config.antijam) {}

void Intake::hold() {
    stop();
    motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    motors.brake();
}

Mechanism& Intake::intakeUntilDetected(pros::Distance& distance, int mm) {
    return moveUntil([&distance, mm]() { return distance.get() < mm; });
}

void Intake::colorSort(pros::Optical& optical, double minHue, double maxHue, std::uint32_t ejectMs) {
    sorter = &optical;
    hueMin = minHue;
    hueMax = maxHue;
    ejectTime = ejectMs;
}

float Intake::filter(float out) {
    const std::uint32_t now = pros::millis();
    if (out <= 0) {
        jamStart = runStart = 0;
        tries = 0;
        return out;
    }
    if (runStart == 0) runStart = now;
    if (sorter != nullptr && sorter->get_proximity() > 100) {
        const double hue = sorter->get_hue();
        // ranges that wrap past 360 (red) have min > max
        const bool match = hueMin <= hueMax ? (hue >= hueMin && hue <= hueMax) : (hue >= hueMin || hue <= hueMax);
        if (match) ejectUntil = now + ejectTime;
    }
    if (now < ejectUntil) return -127;
    if (!jam || !antijamOn) return out;
    if (now < reverseUntil) return -jam->reverseSpeed;
    if (now - runStart > jam->spinupMs && stalled(motors) && tries < jam->maxTries) {
        if (jamStart == 0) jamStart = now;
        else if (now - jamStart > jam->detectMs) {
            reverseUntil = now + jam->reverseMs;
            runStart = reverseUntil;
            jamStart = 0;
            tries++;
            logEvent(name + " antijam");
        }
    } else {
        jamStart = 0;
        if (!stalled(motors)) tries = 0;
    }
    return out;
}

// piston
Piston::Piston(char port, bool reversed, bool startExtended)
    : out(static_cast<std::uint8_t>(port), startExtended != reversed),
      reversed(reversed),
      state(startExtended) {
    name = std::string("piston_") + port;
    pistons().push_back(this);
}

Piston::Piston(std::uint8_t expander, char port, bool reversed, bool startExtended)
    : out(pros::adi::ext_adi_port_pair_t {expander, port}, startExtended != reversed),
      reversed(reversed),
      state(startExtended) {
    name = "piston_" + std::to_string(expander) + port;
    pistons().push_back(this);
    // several pistons can share one expander
    for (const auto& d : deviceList())
        if (d.first == expander && d.second == pros::DeviceType::adi) return;
    registerDevice(expander, pros::DeviceType::adi);
}

void Piston::set(bool extended) {
    if (extended != state) fires++;
    state = extended;
    out.set_value(extended != reversed);
}

void Piston::pulse(std::uint32_t ms) {
    toggle();
    pros::Task([this, ms]() {
        pros::delay(ms);
        toggle();
    });
}

void Piston::bind(pros::controller_digital_e_t button, pros::controller_id_e_t from) {
    onPress(
        button, [this]() { toggle(); }, from);
}

int Piston::fireCount() { return fires; }

const std::vector<Piston*>& Piston::instances() { return pistons(); }

// claw
Claw::Claw(std::initializer_list<std::int8_t> ports, ClawSettings claw, MechanismSettings settings)
    : Mechanism(ports, settings),
      config(claw) {}

void Claw::open() {
    closed = false;
    armed = false;
    moveFor(config.openMs, config.openSpeed);
}

void Claw::close() {
    closed = true;
    move(config.gripSpeed);
}

bool Claw::hasGrabbed() { return closed && pros::millis() - startTime > 200 && motors.get_efficiency() < 20; }

void Claw::autoClamp(pros::Distance& distance) {
    sensorMm = &distance;
    clampOn = true;
    every([this]() {
        if (!clampOn || pros::competition::is_disabled()) return;
        const bool near = sensorMm->get() <= config.clampMm;
        if (!near) armed = true;
        else if (armed && !closed) close();
    });
}

// flywheel
Flywheel::Flywheel(std::initializer_list<std::int8_t> ports, float gearRatio, FlywheelSettings fly)
    : Mechanism(ports),
      config(fly),
      ratio(gearRatio) {}

void Flywheel::spin(float rpm) {
    LOCK;
    targetRpm = rpm;
    if (rpm == 0) stop();
    else start(Mode::MANUAL);
}

float Flywheel::rpm() { return motors.get_actual_velocity() * ratio; }

void Flywheel::update() {
    if (mode != Mode::MANUAL || pros::competition::is_disabled()) return;
    const float error = targetRpm - rpm();
    float out = config.kS + config.kV * targetRpm / ratio + config.kP * error / ratio;
    if (error > config.readyRange) out += config.boost;
    motors.move(std::clamp(out, 0.0f, 127.0f));
}

void Flywheel::waitUntilReady(std::uint32_t timeoutMs) {
    if (onSchedulerTask()) return; // the flywheel can't spin up while its own task waits
    const std::uint32_t begin = pros::millis();
    while (std::fabs(targetRpm - rpm()) > config.readyRange && pros::millis() - begin < timeoutMs) pros::delay(10);
}

// flipper
void Flipper::flipUntilColor(pros::Optical& optical, double minHue, double maxHue, int maxFlips) {
    for (int i = 0; i < maxFlips; i++) {
        const double hue = optical.get_hue();
        const bool match = minHue <= maxHue ? (hue >= minHue && hue <= maxHue) : (hue >= minHue || hue <= maxHue);
        if (match) return;
        flip();
        wait();
        pros::delay(100);
    }
}

// catapult
Catapult::Catapult(std::initializer_list<std::int8_t> ports, std::int8_t rotationPort, float loadAngle)
    : Mechanism(ports, rotationPort),
      loadAngle(loadAngle) {}

void Catapult::load() {
    moveUntil([this]() { return std::fabs(std::remainder(sensor->get_angle() / 100.0f - loadAngle, 360.0f)) < 4; });
    timeout(2000);
}

void Catapult::fire(std::uint32_t releaseMs) {
    {
        LOCK;
        moveFor(releaseMs);
        reloadNext = autoReload;
    }
    // update() does the reload, so this also works from a button. Autons still wait for the release
    if (onSchedulerTask()) return;
    const std::uint32_t begin = pros::millis();
    while (reloadNext && pros::millis() - begin < releaseMs + 100) pros::delay(10);
}

void Catapult::update() {
    if (reloadNext && mode != Mode::TIMED) reloadNext = false; // stopped, or told to do something else
    if (reloadNext && !pros::competition::is_disabled() && pros::millis() - startTime >= maxTime) {
        reloadNext = false;
        load();
    }
    Mechanism::update();
}

// pto
void PTO::engage() {
    if (engaged()) return;
    if (drive != nullptr)
        for (std::int8_t p : drivePorts) {
            pros::c::motor_move(p, 0);
            drive->erase_port(p);
        }
    piston.extend();
    pros::delay(shiftMs);
    if (mechanism != nullptr)
        for (std::int8_t p : mechanismPorts) mechanism->addMotor(p);
}

void PTO::disengage() {
    if (!engaged()) return;
    if (mechanism != nullptr)
        for (std::int8_t p : mechanismPorts) {
            mechanism->removeMotor(p);
            pros::c::motor_move(p, 0);
        }
    piston.retract();
    pros::delay(shiftMs);
    if (drive != nullptr)
        for (std::int8_t p : drivePorts) {
            pros::Motor motor(p);
            drive->append(motor);
        }
}
} // namespace echo
