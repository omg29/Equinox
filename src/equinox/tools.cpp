#include <algorithm>
#include <cmath>
#include <cstdio>
#include "pros/device.hpp"
#include "pros/screen.hpp"
#include "equinox/tools.hpp"
#include "equinox/chassis/odom.hpp"
#include "pros/distance.h"
#include "pros/misc.h"
#include "pros/motors.h"

namespace {
int generation = 0; // bumping this cancels the running sequence
} // namespace

namespace equinox {
// distance reset
DistanceReset::DistanceReset(Bot& bot, std::vector<WallSensor> sensors, ResetSettings settings)
    : bot(bot),
      sensors(sensors),
      settings(settings) {
    for (const WallSensor& s : sensors) registerDevice(s.port, pros::DeviceType::distance);
    every([this]() {
        if (correcting && !pros::competition::is_disabled()) reset(gain);
    });
}

int DistanceReset::reset(float blend) {
    Pose pose = bot.pose();
    const float h = pose.theta * M_PI / 180;
    float x = pose.x, y = pose.y;
    int used = 0;
    for (const WallSensor& s : sensors) {
        const std::int32_t mm = pros::c::distance_get(s.port);
        if (mm <= 0 || mm >= 9999) continue;
        if (mm > 200 && pros::c::distance_get_confidence(s.port) < settings.minConfidence) continue;
        const float angle = pose.theta + s.facing;
        const float off = std::fabs(std::remainder(angle, 90.0f));
        if (off > settings.maxAngle) continue;
        const float d = mm / 25.4f;
        const float a = angle * M_PI / 180;
        const bool alongX = std::fabs(std::sin(a)) > std::fabs(std::cos(a));
        const float dir = alongX ? std::sin(a) : std::cos(a);
        const float offset = alongX ? s.x * std::cos(h) + s.y * std::sin(h) : -s.x * std::sin(h) + s.y * std::cos(h);
        const float found = std::copysign(settings.halfField, dir) - d * dir - offset;
        float& value = alongX ? x : y;
        if (std::fabs(found - value) > settings.maxJump) continue;
        value += (found - value) * blend;
        used++;
    }
    // field coordinates, so skip mirroring
    if (used > 0) setPose(Pose(x, y, pose.theta), false);
    if (blend >= 1) logEvent("distance reset used " + std::to_string(used) + " sensors");
    return used;
}

void DistanceReset::continuous(bool enabled, float blend) {
    correcting = enabled;
    gain = blend;
}

// sequences
Sequence& Sequence::step(std::function<void()> action) {
    steps.push_back({action, nullptr, 0});
    return *this;
}

Sequence& Sequence::delay(std::uint32_t ms) {
    steps.push_back({nullptr, nullptr, ms});
    return *this;
}

Sequence& Sequence::until(std::function<bool()> condition, std::uint32_t timeoutMs) {
    steps.push_back({nullptr, condition, timeoutMs});
    return *this;
}

void Sequence::run() {
    const int mine = ++generation;
    const std::uint8_t state = pros::competition::get_status();
    pros::Task([this, mine, state]() {
        auto alive = [&]() { return mine == generation && state == pros::competition::get_status(); };
        for (const Step& s : steps) {
            if (!alive()) return;
            if (s.action) s.action();
            const std::uint32_t begin = pros::millis();
            while (alive() && pros::millis() - begin < s.ms && !(s.condition && s.condition())) pros::delay(10);
        }
    });
}

void Sequence::bind(pros::controller_digital_e_t button) {
    onPress(button, [this]() { run(); });
}

void Sequence::cancel() { generation++; }

void bindEmergencyCancel(Bot& bot, pros::controller_digital_e_t button) {
    claimButton(button);
    when([button]() { return pros::Controller(pros::E_CONTROLLER_MASTER).get_digital(button); },
         [&bot]() {
             Sequence::cancel();
             bot.cancel();
             Mechanism::stopAll();
         });
}

void init(Chassis& chassis, Bot& bot) {
    start();
    chassis.calibrate();
    StartupCheck().run(); // after calibrate, so its messages aren't covered
    startLogging(bot);
}

// startup check
bool StartupCheck::run() {
    std::string bad;
    const auto& list = deviceList();
    for (std::size_t i = 0; i < list.size(); i++) {
        const auto& [port, type] = list[i];
        bool used = false;
        for (std::size_t j = 0; j < i; j++) used = used || list[j].first == port;
        if (used) bad += std::to_string(port) + "(used twice) ";
        else if (pros::Device::get_plugged_type(port) != type) bad += std::to_string(port) + " ";
    }
    if (!buttonClashes().empty()) bad += "button " + buttonClashes();
    if (bad.empty()) return true;
    std::printf("Check ports: %s\n", bad.c_str());
    logEvent("check ports " + bad);
    pros::Controller master(pros::E_CONTROLLER_MASTER);
    master.rumble("---");
    pros::delay(60); // the controller only accepts one update every 50ms
    master.set_text(0, 0, "Port " + bad);
    return false;
}

// auton selector
void AutonSelector::add(const std::string& name, std::function<void()> route) { routes.push_back({name, route}); }

void AutonSelector::draw() {
    pros::screen::erase();
    pros::screen::print(pros::E_TEXT_LARGE, 3, "< %s >", routes[index].first.c_str());
}

void AutonSelector::start() {
    if (routes.empty()) return;
    draw();
    auto wasDown = std::make_shared<bool>(false);
    every([this, wasDown]() {
        if (!pros::competition::is_disabled()) return;
        const auto touch = pros::screen::touch_status();
        const bool down = touch.touch_status == pros::E_TOUCH_PRESSED || touch.touch_status == pros::E_TOUCH_HELD;
        if (down && !*wasDown) {
            index = (index + (touch.x > 240 ? 1 : routes.size() - 1)) % routes.size();
            draw();
        }
        *wasDown = down;
    });
}

void AutonSelector::run() {
    if (!routes.empty()) routes[index].second();
}

// route sections
Route& Route::section(const std::string& name, float x, float y, float heading, std::function<void()> body) {
    sections.push_back({name, x, y, heading, body});
    return *this;
}

void Route::run(Bot& bot, const std::string& from) {
    bool running = from.empty();
    for (std::size_t i = 0; i < sections.size(); i++) {
        const Section& s = sections[i];
        if (!running && s.name != from) continue;
        if (i == 0 || (!running && s.name == from)) bot.setPose(s.x, s.y, s.heading);
        running = true;
        s.body();
        bot.wait();
    }
}

// tuner
Tuner& Tuner::add(const std::string& name, float& value, float step) {
    items.push_back({name, &value, step});
    return *this;
}

void Tuner::start() {
    if (items.empty()) return;
    pros::Task([this]() {
        pros::Controller master(pros::E_CONTROLLER_MASTER);
        while (true) {
            if (!pros::competition::is_connected()) { // never tune during a match
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
                    index = (index + items.size() - 1) % items.size();
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) index = (index + 1) % items.size();
                Item& item = items[index];
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) *item.value += item.step;
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) *item.value -= item.step;
                master.print(0, 0, "%s %.2f    ", item.name.c_str(), *item.value);
            }
            pros::delay(60);
        }
    });
}

// logging
bool startLogging(Bot& bot, std::uint32_t periodMs) {
    if (!pros::c::usd_is_installed()) return false;
    // never overwrite an old run
    FILE* file = nullptr;
    for (int i = 1; i < 1000 && file == nullptr; i++) {
        char path[32];
        std::snprintf(path, sizeof(path), "/usd/run%03d.csv", i);
        FILE* old = std::fopen(path, "r");
        if (old != nullptr) std::fclose(old);
        else file = std::fopen(path, "w");
    }
    if (file == nullptr) return false;

    std::vector<std::int8_t> ports = bot.motorPorts();
    for (std::int8_t& p : ports) p = std::abs(p);
    const std::vector<Mechanism*> mechs = Mechanism::instances();

    std::fputs("ms,mode,battery_pct,battery_mv,x,y,heading,motion,running,target_x,target_y,error,left_cmd,right_cmd,"
               "stick_y,stick_x", file);
    for (int p : ports) std::fprintf(file, ",m%d_rpm,m%d_ma,m%d_temp", p, p, p);
    for (Mechanism* m : mechs) {
        const char* n = m->name.c_str();
        std::fprintf(file, ",%s_pos,%s_target,%s_cmd,%s_mode,%s_ma,%s_temp", n, n, n, n, n, n);
    }
    const std::vector<Piston*> pistons = Piston::instances();
    for (Piston* p : pistons) std::fprintf(file, ",%s", p->name.c_str());
    std::vector<int> distances;
    for (const auto& [port, type] : deviceList())
        if (type == pros::DeviceType::distance) distances.push_back(port);
    for (int p : distances) std::fprintf(file, ",dist%d_mm", p);
    std::fputs(",event\n", file);

    pros::Task([=, &bot]() {
        pros::Controller master(pros::E_CONTROLLER_MASTER);
        std::vector<bool> missing(ports.size(), false);
        std::uint32_t now = pros::millis(), flushed = now;
        int lastMode = -1;
        while (true) {
            const int mode = pros::competition::is_disabled() ? 0 : pros::competition::is_autonomous() ? 1 : 2;
            const Pose pose = bot.pose();
            const Bot::Stats s = bot.stats();
            std::fprintf(file, "%u,%d,%.0f,%d,%.2f,%.2f,%.2f,%d,%d,%.2f,%.2f,%.2f,%.0f,%.0f,%d,%d",
                         static_cast<unsigned>(pros::millis()), mode, pros::c::battery_get_capacity(),
                         static_cast<int>(pros::c::battery_get_voltage()), pose.x, pose.y, pose.theta, s.motion,
                         s.running, s.targetX, s.targetY, s.error, s.leftPower, s.rightPower,
                         static_cast<int>(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)),
                         static_cast<int>(master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)));
            for (std::size_t i = 0; i < ports.size(); i++) {
                const int p = ports[i];
                const bool gone = pros::Device::get_plugged_type(p) != pros::DeviceType::motor;
                if (gone != missing[i]) logEvent("drive motor " + std::to_string(p) + (gone ? " LOST" : " back"));
                missing[i] = gone;
                std::fprintf(file, ",%.0f,%d,%.0f", pros::c::motor_get_actual_velocity(p),
                             static_cast<int>(pros::c::motor_get_current_draw(p)), pros::c::motor_get_temperature(p));
            }
            for (Mechanism* m : mechs) {
                const Mechanism::Stats ms = m->stats();
                std::fprintf(file, ",%.1f,%.1f,%.0f,%d,%d,%.0f", ms.position, ms.target, ms.output, ms.mode, ms.current,
                             ms.temp);
            }
            for (Piston* p : pistons) std::fprintf(file, ",%d", p->isExtended());
            for (int p : distances) std::fprintf(file, ",%d", static_cast<int>(pros::c::distance_get(p)));
            if (mode != lastMode) logEvent(mode == 0 ? "disabled" : mode == 1 ? "autonomous" : "driver");
            lastMode = mode;
            std::fprintf(file, ",%s\n", takeEvents().c_str());
            // flush once a second, so pulling power loses very little
            if (pros::millis() - flushed >= 1000) {
                std::fflush(file);
                flushed = pros::millis();
            }
            pros::Task::delay_until(&now, periodMs);
        }
    });
    return true;
}
} // namespace equinox
