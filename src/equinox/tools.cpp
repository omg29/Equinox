#include <algorithm>
#include <cmath>
#include <cstdio>
#include "pros/device.hpp"
#include "pros/screen.hpp"
#include "equinox/tools.hpp"
#include "equinox/chassis/odom.hpp"
#include "pros/distance.h"

namespace {
int generation = 0; // bumping this cancels the running sequence
} // namespace

namespace equinox {
// distance reset
DistanceReset::DistanceReset(Bot& bot, std::vector<WallSensor> sensors, ResetSettings settings)
    : bot(bot),
      sensors(sensors),
      settings(settings) {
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
    when(
        [button]() {
            return !pros::competition::is_autonomous() &&
                   pros::Controller(pros::E_CONTROLLER_MASTER).get_digital(button);
        },
        [this]() { run(); });
}

void Sequence::cancel() { generation++; }

void bindEmergencyCancel(Bot& bot, pros::controller_digital_e_t button) {
    when([button]() { return pros::Controller(pros::E_CONTROLLER_MASTER).get_digital(button); },
         [&bot]() {
             Sequence::cancel();
             bot.cancel();
             Mechanism::stopAll();
         });
}

// startup check
StartupCheck& StartupCheck::expect(std::int8_t port, pros::DeviceType type) {
    list.push_back({static_cast<std::int8_t>(std::abs(port)), type});
    return *this;
}

StartupCheck& StartupCheck::motors(const std::vector<std::int8_t>& ports) {
    for (std::int8_t port : ports) expect(port, pros::DeviceType::motor);
    return *this;
}

bool StartupCheck::run() {
    std::string bad;
    for (const auto& [port, type] : list)
        if (pros::Device::get_plugged_type(port) != type) bad += std::to_string(port) + " ";
    if (bad.empty()) return true;
    pros::Controller master(pros::E_CONTROLLER_MASTER);
    master.rumble("---");
    pros::delay(60); // the controller only accepts one update every 50ms
    master.set_text(0, 0, "Check port " + bad);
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
void startLogging(Bot& bot, pros::MotorGroup& left, pros::MotorGroup& right, const char* path) {
    FILE* file = std::fopen(path, "w");
    if (file == nullptr) return; // no SD card
    std::fputs("ms,x,y,heading,temp\n", file);
    pros::Task([&bot, &left, &right, file]() {
        int lines = 0;
        while (true) {
            const Pose p = bot.pose();
            double temp = 0;
            for (double t : left.get_temperature_all()) temp = std::max(temp, t);
            for (double t : right.get_temperature_all()) temp = std::max(temp, t);
            std::fprintf(file, "%u,%.2f,%.2f,%.2f,%.0f\n", static_cast<unsigned>(pros::millis()), p.x, p.y, p.theta,
                         temp);
            if (++lines % 20 == 0) std::fflush(file);
            pros::delay(50);
        }
    });
}
} // namespace equinox
