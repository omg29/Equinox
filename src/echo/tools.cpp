#include <algorithm>
#include <memory>
#include <cmath>
#include <cstdio>
#include "pros/device.hpp"
#include "pros/screen.hpp"
#include "echo/tools.hpp"
#include "echo/chassis/odom.hpp"
#include "pros/distance.h"
#include "pros/misc.h"
#include "pros/motors.h"
#include "saved.hpp"

namespace {
int generation = 0; // bumping this cancels the running sequence
echo::AutonSelector* selector = nullptr;
bool screenOwned = false; // the dashboard draws the selector when true
} // namespace

namespace echo {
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
    if (!bot.hasFieldPose()) {
        if (blend >= 1) logEvent("distance reset skipped, call setFieldPose first");
        return 0;
    }
    const Pose pose = bot.fieldPose();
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
    if (used > 0) bot.correctFieldPosition(x, y);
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

void Sequence::bind(pros::controller_digital_e_t button, pros::controller_id_e_t from) {
    onPress(
        button, [this]() { run(); }, from);
}

void Sequence::cancel() { generation++; }

AutonSelector* activeSelector() { return selector; }

void init(Chassis& chassis, Bot& bot, Options options) {
    start();
    screenOwned = options.brainScreen;
    chassis.calibrate();
    startDashboard(bot, options);
    StartupCheck().run(); // after calibrate, so its messages aren't covered
    if (options.logging) startLogging(bot);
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
    pros::Controller(pros::E_CONTROLLER_MASTER).rumble("---");
    pros::delay(60); // the controller only accepts one update every 50ms
    setStatus("Port " + bad);
    return false;
}

// auton selector
void AutonSelector::add(const std::string& name, std::function<void()> route) { routes.push_back({name, route}); }

void AutonSelector::draw() {
    if (screenOwned) return;
    pros::screen::erase();
    pros::screen::print(pros::E_TEXT_LARGE, 3, "< %s >", routes[index].first.c_str());
}

void AutonSelector::step(int direction) {
    if (routes.empty()) return;
    index = (index + routes.size() + direction) % routes.size();
    saveText("auton", routes[index].first);
    draw();
}

void AutonSelector::start() {
    if (routes.empty()) return;
    selector = this;
    const std::string saved = savedText("auton"); // what was picked before the restart
    for (std::size_t i = 0; i < routes.size(); i++)
        if (routes[i].first == saved) index = i;
    draw();
    auto wasDown = std::make_shared<bool>(false);
    every([this, wasDown]() {
        // never change routes in the middle of a match
        if (screenOwned || (pros::competition::is_connected() && !pros::competition::is_disabled())) return;
        const auto touch = pros::screen::touch_status();
        const bool down = touch.touch_status == pros::E_TOUCH_PRESSED || touch.touch_status == pros::E_TOUCH_HELD;
        if (down && !*wasDown) step(touch.x > 240 ? 1 : -1);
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
        bot.waitUntilDone();
    }
}

// tuner
Tuner& Tuner::add(const std::string& name, float& value, float step) {
    items.push_back({name, &value, step});
    return *this;
}

void Tuner::start() {
    if (items.empty()) return;
    for (Item& item : items) *item.value = savedGains("tuner " + item.name, {*item.value})[0];
    pros::Task([this]() {
        pros::Controller master(pros::E_CONTROLLER_MASTER);
        while (true) {
            if (!pros::competition::is_connected()) { // never tune during a match
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
                    index = (index + items.size() - 1) % items.size();
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) index = (index + 1) % items.size();
                Item& item = items[index];
                const float before = *item.value;
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) *item.value += item.step;
                if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) *item.value -= item.step;
                if (*item.value != before) saveGains("tuner " + item.name, {*item.value});
                setStatus(item.name + " " + std::to_string(*item.value).substr(0, 6));
            }
            pros::delay(60);
        }
    });
}
} // namespace echo
