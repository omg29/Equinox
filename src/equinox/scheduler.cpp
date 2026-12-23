#include <memory>
#include <mutex>
#include <vector>
#include "pros/rtos.hpp"
#include "equinox/scheduler.hpp"

namespace {
// function locals, so global mechanisms can register safely before main
pros::Mutex& listMutex() {
    static pros::Mutex m;
    return m;
}

std::vector<std::function<void()>>& jobs() {
    static std::vector<std::function<void()>> list;
    return list;
}

pros::Task* task = nullptr;

std::vector<std::function<void()>>& setups() {
    static std::vector<std::function<void()>> list;
    return list;
}

void run() {
    std::uint32_t now = pros::millis();
    while (true) {
        std::vector<std::function<void()>> copy;
        {
            std::lock_guard<pros::Mutex> lock(listMutex());
            copy = jobs();
        }
        for (auto& job : copy) job();
        pros::Task::delay_until(&now, 10);
    }
}
} // namespace

void equinox::every(std::function<void()> fn) {
    std::lock_guard<pros::Mutex> lock(listMutex());
    jobs().push_back(fn);
}

namespace {
pros::Mutex eventMutex;
std::string events;
} // namespace

void equinox::logEvent(const std::string& text) {
    std::lock_guard<pros::Mutex> lock(eventMutex);
    if (events.size() > 2000) return; // nothing is reading them
    if (events.find(text) != std::string::npos) return; // don't repeat within one row
    if (!events.empty()) events += "; ";
    events += text;
}

std::string equinox::takeEvents() {
    std::lock_guard<pros::Mutex> lock(eventMutex);
    std::string out;
    out.swap(events);
    return out;
}

equinox::onStart::onStart(std::function<void()> fn) { setups().push_back(fn); }

void equinox::onPress(pros::controller_digital_e_t button, std::function<void()> action) {
    when(
        [button]() {
            return !pros::competition::is_autonomous() && !pros::competition::is_disabled() &&
                   pros::Controller(pros::E_CONTROLLER_MASTER).get_digital(button);
        },
        action);
}

void equinox::start() {
    if (task != nullptr) return;
    for (auto& setup : setups()) setup();
    task = new pros::Task(run, "equinox");
}

void equinox::when(std::function<bool()> condition, std::function<void()> action) {
    auto last = std::make_shared<bool>(false);
    every([=]() {
        const bool now = condition();
        if (now && !*last) action();
        *last = now;
    });
}

bool equinox::onSchedulerTask() {
    return task != nullptr && pros::c::task_get_current() == static_cast<pros::task_t>(*task);
}
