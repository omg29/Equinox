#include <memory>
#include <mutex>
#include <utility>
#include <vector>
#include "pros/rtos.hpp"
#include "echo/scheduler.hpp"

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

void echo::every(std::function<void()> fn) {
    std::lock_guard<pros::Mutex> lock(listMutex());
    jobs().push_back(fn);
}

namespace {
pros::Mutex eventMutex;
std::string events;
} // namespace

void echo::logEvent(const std::string& text) {
    std::lock_guard<pros::Mutex> lock(eventMutex);
    if (events.size() > 2000) return; // nothing is reading them
    if (events.find(text) != std::string::npos) return; // don't repeat within one row
    if (!events.empty()) events += "; ";
    events += text;
}

std::string echo::takeEvents() {
    std::lock_guard<pros::Mutex> lock(eventMutex);
    std::string out;
    out.swap(events);
    return out;
}

echo::onStart::onStart(std::function<void()> fn) { setups().push_back(fn); }

namespace {
std::vector<std::pair<int, int>>& claimed() { // controller, button
    static std::vector<std::pair<int, int>> list;
    return list;
}

std::string clashes;
} // namespace

void echo::claimButton(pros::controller_digital_e_t button, pros::controller_id_e_t from) {
    static const char* const names[] = {"L1", "L2", "R1", "R2", "UP", "DOWN", "LEFT", "RIGHT", "X", "B", "Y", "A"};
    const std::pair<int, int> claim {from, button};
    for (const auto& c : claimed())
        if (c == claim)
            clashes += std::string(from == pros::E_CONTROLLER_PARTNER ? "partner " : "") +
                       names[button - pros::E_CONTROLLER_DIGITAL_L1] + " ";
    claimed().push_back(claim);
}

std::string echo::buttonClashes() { return clashes; }

void echo::onPress(pros::controller_digital_e_t button, std::function<void()> action, pros::controller_id_e_t from) {
    claimButton(button, from);
    when(
        [button, from]() {
            return !pros::competition::is_autonomous() && !pros::competition::is_disabled() &&
                   pros::Controller(from).get_digital(button);
        },
        action);
}

void echo::start() {
    if (task != nullptr) return;
    for (auto& setup : setups()) setup();
    task = new pros::Task(run, "echo");
}

void echo::when(std::function<bool()> condition, std::function<void()> action) {
    auto last = std::make_shared<bool>(false);
    every([=]() {
        const bool now = condition();
        if (now && !*last) action();
        *last = now;
    });
}

bool echo::onSchedulerTask() {
    return task != nullptr && pros::c::task_get_current() == static_cast<pros::task_t>(*task);
}
