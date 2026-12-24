#include <algorithm>
#include <memory>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <mutex>
#include "pros/distance.h"
#include "pros/imu.h"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/screen.hpp"
#include "echo/tools.hpp"

namespace {
constexpr int HOT = 55; // celsius
constexpr int ROWS = 9; // metric lines per screen page

pros::Mutex statusMutex;
std::string status;
bool dashboardOn = false;

std::string getStatus() {
    std::lock_guard<pros::Mutex> lock(statusMutex);
    return status;
}

std::string format(const char* fmt, ...) {
    char text[64];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);
    return text;
}

/** hottest motor on the robot, and its port */
std::pair<int, int> hottest() {
    std::pair<int, int> worst {0, 0};
    for (const auto& [port, type] : echo::deviceList()) {
        if (type != pros::DeviceType::motor) continue;
        const double t = pros::c::motor_get_temperature(port);
        if (std::isfinite(t) && t > worst.first) worst = {static_cast<int>(t), port};
    }
    return worst;
}

std::vector<std::string> metrics(echo::Bot& bot) {
    const echo::Pose p = bot.rawPose();
    const echo::Bot::Stats s = bot.stats();
    std::vector<std::string> lines;
    lines.push_back(format("x %.1f  y %.1f  heading %.1f", p.x, p.y, p.theta));
    lines.push_back(format("battery %.0f%%  %.1fV", pros::c::battery_get_capacity(),
                           pros::c::battery_get_voltage() / 1000.0));
    lines.push_back(format("motion %d %s  error %.1f", s.motion, s.running ? "running" : "idle", s.error));
    lines.push_back(format("drive cmd L %.0f  R %.0f", s.leftPower, s.rightPower));
    for (const auto& [port, type] : echo::deviceList()) {
        if (type == pros::DeviceType::motor)
            lines.push_back(format("motor %2d  %4.0frpm %5dmA %3.0fC", port, pros::c::motor_get_actual_velocity(port),
                                   static_cast<int>(pros::c::motor_get_current_draw(port)),
                                   pros::c::motor_get_temperature(port)));
        else if (type == pros::DeviceType::distance)
            lines.push_back(format("distance %d  %dmm", port, static_cast<int>(pros::c::distance_get(port))));
    }
    for (echo::Mechanism* m : echo::Mechanism::instances()) {
        const echo::Mechanism::Stats ms = m->stats();
        lines.push_back(format("%s  pos %.0f  target %.0f", m->name.c_str(), ms.position, ms.target));
    }
    for (echo::Piston* piston : echo::Piston::instances())
        lines.push_back(format("%s  %s", piston->name.c_str(), piston->isExtended() ? "out" : "in"));
    return lines;
}
} // namespace

namespace echo {
void setStatus(const std::string& text) {
    {
        std::lock_guard<pros::Mutex> lock(statusMutex);
        status = text;
    }
    logEvent(text);
    if (!dashboardOn) pros::Controller(pros::E_CONTROLLER_MASTER).set_text(0, 0, text);
}

void startDashboard(Bot& bot, const Options& options) {
    const bool controller = options.controllerDashboard, screen = options.brainScreen;
    dashboardOn = controller;
    if (!controller && !screen) return;
    pros::Task([&bot, controller, screen]() {
        pros::Controller master(pros::E_CONTROLLER_MASTER);
        int tick = 0, line = 0, page = 0, warned = 0;
        bool wasDown = false;
        while (true) {
            // the controller only takes one line per update, so rotate through them
            if (controller && tick % 3 == 0) {
                const auto [temp, port] = hottest();
                if (temp >= HOT && port != warned) {
                    master.rumble("- -");
                    warned = port;
                } else if (line == 0) {
                    master.print(0, 0, "%dC m%d  bat %.0f%%   ", temp, port, pros::c::battery_get_capacity());
                } else if (line == 1) {
                    AutonSelector* s = activeSelector();
                    master.print(1, 0, "%-15.15s", s == nullptr ? "" : s->selected().c_str());
                } else {
                    const std::string text = temp >= HOT ? format("HOT motor %d", port) : getStatus();
                    master.print(2, 0, "%-15.15s", text.c_str());
                }
                line = (line + 1) % 3;
            }
            if (screen) {
                const auto touch = pros::screen::touch_status();
                const bool down =
                    touch.touch_status == pros::E_TOUCH_PRESSED || touch.touch_status == pros::E_TOUCH_HELD;
                bool redraw = tick == 0;
                if (down && !wasDown) {
                    AutonSelector* s = activeSelector();
                    const bool locked = pros::competition::is_connected() && !pros::competition::is_disabled();
                    // top strip picks the auton, the rest of the screen turns the page
                    if (touch.y < 40) {
                        if (s != nullptr && !locked) s->step(touch.x > 240 ? 1 : -1);
                    } else page++;
                    redraw = true;
                }
                wasDown = down;
                if (redraw) pros::screen::erase();
                if (redraw || tick % 4 == 0) {
                    const std::vector<std::string> lines = metrics(bot);
                    const int pages = std::max(1, static_cast<int>((lines.size() + ROWS - 1) / ROWS));
                    page %= pages;
                    AutonSelector* s = activeSelector();
                    pros::screen::print(pros::E_TEXT_MEDIUM, 10, 10, "< %-18.18s >   page %d/%d",
                                        s == nullptr ? "no auton" : s->selected().c_str(), page + 1, pages);
                    for (int row = 0; row < ROWS; row++) {
                        const std::size_t i = page * ROWS + row;
                        pros::screen::print(pros::E_TEXT_MEDIUM, 10, 44 + row * 21, "%-44.44s",
                                            i < lines.size() ? lines[i].c_str() : "");
                    }
                }
            }
            tick++;
            pros::delay(50);
        }
    });
}
} // namespace echo
