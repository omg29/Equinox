#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <set>
#include "echo/chassis/odom.hpp"
#include "echo/telemetry.hpp"
#include "echo/tools.hpp"
#include "pros/distance.h"
#include "pros/imu.h"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/optical.h"
#include "pros/rotation.h"
#include "saved.hpp"

namespace {
std::vector<std::pair<std::string, std::function<float()>>> values;

/** @brief a name that can't break the file */
std::string clean(std::string name) {
    for (char& c : name)
        if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_' && c != '-' && c != ' ') c = '_';
    return name;
}

/** @brief add a number. PROS returns infinity or PROS_ERR for a missing device, which leaves the cell empty */
void put(std::string& row, double value, int decimals = 0) {
    row += ',';
    if (!std::isfinite(value) || value == PROS_ERR || value == PROS_ERR_F) return;
    static constexpr int powers[] = {1, 10, 100, 1000};
    long long fixed = std::llround(value * powers[decimals]);
    if (fixed < 0) row += '-';
    fixed = std::llabs(fixed);
    char digits[24];
    row.append(digits, std::to_chars(digits, digits + sizeof(digits), fixed / powers[decimals]).ptr);
    if (decimals == 0) return;
    row += '.';
    const auto end = std::to_chars(digits, digits + sizeof(digits), fixed % powers[decimals]).ptr;
    row.append(decimals - (end - digits), '0');
    row.append(digits, end);
}

/** @brief one or more columns, and the code that fills them in */
struct Column {
        std::string header;
        std::function<void(std::string&)> write;
};

void controllerColumns(std::vector<Column>& columns, pros::controller_id_e_t id, const std::string& c) {
    columns.push_back({"," + c + "_lx," + c + "_ly," + c + "_rx," + c + "_ry," + c + "_buttons", [id](std::string& row) {
                           if (pros::c::controller_is_connected(id) != 1) {
                               row += ",,,,,";
                               return;
                           }
                           for (auto stick : {pros::E_CONTROLLER_ANALOG_LEFT_X, pros::E_CONTROLLER_ANALOG_LEFT_Y,
                                              pros::E_CONTROLLER_ANALOG_RIGHT_X, pros::E_CONTROLLER_ANALOG_RIGHT_Y})
                               put(row, pros::c::controller_get_analog(id, stick));
                           // one bit per button, L1 first and A last
                           int buttons = 0;
                           for (int b = pros::E_CONTROLLER_DIGITAL_L1; b <= pros::E_CONTROLLER_DIGITAL_A; b++)
                               if (pros::c::controller_get_digital(id, static_cast<pros::controller_digital_e_t>(b)) == 1)
                                   buttons |= 1 << (b - pros::E_CONTROLLER_DIGITAL_L1);
                           put(row, buttons);
                       }});
}

void deviceColumns(std::vector<Column>& columns) {
    std::set<int> seen;
    for (const auto& [port, type] : echo::deviceList()) {
        if (!seen.insert(port).second) continue;
        const std::string n = std::to_string(port);
        const int p = port;
        switch (type) {
            case pros::DeviceType::motor:
                columns.push_back({",m" + n + "_rpm,m" + n + "_ma,m" + n + "_temp,m" + n + "_mv", [p](std::string& row) {
                                       put(row, pros::c::motor_get_actual_velocity(p));
                                       put(row, pros::c::motor_get_current_draw(p));
                                       put(row, pros::c::motor_get_temperature(p));
                                       put(row, pros::c::motor_get_voltage(p));
                                   }});
                break;
            case pros::DeviceType::distance:
                columns.push_back({",dist" + n + "_mm,dist" + n + "_conf", [p](std::string& row) {
                                       put(row, pros::c::distance_get(p));
                                       put(row, pros::c::distance_get_confidence(p));
                                   }});
                break;
            case pros::DeviceType::optical:
                columns.push_back({",optical" + n + "_hue,optical" + n + "_near", [p](std::string& row) {
                                       put(row, pros::c::optical_get_hue(p));
                                       put(row, pros::c::optical_get_proximity(p));
                                   }});
                break;
            case pros::DeviceType::rotation:
                columns.push_back({",rotation" + n + "_deg", [p](std::string& row) {
                                       const std::int32_t centidegrees = pros::c::rotation_get_position(p);
                                       put(row, centidegrees == PROS_ERR ? NAN : centidegrees / 100.0, 1);
                                   }});
                break;
            case pros::DeviceType::imu:
                columns.push_back({",imu" + n + "_deg,imu" + n + "_pitch,imu" + n + "_roll,imu" + n + "_ax,imu" + n +
                                       "_ay,imu" + n + "_az",
                                   [p](std::string& row) {
                                       put(row, pros::c::imu_get_rotation(p), 1);
                                       put(row, pros::c::imu_get_pitch(p), 1);
                                       put(row, pros::c::imu_get_roll(p), 1);
                                       const auto g = pros::c::imu_get_accel(p);
                                       put(row, g.x, 2);
                                       put(row, g.y, 2);
                                       put(row, g.z, 2);
                                   }});
                break;
            default: break;
        }
    }
}

std::vector<Column> allColumns(echo::Bot& bot) {
    using namespace echo;
    std::vector<Column> columns;
    columns.push_back({",mode,battery_pct,battery_mv,battery_ma,battery_temp", [](std::string& row) {
                           put(row, pros::competition::is_disabled() ? 0 : pros::competition::is_autonomous() ? 1 : 2);
                           put(row, pros::c::battery_get_capacity());
                           put(row, pros::c::battery_get_voltage());
                           put(row, pros::c::battery_get_current());
                           put(row, pros::c::battery_get_temperature());
                       }});
    columns.push_back({",x,y,heading,field_x,field_y,field_heading,speed,turn_speed", [&bot](std::string& row) {
                           const Pose pose = bot.rawPose();
                           const Pose field = bot.hasFieldPose() ? bot.fieldPose() : Pose(NAN, NAN, NAN);
                           const Pose speed = getLocalSpeed();
                           for (const Pose& p : {pose, field}) {
                               put(row, p.x, 2);
                               put(row, p.y, 2);
                               put(row, p.theta, 2);
                           }
                           put(row, speed.y, 1);
                           put(row, speed.theta, 1);
                       }});
    columns.push_back({",motion,running,target_x,target_y,error,left_cmd,right_cmd", [&bot](std::string& row) {
                           const Bot::Stats s = bot.stats();
                           put(row, s.motion);
                           put(row, s.running);
                           put(row, s.targetX, 2);
                           put(row, s.targetY, 2);
                           put(row, s.error, 2);
                           put(row, s.leftPower);
                           put(row, s.rightPower);
                       }});
    controllerColumns(columns, pros::E_CONTROLLER_MASTER, "c1");
    controllerColumns(columns, pros::E_CONTROLLER_PARTNER, "c2");
    for (Mechanism* m : Mechanism::instances()) {
        const std::string n = "," + clean(m->name);
        columns.push_back({n + "_pos" + n + "_target" + n + "_cmd" + n + "_mode" + n + "_ma" + n + "_temp",
                           [m](std::string& row) {
                               const Mechanism::Stats s = m->stats();
                               put(row, s.position, 1);
                               put(row, s.target, 1);
                               put(row, s.output);
                               put(row, s.mode);
                               put(row, s.current);
                               put(row, s.temp);
                           }});
    }
    for (Piston* p : Piston::instances())
        columns.push_back({"," + clean(p->name), [p](std::string& row) { put(row, p->isExtended()); }});
    deviceColumns(columns);
    for (const auto& [name, value] : values)
        columns.push_back({"," + clean(name), [value](std::string& row) { put(row, value(), 3); }});
    return columns;
}

/** @brief note when a device drops out or comes back. Ones that were never there are up to the startup check */
void watchPorts(std::vector<bool>& gone) {
    const auto& list = echo::deviceList();
    const bool first = gone.empty();
    gone.resize(list.size());
    for (std::size_t i = 0; i < list.size(); i++) {
        const bool now = pros::Device::get_plugged_type(list[i].first) != list[i].second;
        if (!first && now != gone[i]) echo::logEvent("port " + std::to_string(list[i].first) + (now ? " LOST" : " back"));
        gone[i] = now;
    }
}
} // namespace

namespace echo {
RobotModel& robotModel() {
    static RobotModel model;
    return model;
}

RobotModel& RobotModel::body(float width, float length, float height) {
    size[0] = width;
    size[1] = length;
    size[2] = height;
    return *this;
}

RobotModel& RobotModel::add(Mechanism* mechanism, Piston* piston, const char* kind, PartShape shape) {
    parts.push_back({mechanism, piston, kind, shape});
    return *this;
}

std::string RobotModel::json() const {
    auto number = [](float value) {
        char text[24];
        std::snprintf(text, sizeof(text), "%.4g", std::isfinite(value) ? value : 0.0f);
        return std::string(text);
    };
    std::string out = "{\"echo\":1,\"body\":[" + number(size[0]) + "," + number(size[1]) + "," + number(size[2]) +
                      "],\"parts\":[";
    std::string separator;
    for (const Part& p : parts) {
        const std::string name = clean(p.mechanism ? p.mechanism->name : p.piston->name);
        out += separator + "{\"id\":\"" + name + "\",\"piston\":" + (p.piston ? "true" : "false") + ",\"kind\":\"" +
               p.kind + "\",\"shape\":[";
        const PartShape& s = p.shape;
        for (float value : {s.x, s.y, s.z, s.length, s.width, s.angle, s.scale}) out += number(value) + ",";
        out.back() = ']';
        out += ",\"on\":\"" + clean(s.on) + "\"}";
        separator = ",";
    }
    // parts without a shape are still listed, so the viewer can guess one
    auto modelled = [this](const void* part) {
        return std::any_of(parts.begin(), parts.end(),
                           [part](const Part& p) { return p.mechanism == part || p.piston == part; });
    };
    for (Mechanism* m : Mechanism::instances()) {
        if (modelled(m)) continue;
        const bool spins = dynamic_cast<Intake*>(m) || dynamic_cast<Flywheel*>(m);
        out += separator + "{\"id\":\"" + clean(m->name) + "\",\"piston\":false,\"kind\":\"" +
               (spins                      ? "roller"
                : dynamic_cast<Claw*>(m) ? "claw"
                                           : "arm") +
               "\"}";
        separator = ",";
    }
    for (Piston* p : Piston::instances()) {
        if (modelled(p)) continue;
        out += separator + "{\"id\":\"" + clean(p->name) + "\",\"piston\":true,\"kind\":\"slide\"}";
        separator = ",";
    }
    return out + "]}";
}

void logValue(const std::string& name, std::function<float()> value) { values.push_back({name, value}); }

bool startLogging(Bot& bot, std::uint32_t periodMs) {
    if (!pros::c::usd_is_installed()) return false;
    // never overwrite an old run
    FILE* file = nullptr;
    std::unique_lock<pros::Mutex> card(cardMutex());
    for (int i = 1; i < 1000 && file == nullptr; i++) {
        const std::string number = std::to_string(i);
        const std::string path = ECHO_USD "run" + std::string(3 - number.size(), '0') + number + ".csv";
        FILE* old = std::fopen(path.c_str(), "r");
        if (old != nullptr) std::fclose(old);
        else file = std::fopen(path.c_str(), "w");
    }
    card.unlock();
    if (file == nullptr) return false;
    // PROS waits for the card on every write, so save in a few big ones instead of many small ones
    constexpr std::size_t block = 32768;
    std::setvbuf(file, nullptr, _IOFBF, block);

    struct Shared {
            pros::Mutex mutex;
            std::string text; // rows waiting to be saved
    };

    auto shared = std::make_shared<Shared>();
    auto columns = std::make_shared<std::vector<Column>>(allColumns(bot));
    shared->text = "# " + robotModel().json() + "\nms";
    for (const Column& c : *columns) shared->text += c.header;
    shared->text += ",event\n";

    // two tasks, so a slow card never delays a sample
    pros::Task([shared, file]() {
        std::string saving;
        while (true) {
            {
                std::lock_guard<pros::Mutex> lock(shared->mutex);
                saving.swap(shared->text);
            }
            {
                std::lock_guard<pros::Mutex> lock(cardMutex());
                std::fwrite(saving.data(), 1, saving.size(), file);
                std::fflush(file); // on the card now, so pulling power loses a second at most
            }
            saving.clear();
            pros::delay(1000);
        }
    });
    pros::Task([shared, columns, periodMs]() {
        std::uint32_t now = pros::millis();
        int lastMode = -1, skipped = 0;
        std::vector<bool> gone;
        std::string row;
        while (true) {
            const int mode = pros::competition::is_disabled() ? 0 : pros::competition::is_autonomous() ? 1 : 2;
            if (mode != lastMode) {
                std::string text = mode == 0 ? "disabled" : mode == 1 ? "autonomous" : "driver";
                if (mode == 1 && activeSelector() != nullptr) text += " " + activeSelector()->selected();
                logEvent(text);
            }
            lastMode = mode;
            watchPorts(gone);
            row.clear();
            row += std::to_string(pros::millis());
            for (const Column& c : *columns) c.write(row);
            std::string events = takeEvents();
            for (char& c : events)
                if (c == '\n' || c == '\r' || c == ',') c = ' ';
            row += "," + events + "\n";
            {
                std::lock_guard<pros::Mutex> lock(shared->mutex);
                // the card stopped answering: drop rows instead of running out of memory
                if (shared->text.size() < 4 * block) shared->text += row;
                else skipped++;
                if (skipped > 0 && shared->text.size() < block) {
                    logEvent("SD card was slow. Rows LOST: " + std::to_string(skipped));
                    skipped = 0;
                }
            }
            pros::Task::delay_until(&now, periodMs);
        }
    });
    return true;
}
} // namespace echo
