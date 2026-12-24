#include <chrono>
#include <map>
#include <thread>
#include "pros/rtos.hpp"

namespace sim {
std::recursive_mutex lock;
std::vector<int> left, right;
volatile bool imuPlugged = true, card = false;
volatile int stickY = 0, stickX = 0;
volatile double wall = 0;
volatile int button = -1, buttonController = 0;
volatile std::uint8_t mode = 0;

namespace {
std::map<int, Motor>& motors() {
    static std::map<int, Motor> all;
    return all;
}

std::map<int, std::pair<int, double>>& links() {
    static std::map<int, std::pair<int, double>> all;
    return all;
}

double sideInches(const std::vector<int>& ports) {
    // 600 rpm motors on 3.25in wheels turning at 450 rpm, like the drivetrain in tests.cpp
    double sum = 0;
    for (int p : ports) sum += motor(p).turns * (p < 0 ? -1 : 1);
    return ports.empty() ? 0 : sum / ports.size() * 0.75 * 3.25 * M_PI;
}
} // namespace

Motor& motor(int port) {
    std::lock_guard guard(lock);
    return motors()[std::abs(port)];
}

double degrees(int port) {
    std::lock_guard guard(lock);
    const auto [m, ratio] = links().at(std::abs(port));
    return motor(m).turns * 360 * ratio * ((m < 0) != (port < 0) ? -1 : 1);
}

void link(int rotationPort, int motorPort, double ratio) { links()[std::abs(rotationPort)] = {motorPort, ratio}; }

double heading() {
    std::lock_guard guard(lock);
    return (sideInches(left) - sideInches(right)) / 12 * 180 / M_PI; // 12in track width
}

int wallMm() {
    std::lock_guard guard(lock);
    return wall == 0 ? 9999 : (wall - (sideInches(left) + sideInches(right)) / 2) * 25.4;
}

void start() {
    std::thread([]() {
        std::uint32_t last = pros::millis();
        while (true) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            const std::uint32_t now = pros::millis();
            std::lock_guard guard(lock);
            for (; last < now; last++)
                for (auto& [port, m] : motors()) {
                    m.rpm += ((m.stuck ? 0 : m.power / 127 * 600) - m.rpm) * 0.02; // about 50ms to respond
                    if (m.stuck) m.rpm = 0;
                    m.turns += m.rpm / 60000;
                }
        }
    }).detach();
}
} // namespace sim

namespace pros {
namespace {
const auto begin = std::chrono::steady_clock::now();
thread_local task_t self = nullptr;
} // namespace

std::uint32_t millis() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin).count();
}

void delay(std::uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

void Task::delay_until(std::uint32_t* last, std::uint32_t ms) {
    *last += ms;
    const std::uint32_t now = millis();
    if (*last > now) delay(*last - now);
    else *last = now;
}

void Task::launch(std::function<void()> fn) {
    handle = new int;
    std::thread([fn, handle = handle]() {
        self = handle;
        fn();
    }).detach();
}

task_t c::task_get_current() { return self; }

void c::motor_move(int port, int power) {
    std::lock_guard guard(sim::lock);
    sim::Motor& m = sim::motor(port);
    m.power = port < 0 ? -power : power;
    m.highest = std::max(m.highest, std::fabs(m.power));
}

void MotorGroup::move(int power) {
    for (int p : ports) c::motor_move(p, std::min(127, std::max(-127, power)));
}

double MotorGroup::positionOf(int port) { return sim::motor(port).turns * (port < 0 ? -1 : 1); }

std::vector<double> MotorGroup::get_position_all() {
    std::lock_guard guard(sim::lock);
    std::vector<double> all;
    for (int p : ports) all.push_back(positionOf(p));
    return all;
}

double MotorGroup::get_actual_velocity() { return sim::motor(ports.at(0)).rpm * (ports[0] < 0 ? -1 : 1); }

int MotorGroup::get_voltage() { return sim::motor(ports.at(0)).power * (ports[0] < 0 ? -1 : 1) * 12000 / 127; }

void MotorGroup::tare_position_all() {
    for (int p : ports) sim::motor(p).turns = 0;
}

double Imu::get_rotation() const { return sim::imuPlugged ? sim::heading() : INFINITY; }
} // namespace pros
