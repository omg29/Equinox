#pragma once
// A stand-in for the parts of PROS that Echo uses, with a simple simulated tank drive, so the real library code can run
// on a computer. tests/run.sh points every "pros/..." include at this file.

#include <cmath>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#define PROS_ERR INT32_MAX
#define PROS_ERR_F INFINITY

namespace sim {
struct Motor {
        double power = 0, rpm = 0, turns = 0; // of the motor, turns is what the encoder reads
        double highest = 0; // biggest power it was ever given
        bool stuck = false;
};

Motor& motor(int port); // negative ports read the same motor, reversed
double degrees(int rotationPort);
extern std::vector<int> left, right; // drive ports, signed
extern volatile bool imuPlugged;
extern volatile bool card; // is there an SD card
extern volatile int stickY, stickX; // left y and right x of the master
extern volatile double wall; // inches ahead of where the robot started, 0 = none
int wallMm(); // what a distance sensor on the front reads
extern volatile int button, buttonController; // held button, -1 = none
extern volatile std::uint8_t mode; // competition status
void link(int rotationPort, int motorPort, double ratio); // the sensor turns this much per motor turn
double heading(); // real heading, degrees
void start();
extern std::recursive_mutex lock;
} // namespace sim

namespace pros {
using task_t = void*;
enum controller_id_e_t { E_CONTROLLER_MASTER = 0, E_CONTROLLER_PARTNER };
enum controller_digital_e_t {
    E_CONTROLLER_DIGITAL_L1 = 6,
    E_CONTROLLER_DIGITAL_L2,
    E_CONTROLLER_DIGITAL_R1,
    E_CONTROLLER_DIGITAL_R2,
    E_CONTROLLER_DIGITAL_UP,
    E_CONTROLLER_DIGITAL_DOWN,
    E_CONTROLLER_DIGITAL_LEFT,
    E_CONTROLLER_DIGITAL_RIGHT,
    E_CONTROLLER_DIGITAL_X,
    E_CONTROLLER_DIGITAL_B,
    E_CONTROLLER_DIGITAL_Y,
    E_CONTROLLER_DIGITAL_A
};
enum controller_analog_e_t {
    E_CONTROLLER_ANALOG_LEFT_X,
    E_CONTROLLER_ANALOG_LEFT_Y,
    E_CONTROLLER_ANALOG_RIGHT_X,
    E_CONTROLLER_ANALOG_RIGHT_Y
};
enum motor_brake_mode_e { E_MOTOR_BRAKE_COAST, E_MOTOR_BRAKE_BRAKE, E_MOTOR_BRAKE_HOLD };
using motor_brake_mode_e_t = motor_brake_mode_e;
enum class MotorBrake { coast, brake, hold };
enum class MotorGears { red, green, blue };
using MotorGearset = MotorGears;
enum motor_encoder_units_e_t { E_MOTOR_ENCODER_ROTATIONS };
enum class DeviceType { none, motor, rotation, imu, distance, optical, adi };
enum class ImuStatus { ready, calibrating, error };
enum text_format_e_t { E_TEXT_MEDIUM, E_TEXT_LARGE };
enum last_touch_e_t { E_TOUCH_RELEASED, E_TOUCH_PRESSED, E_TOUCH_HELD };

struct screen_touch_status_s_t {
        last_touch_e_t touch_status = E_TOUCH_RELEASED;
        int x = 0, y = 0;
};

std::uint32_t millis();
void delay(std::uint32_t ms);

class Task {
    public:
        template <typename F> explicit Task(F&& fn, const char* = "") { launch(std::forward<F>(fn)); }

        operator task_t() const { return handle; }

        static void delay_until(std::uint32_t* last, std::uint32_t ms);
    private:
        void launch(std::function<void()> fn);
        task_t handle = nullptr;
};

class Mutex {
    public:
        bool take(std::uint32_t = 0) {
            m.lock();
            return true;
        }

        void give() { m.unlock(); }

        void lock() { m.lock(); }

        void unlock() { m.unlock(); }
    private:
        std::mutex m;
};

class RecursiveMutex {
    public:
        void lock() { m.lock(); }

        void unlock() { m.unlock(); }
    private:
        std::recursive_mutex m;
};

namespace competition {
inline std::uint8_t get_status() { return sim::mode; }

inline bool is_disabled() { return sim::mode & 1; }

inline bool is_autonomous() { return sim::mode & 2; }

inline bool is_connected() { return sim::mode & 4; }
} // namespace competition

class Controller {
    public:
        explicit Controller(controller_id_e_t id)
            : id(id) {}

        int get_digital(controller_digital_e_t b) { return sim::button == b && sim::buttonController == id; }

        int get_digital_new_press(controller_digital_e_t b) {
            static std::map<int, int> before; // by button
            const int now = get_digital(b);
            return now && !std::exchange(before[b], now) ? 1 : (before[b] = now, 0);
        }

        int get_analog(controller_analog_e_t s) { return s == E_CONTROLLER_ANALOG_LEFT_Y ? sim::stickY : s == E_CONTROLLER_ANALOG_RIGHT_X ? sim::stickX : 0; }

        void rumble(const char*) {}

        void set_text(int, int, const std::string&) {}

        template <typename... A> void print(int, int, const char*, A...) {}
    private:
        controller_id_e_t id;
};

class Motor {
    public:
        explicit Motor(std::int8_t port)
            : port(port) {}

        std::int8_t port;
};

class MotorGroup {
    public:
        MotorGroup(std::initializer_list<std::int8_t> ports, MotorGears = MotorGears::blue)
            : ports(ports) {}

        void move(int power);

        void move_voltage(int mv) { move(mv * 127 / 12000); }

        void brake() { move(0); }

        double get_position() const { return positionOf(ports.at(0)) * 360; }

        std::vector<double> get_position_all();
        double get_actual_velocity();
        int get_voltage();
        void tare_position_all();

        std::vector<std::int8_t> get_port_all() const { return ports; }

        std::vector<MotorGears> get_gearing_all() const { return std::vector(ports.size(), MotorGears::blue); }

        int size() const { return ports.size(); }

        std::vector<int> get_current_draw_all() { return {0}; }

        std::vector<double> get_temperature_all() { return {30}; }

        double get_temperature() { return 30; }

        double get_efficiency() { return 100; }

        void set_encoder_units_all(motor_encoder_units_e_t) {}

        void set_current_limit_all(int) {}

        void set_brake_mode_all(motor_brake_mode_e_t) {}

        void set_brake_mode_all(MotorBrake) {}

        std::vector<MotorBrake> get_brake_mode_all() { return std::vector(ports.size(), MotorBrake::coast); }

        void append(Motor& m) { ports.push_back(m.port); }

        void erase_port(std::int8_t port) { std::erase(ports, port); }
    private:
        static double positionOf(int port);
        std::vector<std::int8_t> ports;
};

class Rotation {
    public:
        explicit Rotation(std::int8_t port)
            : port(port) {}

        std::int32_t get_position() const { return (sim::degrees(port) - zero) * 100; }

        std::int32_t get_angle() const { return std::fmod(std::fmod(sim::degrees(port), 360) + 360, 360) * 100; }

        void reset_position() const { zero = sim::degrees(port); }

        std::int8_t get_port() const { return port; }
    private:
        std::int8_t port;
        mutable double zero = 0;
};

class Imu {
    public:
        explicit Imu(std::uint8_t) {}

        virtual ~Imu() = default;

        virtual std::int32_t reset(bool = false) const { return 1; }

        virtual double get_rotation() const;

        virtual double get_heading() const { return std::fmod(get_rotation(), 360); }

        virtual std::int32_t set_rotation(double) const { return 1; }

        virtual std::int32_t tare_rotation() const { return 1; }

        virtual ImuStatus get_status() const { return sim::imuPlugged ? ImuStatus::ready : ImuStatus::error; }

        virtual bool is_calibrating() const { return false; }
};

class Distance {
    public:
        explicit Distance(std::uint8_t) {}

        std::int32_t get() { return sim::wallMm(); }
};

class Optical {
    public:
        explicit Optical(std::uint8_t) {}

        double get_hue() { return 0; }

        std::int32_t get_proximity() { return 0; }
};

struct Device {
        static DeviceType get_plugged_type(int) { return DeviceType::none; }
};

namespace adi {
using ext_adi_port_pair_t = std::pair<std::uint8_t, std::uint8_t>;

struct DigitalOut {
        DigitalOut(std::uint8_t, bool) {}

        DigitalOut(ext_adi_port_pair_t, bool) {}

        void set_value(int) {}
};

struct Encoder {
        std::int32_t get_value() const { return 0; }

        void reset() const {}
};
} // namespace adi

namespace screen {
inline void erase() {}

template <typename... A> void print(text_format_e_t, int, A...) {}

inline screen_touch_status_s_t touch_status() { return {}; }
} // namespace screen

namespace c {
struct imu_accel_s_t {
        double x = 0, y = 0, z = 0;
};

task_t task_get_current();
void motor_move(int port, int power);

inline double motor_get_temperature(int) { return 30; }

inline double motor_get_actual_velocity(int p) { return sim::motor(p).rpm; }

inline int motor_get_voltage(int p) { return sim::motor(p).power * 12000 / 127; }

inline int motor_get_current_draw(int p) {
    const sim::Motor& m = sim::motor(p);
    return std::fabs(m.power / 127 * 600 - m.rpm) * 4;
}

inline int distance_get(int) { return sim::wallMm(); }

inline int distance_get_confidence(int) { return 0; }

inline double battery_get_capacity() { return 100; }

inline int battery_get_voltage() { return 12000; }

inline int battery_get_current() { return 900; }

inline double battery_get_temperature() { return 30; }

inline int usd_is_installed() { return sim::card; }

inline double optical_get_hue(int) { return 0; }

inline int optical_get_proximity(int) { return 0; }

inline int rotation_get_position(int p) { return sim::degrees(p) * 100; }

inline double imu_get_rotation(int) { return sim::imuPlugged ? sim::heading() : INFINITY; }

inline double imu_get_pitch(int) { return 0; }

inline double imu_get_roll(int) { return 0; }

inline int controller_is_connected(controller_id_e_t id) { return id == E_CONTROLLER_MASTER; }

inline int controller_get_analog(controller_id_e_t id, controller_analog_e_t s) { return Controller(id).get_analog(s); }

inline int controller_get_digital(controller_id_e_t id, controller_digital_e_t b) { return Controller(id).get_digital(b); }

inline imu_accel_s_t imu_get_accel(int) { return {}; }

inline void controller_rumble(controller_id_e_t, const char*) {}
} // namespace c
} // namespace pros

#define TIMEOUT_MAX 0xffffffff
