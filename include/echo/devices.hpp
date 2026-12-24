#pragma once

#include <cmath>
#include <cstdint>
#include <mutex>
#include <cstdlib>
#include <utility>
#include <vector>
#include "pros/device.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "echo/scheduler.hpp"

namespace echo {
/** @brief every smart port in use. The startup check reads this, so you never list ports by hand */
inline std::vector<std::pair<int, pros::DeviceType>>& deviceList() {
    static std::vector<std::pair<int, pros::DeviceType>> list;
    return list;
}

inline void registerDevice(int port, pros::DeviceType type) { deviceList().push_back({std::abs(port), type}); }

// same as the PROS classes, but they add themselves to the startup check
class Distance : public pros::Distance {
    public:
        explicit Distance(std::uint8_t port)
            : pros::Distance(port) {
            registerDevice(port, pros::DeviceType::distance);
        }
};

class Optical : public pros::Optical {
    public:
        explicit Optical(std::uint8_t port)
            : pros::Optical(port) {
            registerDevice(port, pros::DeviceType::optical);
        }
};

class Rotation : public pros::Rotation {
    public:
        explicit Rotation(std::int8_t port)
            : pros::Rotation(port) {
            registerDevice(port, pros::DeviceType::rotation);
        }
};

class Imu : public pros::Imu {
    public:
        explicit Imu(std::uint8_t port)
            : pros::Imu(port) {
            registerDevice(port, pros::DeviceType::imu);
        }
};

/** @brief two IMUs that act as one. Averages them, and keeps going on one if the other drops out */
class DualImu : public pros::Imu {
    public:
        /** @param scaleA correction for drift: real degrees turned / degrees the IMU reported */
        DualImu(std::uint8_t portA, std::uint8_t portB, double scaleA = 1, double scaleB = 1)
            : pros::Imu(portA),
              second(portB),
              a {scaleA},
              b {scaleB} {
            registerDevice(portA, pros::DeviceType::imu);
        }

        std::int32_t reset(bool blocking = false) const override {
            const std::int32_t first = pros::Imu::reset(false);
            const std::int32_t other = second.reset(false);
            while (blocking && is_calibrating()) pros::delay(10);
            std::lock_guard<pros::Mutex> lock(mutex);
            fused = 0;
            a.seen = b.seen = false;
            return first == 1 || other == 1 ? 1 : first;
        }

        double get_rotation() const override {
            std::lock_guard<pros::Mutex> lock(mutex);
            double sum = 0;
            int count = 0;
            add(a, pros::Imu::get_rotation(), sum, count, "first imu");
            add(b, second.get_rotation(), sum, count, "second imu");
            if (count > 0) fused += sum / count;
            return fused;
        }

        double get_heading() const override {
            const double rotation = get_rotation();
            if (!std::isfinite(pros::Imu::get_rotation()) && !std::isfinite(second.get_rotation())) return INFINITY;
            const double heading = std::fmod(rotation, 360.0);
            return heading < 0 ? heading + 360 : heading;
        }

        std::int32_t set_rotation(const double target) const override {
            get_rotation(); // take in the latest movement first
            std::lock_guard<pros::Mutex> lock(mutex);
            fused = target;
            return 1;
        }

        std::int32_t tare_rotation() const override { return set_rotation(0); }

        pros::ImuStatus get_status() const override {
            const pros::ImuStatus first = pros::Imu::get_status();
            return first != pros::ImuStatus::error ? first : second.get_status();
        }

        bool is_calibrating() const override {
            const bool first = pros::Imu::get_status() != pros::ImuStatus::error && pros::Imu::is_calibrating();
            return first || (second.get_status() != pros::ImuStatus::error && second.is_calibrating());
        }
    private:
        struct Side {
                double scale;
                double last = 0;
                bool seen = false, lost = false;
        };

        static void add(Side& side, double raw, double& sum, int& count, const char* name) {
            if (!std::isfinite(raw)) {
                if (side.seen && !side.lost) {
                    side.lost = true;
                    logEvent(std::string(name) + " LOST");
                }
                side.seen = false;
                return;
            }
            // the first reading after a dropout only sets the starting point
            if (side.seen) {
                sum += (raw - side.last) * side.scale;
                count++;
            }
            side.last = raw;
            side.seen = true;
        }

        Imu second; // registers itself for the port check
        mutable pros::Mutex mutex;
        mutable Side a, b;
        mutable double fused = 0;
};
} // namespace echo
