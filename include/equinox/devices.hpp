#pragma once

#include <cstdint>
#include <cstdlib>
#include <utility>
#include <vector>
#include "pros/device.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"

namespace equinox {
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
} // namespace equinox
