#pragma once

#include <functional>
#include <string>
#include <vector>
#include "equinox/drive.hpp"
#include "equinox/mechanism.hpp"

namespace equinox {
/** @brief a distance sensor used for resets */
struct WallSensor {
        std::uint8_t port;
        float x, y; // inches from robot center, +x right, +y forward
        float facing; // degrees, 0 = forward, 90 = right
};

struct ResetSettings {
        float halfField = 70.2f; // center to wall, measure yours
        float maxAngle = 15; // degrees off square
        float maxJump = 6; // inches away from odom
        int minConfidence = 40; // 0 to 63
};

class DistanceReset {
    public:
        DistanceReset(Bot& bot, std::vector<WallSensor> sensors, ResetSettings settings = {});
        /** @brief returns how many sensor readings were used */
        int reset(float blend = 1);
        /** @brief keep nudging odom toward the walls, a little at a time */
        void continuous(bool enabled, float blend = 0.02f);
    private:
        Bot& bot;
        std::vector<WallSensor> sensors;
        ResetSettings settings;
        bool correcting = false;
        float gain = 0.02f;
};

/** @brief a named chain of steps. Starting one cancels the one that's running */
class Sequence {
    public:
        Sequence& step(std::function<void()> action);
        Sequence& delay(std::uint32_t ms);
        Sequence& until(std::function<bool()> condition, std::uint32_t timeoutMs = 2000);
        void run();
        void bind(pros::controller_digital_e_t button);
        static void cancel();
    private:
        struct Step {
                std::function<void()> action;
                std::function<bool()> condition;
                std::uint32_t ms = 0;
        };

        std::vector<Step> steps;
};

/** @brief stop all macros, motions and mechanisms when button is pressed */
void bindEmergencyCancel(Bot& bot, pros::controller_digital_e_t button);

/** @brief check ports are plugged in. Rumbles and prints the bad ones */
class StartupCheck {
    public:
        StartupCheck& expect(std::int8_t port, pros::DeviceType type);
        StartupCheck& motors(const std::vector<std::int8_t>& ports);
        bool run();
    private:
        std::vector<std::pair<std::int8_t, pros::DeviceType>> list;
};

/** @brief brain screen auton picker. Tap left or right half */
class AutonSelector {
    public:
        void add(const std::string& name, std::function<void()> route);
        void start();
        void run();
    private:
        void draw();
        std::vector<std::pair<std::string, std::function<void()>>> routes;
        std::size_t index = 0;
};

/** @brief long route split into sections, so you can start from any of them */
class Route {
    public:
        Route& section(const std::string& name, float x, float y, float heading, std::function<void()> body);
        void run(Bot& bot, const std::string& from = "");
    private:
        struct Section {
                std::string name;
                float x, y, heading;
                std::function<void()> body;
        };

        std::vector<Section> sections;
};

/** @brief live tuning. Up/down changes the value, left/right picks which */
class Tuner {
    public:
        Tuner& add(const std::string& name, float& value, float step);
        void start();
    private:
        struct Item {
                std::string name;
                float* value;
                float step;
        };

        std::vector<Item> items;
        std::size_t index = 0;
};

/**
 * @brief record everything to the SD card as /usd/run001.csv, run002.csv...
 * Call after naming your mechanisms. Returns false if there is no card
 */
bool startLogging(Bot& bot, pros::MotorGroup& left, pros::MotorGroup& right, std::uint32_t periodMs = 50);
} // namespace equinox
