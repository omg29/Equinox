#pragma once

#include <functional>
#include <string>
#include <vector>
#include "echo/drive.hpp"
#include "echo/telemetry.hpp" // IWYU pragma: keep
#include "echo/mechanism.hpp"

namespace echo {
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
        void bind(pros::controller_digital_e_t button, pros::controller_id_e_t from = pros::E_CONTROLLER_MASTER);
        static void cancel();
    private:
        struct Step {
                std::function<void()> action;
                std::function<bool()> condition;
                std::uint32_t ms = 0;
        };

        std::vector<Step> steps;
};

/** @brief checks every registered port is plugged in and used once. Rumbles and shows the bad ones */
class StartupCheck {
    public:
        bool run();
};

/** @brief brain screen auton picker. Tap left or right half. Remembers the choice if there is an SD card */
class AutonSelector {
    public:
        std::string selected() const { return routes.empty() ? "none" : routes[index].first; }

        /** @brief 1 = next route, -1 = previous */
        void step(int direction);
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

/**
 * @brief live tuning. Up/down changes the value, left/right picks which. With an SD card, changes are kept after a
 * restart until you edit the number in your code
 */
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

/** @brief switch features on or off. Keep this order when filling it in */
struct Options {
        bool controllerDashboard = true;
        bool brainScreen = true;
        bool logging = true;
};

/** @brief the usual initialize() in one call: subsystem setups, port check, calibration and logging */
void init(Chassis& chassis, Bot& bot, Options options = {});

/** @brief show a message on the dashboard (or the controller if the dashboard is off) */
void setStatus(const std::string& text);
/** @brief the selector currently in use, or nullptr */
AutonSelector* activeSelector();
void startDashboard(Bot& bot, const Options& options);
} // namespace echo
