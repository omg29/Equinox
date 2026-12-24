#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "echo/drive.hpp"
#include "echo/mechanism.hpp"

namespace echo {
/**
 * @brief where a part sits on the robot, for the 3D replay. Inches from the center of the robot at floor level, with
 * every mechanism at 0. Leave out what you don't need, but keep this order. 0 = a sensible default
 */
struct PartShape {
        float x = 0, y = 0, z = 0; // right, forward, up
        float length = 0, width = 0; // for a roller, length is its diameter
        float angle = 0; // which way it points at 0: 0 = forward, 90 = up, 180 = back
        /** degrees (inches for a slide) moved per degree of the mechanism. For a piston, the full travel */
        float scale = 0;
        std::string on = ""; // name of the mechanism or piston it is mounted on
};

/** @brief what the robot looks like in the 3D replay. Get it with robotModel(), and fill it in from an onStart */
class RobotModel {
    public:
        RobotModel& body(float width, float length, float height);

        /** @brief swings around its mounting point, like a 2-bar. Parts on it turn with it */
        RobotModel& arm(Mechanism& mechanism, PartShape shape = {}) { return add(&mechanism, nullptr, "arm", shape); }

        RobotModel& arm(Piston& piston, PartShape shape = {}) { return add(nullptr, &piston, "arm", shape); }

        /** @brief swings like an arm, but parts on it stay level */
        RobotModel& fourBar(Mechanism& mechanism, PartShape shape = {}) {
            return add(&mechanism, nullptr, "fourBar", shape);
        }

        /** @brief moves in a straight line, like an elevator lift. Set the angle to 90 for up */
        RobotModel& slide(Mechanism& mechanism, PartShape shape = {}) {
            return add(&mechanism, nullptr, "slide", shape);
        }

        RobotModel& slide(Piston& piston, PartShape shape = {}) { return add(nullptr, &piston, "slide", shape); }

        /** @brief spins, like an intake or flywheel */
        RobotModel& roller(Mechanism& mechanism, PartShape shape = {}) {
            return add(&mechanism, nullptr, "roller", shape);
        }

        /** @brief two jaws that open as the position goes up. Use a negative scale if yours is the other way around */
        RobotModel& claw(Mechanism& mechanism, PartShape shape = {}) { return add(&mechanism, nullptr, "claw", shape); }

        RobotModel& claw(Piston& piston, PartShape shape = {}) { return add(nullptr, &piston, "claw", shape); }

        /** @brief the description that goes at the top of a log */
        std::string json() const;
    private:
        struct Part {
                Mechanism* mechanism;
                Piston* piston;
                std::string kind;
                PartShape shape;
        };

        RobotModel& add(Mechanism* mechanism, Piston* piston, const char* kind, PartShape shape);
        float size[3] = {15, 15, 12};
        std::vector<Part> parts;
};

RobotModel& robotModel();

/** @brief also record this number in the log, e.g. logValue("pressure", [] { return gauge.get_value(); }) */
void logValue(const std::string& name, std::function<float()> value);

/**
 * @brief record everything to the SD card as /usd/run001.csv, run002.csv...
 * Call after naming your mechanisms. Returns false if there is no card. Open a run in tools/log_viewer.html
 */
bool startLogging(Bot& bot, std::uint32_t periodMs = 50);
} // namespace echo
