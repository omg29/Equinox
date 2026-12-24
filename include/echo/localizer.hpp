#pragma once

#include <vector>
#include "echo/tools.hpp"

namespace echo {
struct LocalizerSettings {
        int particles = 300;
        float halfField = 70.2f;
        float odomNoise = 0.08f; // inches of doubt per inch driven
        float sensorNoise = 1.5f; // inches
        float blend = 0.1f; // how hard each update pulls odom
        float maxSpread = 4; // only correct when the particles agree this well
};

/** @brief particle filter (Monte Carlo localization) using odom and the wall sensors */
class Localizer {
    public:
        Localizer(Bot& bot, std::vector<WallSensor> sensors, LocalizerSettings settings = {});
        /** @brief call bot.setFieldPose first */
        void start();

        void stop() { running = false; }

        float spread() const { return currentSpread; }
    private:
        struct Particle {
                float x, y, weight;
        };

        void scatter(const Pose& around);
        void update();
        Bot& bot;
        std::vector<WallSensor> sensors;
        LocalizerSettings settings;
        std::vector<Particle> particles;
        Pose last {0, 0, 0};
        bool running = false;
        float currentSpread = 0;
        int tick = 0;
};
} // namespace echo
