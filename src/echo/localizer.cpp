#include <algorithm>
#include <cmath>
#include <random>
#include "pros/distance.h"
#include "echo/localizer.hpp"

namespace {
std::minstd_rand rng(1);

float noise(float deviation) { return std::normal_distribution<float>(0, deviation)(rng); }
} // namespace

namespace echo {
Localizer::Localizer(Bot& bot, std::vector<WallSensor> sensors, LocalizerSettings settings)
    : bot(bot),
      sensors(sensors),
      settings(settings) {
    every([this]() {
        if (running && ++tick % 5 == 0) update(); // 20 times a second
    });
}

void Localizer::start() {
    if (!bot.hasFieldPose()) {
        logEvent("localizer needs setFieldPose first");
        return;
    }
    running = false;
    scatter(bot.fieldPose());
    running = true;
}

void Localizer::scatter(const Pose& around) {
    particles.assign(settings.particles, {around.x, around.y, 1});
    for (Particle& p : particles) {
        p.x += noise(2);
        p.y += noise(2);
    }
    last = around;
}

void Localizer::update() {
    const Pose pose = bot.fieldPose();
    const float dx = pose.x - last.x, dy = pose.y - last.y;
    const float moved = std::hypot(dx, dy);
    if (moved > 6) return scatter(pose); // the pose was reset, so start over
    last = pose;
    const float doubt = 0.05f + moved * settings.odomNoise;
    for (Particle& p : particles) {
        p.x = std::clamp(p.x + dx + noise(doubt), -settings.halfField, settings.halfField);
        p.y = std::clamp(p.y + dy + noise(doubt), -settings.halfField, settings.halfField);
        p.weight = 1;
    }

    const float h = pose.theta * M_PI / 180;
    bool seen = false;
    for (const WallSensor& s : sensors) {
        const std::int32_t mm = pros::c::distance_get(s.port);
        if (mm <= 0 || mm >= 9999) continue;
        if (mm > 200 && pros::c::distance_get_confidence(s.port) < 30) continue;
        seen = true;
        const float measured = mm / 25.4f;
        const float a = (pose.theta + s.facing) * M_PI / 180;
        const float rayX = std::sin(a), rayY = std::cos(a);
        const float offX = s.x * std::cos(h) + s.y * std::sin(h), offY = -s.x * std::sin(h) + s.y * std::cos(h);
        for (Particle& p : particles) {
            // distance along the beam to the first wall
            float expected = 1000;
            if (std::fabs(rayX) > 0.01f)
                expected = (std::copysign(settings.halfField, rayX) - p.x - offX) / rayX;
            if (std::fabs(rayY) > 0.01f)
                expected = std::min(expected, (std::copysign(settings.halfField, rayY) - p.y - offY) / rayY);
            const float diff = (measured - expected) / settings.sensorNoise;
            // the floor keeps a robot or game object in the way from ruining it
            p.weight *= 0.1f + std::exp(-0.5f * diff * diff);
        }
    }
    if (!seen) return;

    float total = 0, x = 0, y = 0;
    for (const Particle& p : particles) {
        total += p.weight;
        x += p.x * p.weight;
        y += p.y * p.weight;
    }
    if (total <= 0) return scatter(pose);
    x /= total;
    y /= total;
    float variance = 0;
    for (const Particle& p : particles) variance += p.weight * ((p.x - x) * (p.x - x) + (p.y - y) * (p.y - y));
    currentSpread = std::sqrt(variance / total);

    // resample: likely particles get copied, unlikely ones disappear
    std::vector<Particle> next;
    next.reserve(particles.size());
    const float gap = total / particles.size();
    float pick = std::uniform_real_distribution<float>(0, gap)(rng);
    float sum = particles[0].weight;
    std::size_t i = 0;
    for (std::size_t n = 0; n < particles.size(); n++) {
        while (sum < pick && i < particles.size() - 1) sum += particles[++i].weight;
        next.push_back(particles[i]);
        pick += gap;
    }
    particles = next;

    if (currentSpread <= settings.maxSpread && std::hypot(x - pose.x, y - pose.y) < 12) {
        bot.correctFieldPosition(pose.x + (x - pose.x) * settings.blend, pose.y + (y - pose.y) * settings.blend);
        last = bot.fieldPose();
    }
}
} // namespace echo
