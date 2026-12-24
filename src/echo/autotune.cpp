#include <algorithm>
#include <cmath>
#include <string>
#include "echo/tools.hpp"
#include "saved.hpp"

namespace echo {
void Bot::autotuneTurn(int rounds) { autotune(true, rounds); }

void Bot::autotuneDrive(int rounds) { autotune(false, rounds); }

void Bot::autotune(bool turning, int rounds) {
    if (pros::competition::is_connected()) return; // never during a match
    waitUntilDone();
    PID& pid = turning ? chassis.angularPID : chassis.lateralPID;
    const int startCancels = cancels;
    const std::uint8_t state = pros::competition::get_status();
    const Pose home = chassis.getPose();
    const float rad = home.theta * M_PI / 180;
    bool out = false;
    auto stopped = [&]() { return cancels != startCancels || state != pros::competition::get_status(); };

    // run one test move and score it, lower is better
    auto test = [&](float kP, float kD) -> float {
        pid.setGains(kP, pid.getKI(), kD);
        out = !out;
        const float heading = home.theta + (out ? 90 : 0);
        const float x = home.x + (out ? 24 * std::sin(rad) : 0);
        const float y = home.y + (out ? 24 * std::cos(rad) : 0);
        const Pose from = chassis.getPose();
        const std::uint32_t begin = pros::millis();
        float overshoot = 0;
        if (turning) chassis.turnToHeading(heading, 2000);
        else chassis.moveToPoint(x, y, 3000, {.forwards = out});
        while (chassis.isInMotion() && !stopped()) {
            const Pose p = chassis.getPose();
            float past;
            if (turning) past = (p.theta - heading) * (heading >= from.theta ? 1 : -1);
            else past = ((p.x - x) * std::sin(rad) + (p.y - y) * std::cos(rad)) * (out ? 1 : -1);
            overshoot = std::max(overshoot, past);
            pros::delay(10);
        }
        const float time = pros::millis() - begin;
        pros::delay(300); // let it come to rest
        const Pose end = chassis.getPose();
        const float miss = turning ? std::fabs(end.theta - heading) : std::hypot(end.x - x, end.y - y);
        return time + overshoot * (turning ? 80 : 300) + miss * (turning ? 100 : 400);
    };

    float gains[2] = {pid.getKP(), pid.getKD()};
    float step[2] = {std::max(gains[0] * 0.3f, 0.5f), std::max(gains[1] * 0.3f, 1.0f)};
    float best = test(gains[0], gains[1]);
    for (int round = 0; round < rounds && !stopped(); round++) {
        for (int i = 0; i < 2 && !stopped(); i++) {
            bool better = false;
            for (float sign : {1.0f, -1.0f}) {
                float trial[2] = {gains[0], gains[1]};
                trial[i] = std::max(0.0f, trial[i] + sign * step[i]);
                const float cost = test(trial[0], trial[1]);
                if (stopped() || cost >= best) continue;
                best = cost;
                gains[i] = trial[i];
                better = true;
                break;
            }
            step[i] *= better ? 1.2f : 0.6f;
        }
        setStatus("P" + std::to_string(gains[0]).substr(0, 4) + " D" + std::to_string(gains[1]).substr(0, 4) + " " +
                  std::to_string(round + 1) + "/" + std::to_string(rounds));
    }
    pid.setGains(gains[0], pid.getKI(), gains[1]);
    saveGains(turning ? "turn gains" : "drive gains", {gains[0], pid.getKI(), gains[1]});
    const std::string result = std::string(turning ? "turn" : "drive") + " tune kP " + std::to_string(gains[0]) +
                               " kD " + std::to_string(gains[1]);
    logEvent(result);
    std::printf("%s\n", result.c_str());
}
} // namespace echo
