#pragma once

#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <vector>
#include "equinox/chassis/chassis.hpp"
#include "equinox/scheduler.hpp"
#include "equinox/devices.hpp"
#include "pros/distance.hpp"
#include "pros/misc.hpp"

namespace equinox {
/** @brief settings. Keep this order when filling it in */
struct BotSettings {
        float kP = 10, kD = 3; // driving
        float turnKP = 2, turnKD = 10; // turning
        float accel = 8; // max change in power per 10ms
        float decel = 0; // extra slowdown: speed limit of sqrt(decel * inches left), 0 = off
        float lead = 0.6f; // curve amount when driveTo has a heading
        float settleRange = 1, turnSettleRange = 1.5f;
        std::uint32_t settleTime = 120;
        std::function<float()> liftHeight = nullptr; // 0 to 1, for anti-tip
        float tippyAccel = 2; // accel with the lift all the way up
};

enum class Side { LEFT, RIGHT };

struct DriveParams {
        std::optional<float> heading = std::nullopt;
        bool reverse = false;
};

struct PivotParams {
        float radius = 12; // inches from robot center to the pivot point
        Side side = Side::RIGHT;
};

struct DriverProfile {
        int deadband = 5;
        float curve = 1.019f; // 1 = linear
        bool tank = false;
        float headingHold = 0; // kP, 0 = off
        float turnScale = 1;
};

class Bot;

/** @brief one movement. Chain options onto it; it is queued at the end of the statement */
class Motion {
    public:
        Motion(const Motion&) = delete;
        ~Motion();

        Motion& speed(float max);
        /** @brief cap speed once within distance (inches, or degrees for turns) of the target */
        Motion& slowAt(float distance, float speed);
        /** @brief run action after traveling this many inches (degrees for turns) */
        Motion& after(float distance, std::function<void()> action);
        Motion& afterMs(std::uint32_t ms, std::function<void()> action);
        Motion& then(std::function<void()> action);
        Motion& timeout(std::uint32_t ms);
        /** @brief don't settle, keep at least this speed and flow into the next motion */
        Motion& chain(float minSpeed = 40);
        /** @brief end early if the robot stops moving, e.g. against a goal */
        Motion& stallExit(std::uint32_t ms = 200);
        /** @brief block until this and everything queued before it is done */
        void wait();
    private:
        friend class Bot;

        enum class Type { POINT, TURN, FACE, PIVOT, UNTIL };

        struct Trigger {
                float distance;
                std::uint32_t ms;
                std::function<void()> action;
                bool fired = false;
        };

        struct Zone {
                float distance, speed;
        };

        struct Spec {
                Type type = Type::POINT;
                float x = 0, y = 0, heading = 0, maxSpeed = 127, minSpeed = 0;
                bool hasHeading = false, reverse = false;
                PivotParams pivot;
                std::function<bool()> until;
                std::uint32_t timeout = 0, stall = 0;
                std::vector<Trigger> triggers;
                std::vector<Zone> zones;
                std::function<void()> done;
                std::uint8_t compState = 0;
        };

        Motion(Bot* bot, Spec spec)
            : bot(bot),
              spec(spec) {}

        void launch();
        Bot* bot;
        Spec spec;
        bool launched = false;
};

class Bot {
    public:
        /** @brief what the running motion is doing, for logging */
        struct Stats {
                int motion = 0; // counts up, 0 = none yet
                bool running = false;
                float targetX = 0, targetY = 0, error = 0, leftPower = 0, rightPower = 0;
        };

        Stats stats() const { return info; }
        std::vector<std::int8_t> motorPorts() const;
        pros::MotorGroup& leftSide() { return left; }
        pros::MotorGroup& rightSide() { return right; }
        Bot(Chassis& chassis, const Drivetrain& drivetrain, BotSettings settings = {});

        Motion driveTo(float x, float y, DriveParams params = {});
        Motion turnTo(float heading);
        Motion face(float x, float y);
        Motion pivot(float heading, PivotParams params = {});
        /** @brief drive forward (negative speed for back) until the sensor reads this many inches */
        Motion driveUntil(pros::Distance& sensor, float inches, float speed = 50);
        /** @brief pure pursuit. Blocks until done */
        void follow(const asset& path, float lookahead, int timeout, bool forwards = true);

        void wait();
        void cancel();
        /** @brief mirror x and heading, so one auton works on both sides */
        void mirror(bool enabled) { mirrored = enabled; }
        void setPose(float x, float y, float heading);
        Pose pose() { return chassis.getPose(); }
        /** @brief driver control. Call every loop */
        void drive(pros::Controller& controller, const DriverProfile& profile = {});

        BotSettings settings; // can be changed mid-run
        /** @brief when true, each queued motion waits for controller A */
        bool stepMode = false;
    private:
        friend class Motion;
        void run();
        void execute(Motion::Spec& spec);
        void tank(float left, float right);
        Stats info;
        Chassis& chassis;
        pros::MotorGroup& left;
        pros::MotorGroup& right;
        float trackWidth;
        std::deque<Motion::Spec> queue;
        pros::Mutex queueMutex;
        pros::Task* task = nullptr;
        volatile bool busy = false, cancelled = false;
        bool mirrored = false, holding = false;
        float holdHeading = 0;
};
} // namespace equinox
