#pragma once

#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <vector>
#include "echo/chassis/chassis.hpp"
#include "echo/scheduler.hpp"
#include "echo/devices.hpp"
#include "pros/distance.hpp"
#include "pros/misc.hpp"

namespace echo {
/** @brief settings for driver control, pivot and driveUntil. Keep this order */
struct BotSettings {
        float turnKP = 2, turnKD = 10; // pivot
        float accel = 8; // pivot and driveUntil, max change in power per 10ms
        float turnSettleRange = 1.5f;
        std::uint32_t settleTime = 120;
        std::function<float()> liftHeight = nullptr; // 0 to 1, anti-tip
        float tippyAccel = 2; // accel with the lift all the way up
        // motion profiles. maxVel 0 = 85% of what the drivetrain can do
        float maxVel = 0, maxAccel = 80; // in/s, in/s^2
        float kS = 8, kV = 0, kA = 0.2f, kX = 6; // kV 0 = worked out from the drivetrain
};

enum class Side { LEFT, RIGHT };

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

/**
 * @brief one movement. Chain extras onto it; it starts at the end of the statement.
 * Starting another motion from after() or then() is fine: it runs next, before the rest of the auton continues
 */
class Motion {
    public:
        Motion(const Motion&) = delete;
        ~Motion();

        /** @brief cap speed once within distance (inches, or degrees for turns) of the target */
        Motion& slowBefore(float distance, float speed);
        /** @brief cap speed after traveling this many inches (degrees for turns) */
        Motion& slowAfter(float distance, float speed);
        /** @brief run action after traveling this many inches (degrees for turns) */
        Motion& after(float distance, std::function<void()> action);
        /** @brief run action once this close to the target, in inches (degrees for turns) */
        Motion& before(float distance, std::function<void()> action);
        /** @brief run action this many ms after the motion starts */
        Motion& afterMs(std::uint32_t ms, std::function<void()> action);
        /** @brief run action when the motion ends, even if it timed out. One per motion */
        Motion& then(std::function<void()> action);
        /**
         * @brief end the motion once the robot has pushed against something for this long without its position
         * changing. Until then it keeps pushing, which squares it up against the goal or wall. Off unless you turn it
         * on
         */
        Motion& collision(bool enabled, std::uint32_t ms = 300);
        /** @brief block until this motion is done */
        void wait();
    private:
        friend class Bot;

        enum class Type {
            POINT,
            POSE,
            HEADING,
            FACE,
            PIVOT,
            UNTIL,
            SWING,
            SWING_FACE,
            PROFILE_DRIVE,
            PROFILE_TURN,
            FOLLOW
        };

        struct Trigger {
                enum class When { AFTER, BEFORE, TIME } when;
                float distance;
                std::uint32_t ms;
                std::function<void()> action;
                bool fired = false;
        };

        struct Zone {
                float distance, speed;
                bool after = false; // distance is from the start instead of the target
        };

        struct Spec {
                Type type = Type::POINT;
                float x = 0, y = 0, heading = 0, speed = 0;
                int timeout = 4000;
                std::function<void()> start; // calls the LemLib motion
                std::function<float()> distanceLeft; // driveUntil and follow, inches until it stops
                PivotParams pivot;
                AngularDirection direction = AngularDirection::AUTO;
                bool forwards = true; // which end faces the point
                std::uint32_t collision = 0; // ms, 0 = off
                std::vector<Trigger> triggers;
                std::vector<Zone> zones;
                std::function<void()> done;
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
                bool collided = false; // ended by collision()
        };

        Bot(Chassis& chassis, const Drivetrain& drivetrain, BotSettings settings = {});

        // same names, parameters and movement as the LemLib chassis
        Motion moveToPoint(float x, float y, int timeout, MoveToPointParams params = {});
        Motion moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params = {});
        Motion turnToHeading(float theta, int timeout, TurnToHeadingParams params = {});
        Motion turnToPoint(float x, float y, int timeout, TurnToPointParams params = {});
        Motion swingToHeading(float theta, DriveSide lockedSide, int timeout, SwingToHeadingParams params = {});
        Motion swingToPoint(float x, float y, DriveSide lockedSide, int timeout, SwingToPointParams params = {});

        // motion profiled movements
        /** @brief drive straight for this many inches, negative for backwards */
        Motion profileDrive(float inches, int timeout);
        Motion profileTurn(float heading, int timeout);

        /** @brief try gains on the spot and keep the best. Needs clear space. cancel() stops it */
        void autotuneTurn(int rounds = 8);
        /** @brief drives 24in forward and back while tuning */
        void autotuneDrive(int rounds = 8);
        /** @brief follow a path. Mirrored like everything else */
        Motion follow(const asset& path, float lookahead, int timeout, bool forwards = true);

        // new movements
        Motion pivot(float heading, int timeout, PivotParams params = {});
        /** @brief drive straight (negative speed for back) until the sensor reads this many inches */
        Motion driveUntil(pros::Distance& sensor, float inches, int timeout, float speed = 50);

        /** @brief wait until the running motion has covered this many inches (degrees for turns), or has ended */
        void waitUntil(float distance);

        /** @brief true if collision() ended the last motion. Check it after waitUntilDone() */
        bool collided() const { return info.collided; }

        /** @brief wait until every motion is done */
        void waitUntilDone();
        /** @brief drop the running motion, its unfinished actions, and every motion already waiting to start */
        void cancel();
        /** @brief end only the running motion. The auton carries on with the next one */
        void endMotion();

        /** @brief mirror x and heading, so one auton works on both sides. getPose() is mirrored to match */
        void mirror(bool enabled) { mirrored = enabled; }

        /** @brief rename where you are, in your own coordinates. Keeps the field position */
        void setPose(float x, float y, float heading);
        /** @brief make the current spot (0, 0), keeping the heading */
        void zero();
        /** @brief where the robot really is, from the field center. Needed once for distance resets */
        void setFieldPose(float x, float y, float heading);

        bool hasFieldPose() const { return linked; }

        Pose fieldPose();
        /** @brief correct the position using field coordinates. Your origin stays where it was */
        void correctFieldPosition(float x, float y);
        /** @brief where the robot is, in the same (maybe mirrored) coordinates you give to the motions */
        Pose getPose();

        /** @brief where the robot is, ignoring mirror(). Same as chassis.getPose() */
        Pose rawPose() { return chassis.getPose(); }

        /** @brief driver control. Call every loop */
        void drive(pros::Controller& controller, const DriverProfile& profile = {});

        Stats stats() const { return info; }

        std::vector<std::int8_t> motorPorts() const;

        BotSettings settings; // can be changed mid-run
        /** @brief when true, each motion waits for controller A */
        bool stepMode = false;
    private:
        friend class Motion;
        void begin(Motion::Spec& spec);
        void startMotion(const Motion::Spec& spec, std::uint8_t state, int seen);

        bool busy() const { return active || starting || ownRunning || chassis.isInMotion(); }

        void monitor(); // runs on the shared task while a motion is active
        void finish(const char* reason);
        void endEarly(const char* reason); // the robot is stuck
        float turnLeft(float heading, float theta) const; // degrees left to turn
        void runOwn(); // pivot, driveUntil and profiles
        void runProfile();
        void autotune(bool turning, int rounds);
        void tank(float left, float right);

        Chassis& chassis;
        pros::MotorGroup& left;
        pros::MotorGroup& right;
        float trackWidth, freeSpeed; // in/s at full power
        volatile int cancels = 0;
        Motion::Spec current;
        Stats info;
        pros::RecursiveMutex mutex;
        volatile bool active = false, ownRunning = false, cancelled = false;
        volatile bool starting = false; // a motion was picked, but isn't active yet
        volatile bool aborted = false; // cancelled for good, so its actions must not run
        std::uint8_t startState = 0, followState = 0;
        std::deque<Motion::Spec> followUps; // motions started from after() and then()
        std::uint32_t startTime = 0, pushStart = 0;
        std::uint8_t compState = 0;
        float traveled = 0, cap = 127;
        Pose last {0, 0, 0}, pushPose {0, 0, 0};
        bool mirrored = false, holding = false;
        float holdHeading = 0;
        // how your coordinates sit on the field
        bool linked = false;
        float frameX = 0, frameY = 0, frameRot = 0;
};
} // namespace echo
