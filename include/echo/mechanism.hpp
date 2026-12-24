#pragma once

#include <cmath>
#include <initializer_list>
#include <map>
#include <optional>
#include <string>
#include <vector>
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "echo/scheduler.hpp"
#include "echo/devices.hpp"

namespace echo {
/** @brief settings. Leave out what you don't need, but keep this order */
struct MechanismSettings {
        float kP = 1, kI = 0, kD = 0;
        float kG = 0; // constant power added to hold against gravity
        std::optional<float> minPos = std::nullopt, maxPos = std::nullopt; // soft limits for every move, degrees
        float maxSpeed = 127; // going up
        std::optional<float> downSpeed = std::nullopt, downKP = std::nullopt;
        float slew = 0; // max change in power per 10ms, 0 = off
        float settleRange = 5;
        int currentLimit = 0; // mA per motor, 0 = leave default
        double maxTemp = 0; // celsius, halves power above this, 0 = off
        std::uint32_t stallStopMs = 0; // cut power after stalling this long, 0 = off
};

/** @brief base class for everything with motors */
class Mechanism {
    public:
        Mechanism(std::initializer_list<std::int8_t> ports, MechanismSettings settings = {});
        /** @param rotationPort rotation sensor port, negative to reverse */
        Mechanism(std::initializer_list<std::int8_t> ports, std::int8_t rotationPort, MechanismSettings settings = {});
        virtual ~Mechanism() = default;

        Mechanism& move(float speed);
        Mechanism& moveTo(float position);
        Mechanism& moveTo(const std::string& preset);
        Mechanism& nudge(float delta);
        Mechanism& moveFor(std::uint32_t ms, float speed = 127);
        Mechanism& moveUntil(std::function<bool()> condition, float speed = 127);
        /** @brief give up after this long. A moveTo that gives up holds the position it got to */
        Mechanism& timeout(std::uint32_t ms);
        void wait();
        void stop();
        void zero();
        /** @brief drive down into the hard stop, then zero. Ignores soft limits and interlocks */
        void home(float speed = 40);

        void addPreset(const std::string& name, float position);
        /**
         * @brief rule(position) returns false for positions that aren't safe right now. moveTo refuses unsafe
         * targets, and the other moves stop before entering an unsafe position
         */
        void addInterlock(std::function<bool(float)> rule);
        void bind(pros::controller_digital_e_t forward, pros::controller_digital_e_t reverse, float step = 0,
                  pros::controller_id_e_t from = pros::E_CONTROLLER_MASTER);
        void setBrakeMode(pros::motor_brake_mode_e_t mode);

        float position();
        void addMotor(std::int8_t port);
        void removeMotor(std::int8_t port);
        bool isDone() const;
        bool sensorFailed() const;
        std::vector<std::int8_t> ports();
        std::optional<std::int8_t> sensorPort() const;

        /** @brief stop every mechanism */
        static void stopAll();
        static const std::vector<Mechanism*>& instances();

        struct Stats {
                float position, target, output;
                int mode, current;
                double temp;
        };

        Stats stats();
        std::string name; // shows up in the log

        MechanismSettings settings; // can be changed mid-run
    protected:
        enum class Mode { IDLE, MANUAL, POSITION, TIMED, UNTIL, HOME };
        virtual void update();

        /** @brief lets a subclass change the output, e.g. antijam */
        virtual float filter(float power) { return power; }

        void output(float power);
        void start(Mode mode);
        /** @brief true if moving this way would pass a soft limit or enter an unsafe position */
        bool blocked(float direction);

        pros::MotorGroup motors;
        std::optional<pros::Rotation> sensor;
        Mode mode = Mode::IDLE;
        float power = 0, target = 0, integral = 0, prevError = 0, lastOutput = 0;
        std::uint32_t startTime = 0, stallStart = 0, maxTime = 0;
        std::function<bool()> until;
        std::map<std::string, float> presets;
        std::vector<std::function<bool(float)>> interlocks;
        pros::RecursiveMutex mutex;
    private:
        void init();
};

using Lift = Mechanism;
using Arm = Mechanism;

struct Antijam {
        std::uint32_t detectMs = 250; // stalled this long = jammed
        float reverseSpeed = 100;
        std::uint32_t reverseMs = 150;
        int maxTries = 3;
        std::uint32_t spinupMs = 200; // ignore stalls right after starting
};

struct IntakeSettings {
        MechanismSettings motor = {};
        std::optional<Antijam> antijam = std::nullopt;
};

class Intake : public Mechanism {
    public:
        Intake(std::initializer_list<std::int8_t> ports, IntakeSettings config = {});

        void intake() { move(127); }

        void outtake() { move(-127); }

        void hold();
        /** @brief intake until the sensor reads closer than mm */
        Mechanism& intakeUntilDetected(pros::Distance& distance, int mm);

        void antijam(bool enabled) { antijamOn = enabled; }

        /** @brief briefly reverse when the optical sensor sees a hue in this range */
        void colorSort(pros::Optical& optical, double minHue, double maxHue, std::uint32_t ejectMs = 200);

        void colorSortOff() { sorter = nullptr; }
    protected:
        float filter(float power) override;
    private:
        std::optional<Antijam> jam;
        bool antijamOn = true;
        std::uint32_t jamStart = 0, reverseUntil = 0, ejectUntil = 0, ejectTime = 0, runStart = 0;
        int tries = 0;
        pros::Optical* sorter = nullptr;
        double hueMin = 0, hueMax = 0;
};

class Piston {
    public:
        /** @param port brain ADI port, 'A' to 'H' */
        explicit Piston(char port, bool reversed = false, bool startExtended = false);
        /** @brief on a 3-wire expander: smart port of the expander, then its ADI letter */
        Piston(std::uint8_t expander, char port, bool reversed = false, bool startExtended = false);
        void set(bool extended);

        void extend() { set(true); }

        void retract() { set(false); }

        void toggle() { set(!state); }

        void pulse(std::uint32_t ms);

        bool isExtended() const { return state; }

        void bind(pros::controller_digital_e_t button, pros::controller_id_e_t from = pros::E_CONTROLLER_MASTER);
        /** @brief total fires of all pistons, for estimating air use */
        static int fireCount();
        static const std::vector<Piston*>& instances();
        std::string name; // shows up in the log
    private:
        pros::adi::DigitalOut out;
        bool reversed, state;
};

struct ClawSettings {
        int clampMm = 40; // auto clamp distance
        float gripSpeed = 127;
        float openSpeed = -127;
        std::uint32_t openMs = 250;
};

/** @brief motor claw */
class Claw : public Mechanism {
    public:
        Claw(std::initializer_list<std::int8_t> ports, ClawSettings claw = {}, MechanismSettings settings = {});
        void open();
        void close();

        void toggle() { closed ? open() : close(); }

        /** @brief close when something is in range. Won't re-close until it leaves and returns */
        void autoClamp(pros::Distance& distance);

        void autoClamp(bool enabled) { clampOn = enabled; }

        /** @brief true if the motor has bogged down on something while closing */
        bool hasGrabbed();
    private:
        ClawSettings config;
        pros::Distance* sensorMm = nullptr;
        bool clampOn = false, armed = true, closed = false;
};

struct FlywheelSettings {
        float kV = 0.21f, kS = 0, kP = 0.5f;
        float readyRange = 100; // rpm
        float boost = 0; // extra power while far below target
};

class Flywheel : public Mechanism {
    public:
        Flywheel(std::initializer_list<std::int8_t> ports, float gearRatio, FlywheelSettings fly = {});
        void spin(float rpm);
        void waitUntilReady(std::uint32_t timeoutMs = 2000);
        float rpm();
    protected:
        void update() override;
    private:
        FlywheelSettings config;
        float ratio, targetRpm = 0;
};

/** @brief two sided toggle */
class Flipper : public Mechanism {
    public:
        using Mechanism::Mechanism;
        float flipAngle = 180;

        void flip() { moveTo(target + flipAngle); }

        void flipTo(float angle) { moveTo(angle); }

        void flipUntilColor(pros::Optical& optical, double minHue, double maxHue, int maxFlips = 3);
};

/** @brief catapult or puncher with a rotation sensor. angles are measured within one turn */
class Catapult : public Mechanism {
    public:
        Catapult(std::initializer_list<std::int8_t> ports, std::int8_t rotationPort, float loadAngle);
        bool autoReload = true;
        void load();
        /** @brief release, then reload if autoReload is on. Safe to call from a button */
        void fire(std::uint32_t releaseMs = 200);
    protected:
        void update() override;
    private:
        float loadAngle;
        volatile bool reloadNext = false; // reload once the release is done
};

/** @brief pneumatic PTO */
class PTO {
    public:
        /** @brief shift only */
        PTO(Piston& piston, std::uint32_t shiftMs = 150)
            : piston(piston),
              shiftMs(shiftMs) {}

        /**
         * @brief shift and hand motors from the drive to a mechanism.
         * drivePorts are signed as in the drive group, mechanismPorts as the mechanism needs them
         */
        PTO(Piston& piston, pros::MotorGroup& drive, Mechanism& mechanism, std::vector<std::int8_t> drivePorts,
            std::vector<std::int8_t> mechanismPorts, std::uint32_t shiftMs = 150)
            : piston(piston),
              shiftMs(shiftMs),
              drive(&drive),
              mechanism(&mechanism),
              drivePorts(drivePorts),
              mechanismPorts(mechanismPorts) {}

        void engage();
        void disengage();

        bool engaged() const { return piston.isExtended(); }
    private:
        Piston& piston;
        std::uint32_t shiftMs;
        pros::MotorGroup* drive = nullptr;
        Mechanism* mechanism = nullptr;
        std::vector<std::int8_t> drivePorts, mechanismPorts;
};
} // namespace echo
