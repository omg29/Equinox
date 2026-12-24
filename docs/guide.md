# Complete Guide

Every class, method and setting in Echo, with examples. New to Echo? Do the [tutorials](tutorials/1_getting_started.md)
first, then use this page to look things up.

**Contents**

1. [Basics](#basics)
2. [Setup](#setup)
3. [Chassis](#chassis)
4. [Bot](#bot)
5. [Motion extras](#motion-extras)
6. [Mechanisms](#mechanisms)
7. [Mechanism types](#mechanism-types)
8. [Pistons and PTO](#pistons-and-pto)
9. [Buttons and background tasks](#buttons-and-background-tasks)
10. [Autons](#autons)
11. [Position correction](#position-correction)
12. [Dashboard, logging and tuning](#dashboard-logging-and-tuning)
13. [Sensors](#sensors)
14. [Math and control helpers](#math-and-control-helpers)
15. [Terminal logger](#terminal-logger)
16. [Low-level odometry](#low-level-odometry)
17. [Common mistakes](#common-mistakes)

## Basics

### Units

| Thing | Unit |
| --- | --- |
| Distance | inches |
| Angle | degrees, unless a parameter says radians |
| Time | milliseconds |
| Power and speed | -127 to 127 |
| Mechanism position | degrees |
| Distance sensor thresholds in `Intake` and `Claw` | millimeters |

### Coordinates

Heading 0 points along +y and grows clockwise, so 90 points along +x. Your (0, 0) can be anywhere you like.

### Which header

| Include | You get | Start it with |
| --- | --- | --- |
| `echo/api.hpp` | everything | `echo::init(chassis, bot)` |
| `echo/chassis/chassis.hpp` | only the chassis | `chassis.calibrate()` |
| `echo/mechanism.hpp` | only the mechanisms | `echo::start()` |

Everything is in the `echo` namespace. The examples below assume `using namespace echo;`.

### Unit suffixes

`12_in` is 12 inches and `800_ms` is 800 milliseconds. They only make code easier to read: `12_in` and `12` are the same.

### Settings structs

Many functions take a struct with named settings. Write only the ones you want to change, **in the order the tables list
them**. C++ doesn't allow another order.

```cpp
bot.moveToPoint(0, 24, 2000, {.forwards = false, .maxSpeed = 80});
```

## Setup

<!-- global -->
```cpp
pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::MotorGroup leftMotors({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({4, 5, 6}, pros::MotorGearset::blue);
echo::Imu imu(7);
echo::Rotation verticalSensor(8);

TrackingWheel vertical(&verticalSensor, Omniwheel::NEW_2, -1);
Drivetrain drivetrain(&leftMotors, &rightMotors, 12, Omniwheel::NEW_325, 450, 2);
OdomSensors sensors(&vertical, nullptr, nullptr, nullptr, &imu);
ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 20);
ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);
Chassis chassis(drivetrain, linearController, angularController, sensors);
Bot bot(chassis, drivetrain);

void initialize() { echo::init(chassis, bot); }
```

### Drivetrain

`Drivetrain(leftMotors, rightMotors, trackWidth, wheelDiameter, rpm, horizontalDrift)`

| Parameter | Meaning |
| --- | --- |
| `leftMotors`, `rightMotors` | pointers to the motor groups. Set the right gearset, or distances will be wrong |
| `trackWidth` | inches between the left and right wheels |
| `wheelDiameter` | inches, usually an `Omniwheel` constant |
| `rpm` | speed of the wheels, after gearing |
| `horizontalDrift` | how fast `moveToPose` takes corners. Start with 2, or 8 with traction wheels |

### Omniwheel

Real measured sizes. `NEW_2`, `NEW_275`, `OLD_275`, `NEW_275_HALF`, `OLD_275_HALF`, `NEW_325`, `OLD_325`, `NEW_325_HALF`,
`OLD_325_HALF`, `NEW_4`, `OLD_4`, `NEW_4_HALF`, `OLD_4_HALF`. `HALF` means half-cut.

### TrackingWheel

| Constructor | Use it for |
| --- | --- |
| `TrackingWheel(rotationSensor, wheelDiameter, distance, gearRatio = 1)` | a V5 rotation sensor |
| `TrackingWheel(encoder, wheelDiameter, distance, gearRatio = 1)` | a 3-wire optical shaft encoder |
| `TrackingWheel(motorGroup, wheelDiameter, distance, rpm)` | drive motors |

`distance` is inches from the center of rotation. For a vertical wheel, left is negative. For a horizontal wheel, back is
negative. Pass all sensors as pointers.

| Method | What it does |
| --- | --- |
| `reset()` | set the distance to 0. `calibrate` does this for you |
| `getDistanceTraveled()` | inches traveled, or NaN if the sensor is unplugged |
| `getOffset()` | the `distance` you gave it |
| `getType()` | 1 for a motor group, 0 for anything else |

### OdomSensors

`OdomSensors(vertical1, vertical2, horizontal1, horizontal2, imu)`. Use `nullptr` for anything you don't have. Missing
vertical wheels are replaced by the drive motors. If the IMU drops out, odom uses the wheels until it comes back.

### ControllerSettings

`ControllerSettings(kP, kI, kD, windupRange, smallError, smallErrorTimeout, largeError, largeErrorTimeout, slew)`

You need one for driving (inches) and one for turning (degrees).

| Parameter | Meaning |
| --- | --- |
| `kP`, `kI`, `kD` | PID gains |
| `windupRange` | the integral only builds up while the error is within this range. 0 = always |
| `smallError`, `smallErrorTimeout` | finish after being this close for this long |
| `largeError`, `largeErrorTimeout` | a looser backup, in case it never gets that close |
| `slew` | most the power can change every 10 ms. 0 = no limit |

## Chassis

The LemLib-style chassis. If you use `Bot`, call the motions on `bot` instead: it has the same ones, plus extras. Don't
mix the two in one auton.

`Chassis(drivetrain, linearSettings, angularSettings, sensors, throttleCurve, steerCurve)`. The two curves are optional
[drive curves](#drivecurve-and-expodrivecurve), passed as pointers.

### Position

| Method | What it does |
| --- | --- |
| `calibrate(calibrateIMU = true)` | calibrate the IMU and start odometry. Takes about 2 seconds, keep the robot still. `echo::init` calls it |
| `setPose(x, y, theta, radians = false)` | set the position |
| `setPose(pose, radians = false)` | the same, with a `Pose` |
| `getPose(radians = false, standardPos = false)` | the position. `standardPos` gives a math-style angle: 0 along +x, counterclockwise |
| `resetLocalPosition()` | set x and y to 0 and keep the heading |

### Motions

Each motion starts right away and lets your code continue. The next motion waits for it. Pass `async = false` as the last
argument to wait instead.

| Method | What it does |
| --- | --- |
| `moveToPoint(x, y, timeout, params, async)` | drive to a point, any final heading |
| `moveToPose(x, y, theta, timeout, params, async)` | drive to a point and arrive at a heading |
| `turnToHeading(theta, timeout, params, async)` | turn on the spot to a heading |
| `turnToPoint(x, y, timeout, params, async)` | turn on the spot to face a point |
| `swingToHeading(theta, lockedSide, timeout, params, async)` | turn with one side of the drive locked |
| `swingToPoint(x, y, lockedSide, timeout, params, async)` | the same, to face a point |
| `follow(path, lookahead, timeout, forwards = true, async = true, mirror = false)` | follow a path file with pure pursuit |

`lockedSide` is `DriveSide::LEFT` or `DriveSide::RIGHT`.

### Motion parameters

| Setting | Default | Meaning | Used by |
| --- | --- | --- | --- |
| `forwards` | `true` | `false` drives backwards, or faces the point with the back | point, pose, turnToPoint, swingToPoint |
| `direction` | `AUTO` | `AngularDirection::CW_CLOCKWISE`, `CCW_COUNTERCLOCKWISE` or `AUTO` (shortest) | turns, swings |
| `horizontalDrift` | 0 | corner speed, 0 = use the drivetrain's | pose |
| `lead` | 0.6 | 0 to 1, higher makes a wider curve | pose |
| `maxSpeed` | 127 | top speed | all |
| `minSpeed` | 0 | slowest speed. Above 0, the motion ends without settling, for chaining | all |
| `earlyExitRange` | 0 | end this far before the target. Only works with `minSpeed` | all |

The structs are `MoveToPointParams`, `MoveToPoseParams`, `TurnToHeadingParams`, `TurnToPointParams`,
`SwingToHeadingParams` and `SwingToPointParams`. You never need to type the names, `{...}` is enough.

```cpp
chassis.moveToPose(24, 24, 90, 3000, {.lead = 0.4, .minSpeed = 60, .earlyExitRange = 4});
chassis.turnToHeading(180, 1000, {.direction = AngularDirection::CW_CLOCKWISE});
chassis.swingToHeading(90, DriveSide::LEFT, 1000);
chassis.waitUntilDone();
```

### Paths

Make a path at [path.jerryio.com](https://path.jerryio.com) in the LemLib format, and save it in your project's `static`
folder. Load it with `ASSET`, outside any function. The dot in the file name becomes an underscore.

<!-- global -->
```cpp
ASSET(example_txt); // static/example.txt

void autonomous() { bot.follow(example_txt, 12, 4000); }
```

A larger lookahead is faster and smoother, a smaller one stays closer to the path. `ASSET_LIB` does the same for files in
`static.lib`, which is for people building their own library.

### Waiting and cancelling

| Method | What it does |
| --- | --- |
| `waitUntil(dist)` | wait until the motion has covered this many inches, or degrees for turns |
| `waitUntilDone()` | wait until the motion ends |
| `isInMotion()` | true while a motion is running |
| `cancelMotion()` | end the running motion |
| `cancelAllMotions()` | also drop the one waiting |

### Driver control

Inputs are -127 to 127. Pass `disableDriveCurve = true` to skip the drive curves.

| Method | What it does |
| --- | --- |
| `tank(left, right, disableDriveCurve = false)` | one stick per side |
| `arcade(throttle, turn, disableDriveCurve = false, desaturateBias = 0.5)` | one axis to drive, one to turn. At full power, a bias of 0 favors driving and 1 favors turning |
| `curvature(throttle, turn, disableDriveCurve = false)` | like a car: turn sets how tight the curve is |

### Advanced

| Member | What it does |
| --- | --- |
| `setBrakeMode(mode)` | for example `pros::E_MOTOR_BRAKE_HOLD` |
| `lateralPID`, `angularPID` | the live [PIDs](#pid), so you can change gains mid-run |
| `speedCap` | extra limit on motion power. `Bot` controls this for `slowBefore` and `slowAfter`, so leave it alone if you use `Bot` |
| `capSpeed(left, right)` | scale two powers down to `speedCap`. The motions use it |

## Bot

Wraps the chassis and adds everything in [Motion extras](#motion-extras), plus mirroring, field positions, profiles and a
driver mode.

`Bot(chassis, drivetrain, settings = {})`. It needs the shared task, which `echo::init` starts.

### Motions

`moveToPoint`, `moveToPose`, `turnToHeading`, `turnToPoint`, `swingToHeading` and `swingToPoint` take the same arguments
as on [Chassis](#motions), without `async`. These are new:

| Method | What it does |
| --- | --- |
| `follow(path, lookahead, timeout, forwards = true)` | follow a path |
| `pivot(heading, timeout, params = {})` | turn around a point beside the robot |
| `driveUntil(sensor, inches, timeout, speed = 50)` | drive straight until a distance sensor reads this close. Negative speed goes backwards |
| `profileDrive(inches, timeout)` | drive straight with smooth acceleration. Negative goes backwards |
| `profileTurn(heading, timeout)` | turn with smooth acceleration |

`PivotParams`:

| Setting | Default | Meaning |
| --- | --- | --- |
| `radius` | 12 | inches from the robot's center to the pivot point |
| `side` | `Side::RIGHT` | which side the pivot point is on, `Side::LEFT` or `Side::RIGHT` |

```cpp
bot.pivot(90, 1500, {.radius = 10, .side = Side::LEFT});
bot.driveUntil(frontSensor, 4, 2000);
bot.profileDrive(36, 2500);
bot.waitUntilDone();
```

### Waiting and cancelling

| Method | What it does |
| --- | --- |
| `waitUntilDone()` | wait until every motion is done |
| `waitUntil(distance)` | wait until the motion has covered this many inches, or degrees for turns. Returns early if the motion ends first |
| `collided()` | true if [`collision`](#collision) ended the last motion |
| `endMotion()` | end the running motion and go on with the next. Its unfinished actions still run |
| `cancel()` | drop the running motion, its unfinished actions, and motions waiting to start |

### Position

| Method | What it does |
| --- | --- |
| `setPose(x, y, heading)` | set the position. Waits for running motions first |
| `getPose()` | the position, mirrored if `mirror` is on |
| `rawPose()` | the position, never mirrored |
| `zero()` | make this spot (0, 0) and keep the heading |
| `mirror(enabled)` | flip x and heading for every motion, path and pose, so one auton works on both sides |

Use these instead of `chassis.setPose`, which would lose the field position below.

```cpp
bot.mirror(true); // call it before setPose
bot.setPose(24, 0, 90);
bot.moveToPoint(48, 0, 2000);
```

### Field position

Distance resets and the localizer need to know where you really are on the field, measured from its center. Your own
(0, 0) stays wherever you put it.

| Method | What it does |
| --- | --- |
| `setFieldPose(x, y, heading)` | tell it once where the robot is on the field |
| `hasFieldPose()` | true once you have |
| `fieldPose()` | where the robot is on the field |
| `correctFieldPosition(x, y)` | fix the position without moving your (0, 0). The resets use this |

### Driver control

Call `drive` every loop. Arcade uses left stick up/down and right stick left/right.

<!-- global -->
```cpp
void opcontrol() {
    DriverProfile driver {.curve = 1.02, .headingHold = 1.5};
    while (true) {
        bot.drive(controller, driver);
        pros::delay(10);
    }
}
```

`DriverProfile`:

| Setting | Default | Meaning |
| --- | --- | --- |
| `deadband` | 5 | ignore stick movement smaller than this |
| `curve` | 1.019 | 1 is linear, higher is gentler near the middle |
| `tank` | `false` | tank instead of arcade |
| `headingHold` | 0 | keeps you straight when you aren't turning. It's a kP, 0 = off. Arcade only |
| `turnScale` | 1 | make turning slower or faster. Arcade only |

### BotSettings

The third argument to `Bot`, or change `bot.settings` at any time.

| Setting | Default | Meaning |
| --- | --- | --- |
| `turnKP`, `turnKD` | 2, 10 | gains for `pivot`. `turnKP` also keeps `profileDrive` straight |
| `accel` | 8 | most the power can rise every 10 ms in `pivot` and `driveUntil` |
| `turnSettleRange` | 1.5 | degrees that count as done for `pivot` |
| `settleTime` | 120 | how long it has to stay there |
| `liftHeight` | none | a function returning 0 (down) to 1 (up). Turns on anti-tip |
| `tippyAccel` | 2 | `accel` with the lift all the way up |
| `maxVel` | 0 | profile top speed in in/s. 0 = 85% of what the drive can do |
| `maxAccel` | 80 | profile acceleration in in/s² |
| `kS` | 8 | power needed to just start moving |
| `kV` | 0 | power per in/s. 0 = worked out from the drivetrain |
| `kA` | 0.2 | power per in/s² |
| `kX` | 6 | how hard profiles correct a position error |

Anti-tip covers `drive` in arcade mode, `pivot` and `driveUntil`, not the other motions.

### Debugging and tuning

| Member | What it does |
| --- | --- |
| `stepMode` | set to `true` and each motion waits for controller A. Turn it off for matches |
| `stats()` | a `Bot::Stats` with `motion` (count), `running`, `targetX`, `targetY`, `error`, `leftPower`, `rightPower`, `collided` |
| `motorPorts()` | every drive port |
| `autotuneTurn(rounds = 8)` | try turning gains on the spot and keep the best. `cancel()` stops it |
| `autotuneDrive(rounds = 8)` | the same for driving, 24 in out and back |

Autotune prints kP and kD. With an SD card they are also [saved](#what-is-saved) and used after a restart. Copy them into
your controller settings once you like them. It does nothing while a competition switch or field control is connected.

## Motion extras

Every `Bot` motion takes these. There is [an example of each](./tutorials/10_motion_extras.md) in the tutorials.

```cpp
bot.moveToPoint(0, 48, 3000)
    .slowBefore(12_in, 50) // at most 50 power in the last 12 inches
    .after(10_in, [] { lift.moveTo(300); }) // 10 inches after starting
    .before(4_in, [] { intake.stop(); }) // 4 inches before the target
    .then([] { clamp.extend(); }); // when it ends
```

| Method | What it does |
| --- | --- |
| `slowBefore(distance, speed)` | cap the speed once this close to the target, in inches, or degrees for turns. Add several for steps. For `driveUntil`, it's how far the sensor still has to go, and for `follow`, how much of the path is left |
| `slowAfter(distance, speed)` | cap the speed after moving this far from the start, in inches, or degrees for turns |
| `after(distance, action)` | run something after this much movement, in inches, or degrees for turns |
| `before(distance, action)` | run something once this close to the target, in inches, or degrees for turns. Works like `slowBefore` for `driveUntil` and `follow` |
| `afterMs(ms, action)` | run something after this much time |
| `then(action)` | run something when the motion ends. One per motion |
| `collision(enabled, ms = 300)` | end after pushing against something for this long. Off by default, see [below](#collision) |
| `wait()` | wait for this motion. `waitUntilDone()` on `bot` does the same for all of them |

Good to know:

- The motion starts at the end of the statement. Don't store it in a variable, or it won't start until that goes out of
  scope.
- If the motion ends before reaching an `after` or `before` distance, the action runs at the end, so mechanisms aren't left behind.
  Only `bot.cancel()` skips it.
- Actions run on the shared task, so they must not wait or delay. For something with several steps, run a
  [Sequence](#sequence).
- A motion started inside an action runs next, before the rest of the auton.

### Collision

Turn it on for moves that drive into a wall or goal on purpose.

```cpp
bot.moveToPoint(0, 60, 3000).collision(true, 300).wait();
if (bot.collided()) bot.setPose(0, 55, 0); // where the robot is when it's flat against the wall
```

It starts counting when the motors are pushing but the position barely changes: less than 0.5 inches and 2 degrees. The
robot keeps pushing for that many milliseconds, which squares it up, then the motion ends and the next one starts. If the
robot moves, even just turning to line up, the count starts over.

- `bot.collided()` is true if that's how the last motion ended. Check it after `waitUntilDone()`.
- Aim a few inches past the wall. Near the target the power gets too low to count as pushing (under 20).
- Slipping wheels only count with a vertical tracking wheel. Without one, spinning wheels look like driving.
- The motion's `timeout` still applies.

## Mechanisms

`Mechanism` is anything with motors. `Lift` and `Arm` are other names for it, and the
[other types](#mechanism-types) build on it.

- `Mechanism(ports, settings = {})` uses the motor encoders
- `Mechanism(ports, rotationPort, settings = {})` uses a rotation sensor

Negative ports are reversed. Create them as globals.

<!-- global -->
```cpp
Lift arm({-11, 12}, 13, {.kP = 1.5, .kD = 4, .kG = 8, .minPos = 0, .maxPos = 700});

onStart armSetup([] { // runs once, inside echo::init or echo::start
    arm.name = "arm";
    arm.zero();
    arm.addPreset("score", 450);
    arm.bind(pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2, 8);
});
```

### Moving

All of these return right away. Add `.wait()` to wait.

| Method | What it does |
| --- | --- |
| `move(speed)` | run until told otherwise |
| `moveTo(position)` | go to a position and hold it |
| `moveTo("preset")` | go to a named position. An unknown name does nothing |
| `nudge(delta)` | move the target by this many degrees |
| `moveFor(ms, speed = 127)` | run for a time, then stop |
| `moveUntil(condition, speed = 127)` | run until the condition is true, then stop |
| `home(speed = 40)` | drive down into the hard stop, then zero there. Gives up after 3 seconds |
| `stop()` | stop and brake |
| `timeout(ms)` | give up after this long. A `moveTo` holds where it got to, the others stop |
| `wait()` | wait until done, 5 seconds at most |

```cpp
lift.moveTo("score").timeout(1500).wait();
intake.moveFor(800_ms);
lift.moveUntil([] { return limitSwitch.get_value(); }, -60);
```

### Setup

| Method | What it does |
| --- | --- |
| `zero()` | call this position 0 |
| `addPreset(name, position)` | name a position |
| `addInterlock(rule)` | `rule(position)` returns false for positions that aren't safe right now |
| `bind(forward, reverse, step = 0, controller = master)` | hold a button to move. With a step, it moves the target by that much every 10 ms and holds when released |
| `setBrakeMode(mode)` | for example `pros::E_MOTOR_BRAKE_HOLD` |
| `name` | what the log and dashboard call it |
| `settings` | can be changed at any time |

```cpp
// don't lower past 200 while the clamp is out
lift.addInterlock([](float position) { return !clamp.isExtended() || position >= 200; });
```

`moveTo` refuses an unsafe target. The other moves stop before entering an unsafe position, but can always move back out.
`home` ignores soft limits and interlocks.

### Checking

| Method | What it does |
| --- | --- |
| `position()` | degrees, from the rotation sensor if there is one |
| `isDone()` | true if at the target, or stopped. Always true for `move`, which has no end |
| `sensorFailed()` | true if the rotation sensor isn't answering |
| `stats()` | a `Mechanism::Stats` with `position`, `target`, `output`, `mode`, `current` (mA), `temp` (°C). Modes: 0 idle, 1 manual, 2 position, 3 timed, 4 until, 5 home |
| `ports()`, `sensorPort()` | the ports it uses |
| `Mechanism::stopAll()` | stop every mechanism |
| `Mechanism::instances()` | a list of every mechanism |

If the sensor fails during a `moveTo`, the mechanism stops instead of running away. Step binds fall back to plain power.

### MechanismSettings

| Setting | Default | Meaning |
| --- | --- | --- |
| `kP`, `kI`, `kD` | 1, 0, 0 | gains for `moveTo`. The integral has no limit, so keep `kI` tiny |
| `kG` | 0 | constant power that holds it up against gravity |
| `minPos`, `maxPos` | none | soft limits in degrees |
| `maxSpeed` | 127 | top speed up |
| `downSpeed` | same as `maxSpeed` | top speed down |
| `downKP` | same as `kP` | a different kP going down |
| `slew` | 0 | most the power can change every 10 ms. 0 = no limit |
| `settleRange` | 5 | degrees that count as done |
| `currentLimit` | 0 | mA per motor. 0 = leave it alone |
| `maxTemp` | 0 | halve the power above this many °C. 0 = off |
| `stallStopMs` | 0 | stop after being stuck this long. 0 = off. Not for `moveTo` |

### Making your own type

Inherit from `Mechanism` and override `filter(power)` to change the output, or `update()` to replace the control. Both run
every 10 ms, so never wait in them.

<!-- global -->
```cpp
class SlowStart : public Mechanism {
    public:
        using Mechanism::Mechanism;
    protected:
        // half power for the first half second
        float filter(float power) override { return pros::millis() - startTime < 500 ? power / 2 : power; }
};
```

| Protected member | What it is |
| --- | --- |
| `update()`, `filter(power)` | the two functions to override |
| `output(power)` | send power, with speed limits, slew, `filter` and temperature limits applied |
| `start(mode)` | switch mode and restart the timers |
| `blocked(direction)` | true if a soft limit or interlock is in the way |
| `motors`, `sensor` | the PROS devices |
| `mode`, `power`, `target`, `startTime` | what it's doing now. `Mode` is `IDLE`, `MANUAL`, `POSITION`, `TIMED`, `UNTIL` or `HOME` |

## Mechanism types

These can do everything a `Mechanism` can, plus the following.

### Intake

`Intake(ports, config = {})`. `IntakeSettings` has `motor` (a `MechanismSettings`) and `antijam` (an `Antijam`, off unless
you set it).

<!-- global -->
```cpp
Intake roller({14}, {.motor = {.maxSpeed = 110}, .antijam = Antijam {.detectMs = 200}});
```

| Method | What it does |
| --- | --- |
| `intake()`, `outtake()` | full speed in or out |
| `hold()` | stop and hold the motor in place |
| `intakeUntilDetected(distanceSensor, mm)` | intake until something is closer than this |
| `antijam(enabled)` | turn antijam on or off. It needs `antijam` in the settings |
| `colorSort(optical, minHue, maxHue, ejectMs = 200)` | reverse briefly when it sees this color. For red, wrap around: 340 to 20 |
| `colorSortOff()` | stop sorting |

`Antijam` reverses for a moment when the intake is stuck. It only works while intaking.

| Setting | Default | Meaning |
| --- | --- | --- |
| `detectMs` | 250 | stuck for this long counts as a jam |
| `reverseSpeed` | 100 | reverse power |
| `reverseMs` | 150 | reverse time |
| `maxTries` | 3 | give up after this many in a row |
| `spinupMs` | 200 | ignore the first moments after starting |

### Claw

A motor claw. `Claw(ports, claw = {}, settings = {})`

| Method | What it does |
| --- | --- |
| `open()`, `close()`, `toggle()` | closing keeps squeezing until you open it |
| `autoClamp(distanceSensor)` | close by itself when something is in range. It won't close again until that leaves |
| `autoClamp(enabled)` | turn that on or off |
| `hasGrabbed()` | true if the motor is working hard against something |

| `ClawSettings` | Default | Meaning |
| --- | --- | --- |
| `clampMm` | 40 | auto clamp distance, mm |
| `gripSpeed` | 127 | closing power |
| `openSpeed` | -127 | opening power |
| `openMs` | 250 | how long to run when opening |

### Flywheel

`Flywheel(ports, gearRatio, fly = {})`. `gearRatio` is wheel speed divided by motor speed.

| Method | What it does |
| --- | --- |
| `spin(rpm)` | hold this wheel speed. 0 stops |
| `rpm()` | the wheel speed now |
| `waitUntilReady(timeoutMs = 2000)` | wait until it's up to speed |

| `FlywheelSettings` | Default | Meaning |
| --- | --- | --- |
| `kV` | 0.21 | power per motor rpm |
| `kS` | 0 | power needed to start moving |
| `kP` | 0.5 | correction for speed error |
| `readyRange` | 100 | rpm that counts as ready |
| `boost` | 0 | extra power while far below the target |

```cpp
flywheel.spin(2800);
flywheel.waitUntilReady();
```

### Flipper

A two-sided toggle arm. Same constructors as `Mechanism`.

| Member | What it does |
| --- | --- |
| `flipAngle` | degrees per flip, 180 by default |
| `flip()` | flip once |
| `flipTo(angle)` | go to an angle |
| `flipUntilColor(optical, minHue, maxHue, maxFlips = 3)` | keep flipping until it sees the color. This waits, so only use it in autons |

### Catapult

A catapult or puncher. `Catapult(ports, rotationPort, loadAngle)`

| Member | What it does |
| --- | --- |
| `load()` | turn until the sensor is within 4° of `loadAngle`. Gives up after 2 seconds |
| `fire(releaseMs = 200)` | release, then reload |
| `autoReload` | set to `false` to skip the reload |

A very fast catapult can pass the 4° window between two checks. Slow it with `settings.maxSpeed` if it skips.

## Pistons and PTO

### Piston

- `Piston(port, reversed = false, startExtended = false)` for the brain's 3-wire ports, `'A'` to `'H'`
- `Piston(expander, port, reversed = false, startExtended = false)` for a 3-wire expander on a smart port

| Method | What it does |
| --- | --- |
| `extend()`, `retract()`, `toggle()` | what they say |
| `set(extended)` | true extends |
| `pulse(ms)` | switch, then switch back after this long |
| `isExtended()` | the last thing it was told to do. There is no sensor |
| `bind(button, controller = master)` | toggle with a button |
| `name` | what the log calls it |
| `Piston::fireCount()` | how often all pistons have fired, for estimating air use |
| `Piston::instances()` | a list of every piston |

### PTO

Moves motors between the drive and a mechanism.

- `PTO(piston, shiftMs = 150)` only shifts the piston
- `PTO(piston, driveGroup, mechanism, drivePorts, mechanismPorts, shiftMs = 150)` also hands over the motors

Do this for each side of the drive that gives up motors. Sign the ports the way each group needs them.

<!-- global -->
```cpp
Piston shifter('H');
PTO pto(shifter, leftMotors, lift, {-3}, {3});

void liftWithDrive() {
    pto.engage(); // motor 3 now powers the lift
    lift.moveTo(400).wait();
    pto.disengage();
}
```

| Method | What it does |
| --- | --- |
| `engage()` | give the motors to the mechanism. Waits `shiftMs` |
| `disengage()` | give them back. Waits `shiftMs` |
| `engaged()` | true while the mechanism has them |

`Mechanism::addMotor(port)` and `removeMotor(port)` are what it uses, and you can call them yourself.

## Buttons and background tasks

Echo runs one shared task every 10 ms for mechanisms, triggers and buttons. `echo::init` starts it.

| Function | What it does |
| --- | --- |
| `onPress(button, action, controller = master)` | run something when a button is pressed in driver control |
| `when(condition, action)` | run something each time the condition becomes true |
| `every(function)` | run something every 10 ms |
| `onStart name(function)` | a global object that runs setup code once at start |
| `start()` | start the task. Only needed without `echo::init` |
| `claimButton(button, controller = master)` | mark a button as used, so double bindings are reported |
| `buttonClashes()` | the double bindings, or an empty string |
| `onSchedulerTask()` | true if this code is running on the shared task |

**Nothing on the shared task may wait.** A `pros::delay` there freezes every mechanism. `wait()` returns immediately there
for the same reason. Use a [Sequence](#sequence) instead.

```cpp
onPress(pros::E_CONTROLLER_DIGITAL_A, [] { clamp.toggle(); });
onPress(pros::E_CONTROLLER_DIGITAL_X, [] { lift.moveTo(0); }, pros::E_CONTROLLER_PARTNER);
when([] { return limitSwitch.get_value(); }, [] { lift.zero(); });
```

### Sequence

Steps that run in order without blocking your drive code. Starting one cancels whichever one is running.

<!-- global -->
```cpp
Sequence score;

onStart scoreSetup([] {
    score.step([] { lift.moveTo(300); })
        .until([] { return lift.isDone(); })
        .step([] { clamp.retract(); })
        .delay(200)
        .step([] { lift.moveTo(0); });
    score.bind(pros::E_CONTROLLER_DIGITAL_Y);
});
```

| Method | What it does |
| --- | --- |
| `step(action)` | do something |
| `delay(ms)` | wait |
| `until(condition, timeoutMs = 2000)` | wait for something. After the timeout it goes on anyway |
| `run()` | start it |
| `bind(button, controller = master)` | start it with a button |
| `Sequence::cancel()` | stop the running one |

It stops when the match mode changes. Create sequences as globals.

## Autons

### AutonSelector

Pick an auton on the brain screen. Tap left or right of the top strip.

<!-- global -->
```cpp
AutonSelector selector;

void setup() { // call this in initialize(), after echo::init
    selector.add("left side", [] {
        bot.mirror(false);
        leftAuton();
    });
    selector.add("right side", [] {
        bot.mirror(true);
        leftAuton();
    });
    selector.start(); // after every add
}

void autonomous() { selector.run(); }
```

| Method | What it does |
| --- | --- |
| `add(name, route)` | add an auton |
| `start()` | show the selector |
| `run()` | run the selected one and wait for it |
| `selected()` | its name |
| `step(direction)` | 1 for the next, -1 for the previous |

It's locked while a match is running. With an SD card, the choice is [saved](#what-is-saved), so it's still picked after a
restart. Check the screen before a match anyway.

### Route

Split a long auton, like skills, into sections. Then you can test from the middle.

<!-- global -->
```cpp
Route skills;

onStart skillsSetup([] {
    skills.section("first goal", 0, 0, 0, [] { bot.moveToPoint(0, 24, 2000); })
        .section("second goal", 0, 24, 0, [] { bot.moveToPoint(24, 24, 2000); });
});

void runSkills() { skills.run(bot, "second goal"); } // leave out the name to run all of it
```

| Method | What it does |
| --- | --- |
| `section(name, x, y, heading, body)` | add a section and where the robot is when it starts |
| `run(bot, from = "")` | run from this section to the end |

The position is only set for the first section you run. If no section has that name, nothing runs.

## Position correction

### DistanceReset

Uses distance sensors pointed at the field walls to fix x and y. Needs `bot.setFieldPose` first.

<!-- global -->
```cpp
// port, x and y from the robot's center (right and forward are positive), direction it faces (90 = right)
std::vector<WallSensor> walls {{15, -6, 0, -90}, {16, 6, 0, 90}};
DistanceReset wallReset(bot, walls);

void resetExample() {
    bot.setFieldPose(-48, -60, 0);
    wallReset.reset();
}
```

| Method | What it does |
| --- | --- |
| `DistanceReset(bot, sensors, settings = {})` | don't also create an `echo::Distance` on these ports, or the port check reports them twice |
| `reset(blend = 1)` | fix the position now. Returns how many sensors it used. A smaller blend only goes part of the way |
| `continuous(enabled, blend = 0.02)` | keep correcting a little all the time |

`WallSensor` has `port`, `x`, `y` and `facing`.

| `ResetSettings` | Default | Meaning |
| --- | --- | --- |
| `halfField` | 70.2 | inches from the center to a wall. Measure yours |
| `maxAngle` | 15 | ignore a sensor this many degrees off square |
| `maxJump` | 6 | ignore a reading this far from odometry |
| `minConfidence` | 40 | ignore a weak reading, 0 to 63 |

### Localizer

A particle filter that combines odometry with the same wall sensors, and corrects odometry a little at a time. Use this or
`continuous`, not both.

| Method | What it does |
| --- | --- |
| `Localizer(bot, sensors, settings = {})` | same sensor list as `DistanceReset` |
| `start()` | needs `bot.setFieldPose` first |
| `stop()` | stop correcting |
| `spread()` | how unsure it is, in inches. Lower is better |

| `LocalizerSettings` | Default | Meaning |
| --- | --- | --- |
| `particles` | 300 | more is steadier but slower |
| `halfField` | 70.2 | inches from the center to a wall |
| `odomNoise` | 0.08 | inches of doubt per inch driven |
| `sensorNoise` | 1.5 | inches |
| `blend` | 0.1 | how hard each update pulls |
| `maxSpread` | 4 | only correct when it is at least this sure |

It only knows about the outer walls. Goals and robots in front of a sensor make it less accurate.

## Dashboard, logging and tuning

### init and Options

`init(chassis, bot, options = {})` starts the shared task, calibrates, shows the dashboard, checks ports, and starts
logging.

```cpp
echo::init(chassis, bot, {.logging = false});
```

| `Options` | Default | Meaning |
| --- | --- | --- |
| `controllerDashboard` | `true` | battery, hottest motor and auton on the controller |
| `brainScreen` | `true` | selector and live values on the brain. Tap below the top strip to change page |
| `logging` | `true` | record to the SD card |

| Function | What it does |
| --- | --- |
| `setStatus(text)` | show a message on the controller, 15 characters at most |
| `activeSelector()` | the selector in use, or `nullptr` |
| `startDashboard(bot, options)` | what `init` calls. Rarely needed |

### Logging and 3D replay

With an SD card in the brain, every run is saved as `/usd/run001.csv`, `run002.csv` and so on, 20 rows a second. To watch
one, open `tools/log_viewer.html` from the repository in a browser and drop the file in. It needs no internet. There's a
`sample_run.csv` next to it to try.

Each row has the position, speed, current motion and its error, both controllers, battery, every motor's speed, current,
temperature and voltage, every mechanism and piston, and every [Echo sensor](#sensors). Pulling the power loses about a
second at most.

In the viewer you can play, slow down, or drag through the run, follow the robot with the camera, graph any value, and
jump to problems such as timeouts, collisions, unplugged ports and hot motors.

**Call `bot.setFieldPose` at the start of your auton**, so the replay knows where on the field the robot was. Without it,
type the start position into the viewer.

| Function | What it does |
| --- | --- |
| `logEvent(text)` | add a note to the log |
| `logValue(name, function)` | also record a number of your own. Call it before `init` |
| `startLogging(bot, periodMs = 50)` | what `init` calls. Returns false without an SD card |
| `takeEvents()` | the notes waiting to be written. The logger uses this, so calling it yourself takes them out of the log |

Name your mechanisms in an `onStart`, so the names are set before logging starts.

#### Your robot in 3D

Tell the replay where your mechanisms are. Without this it guesses.

<!-- global -->
```cpp
onStart modelSetup([] {
    lift.name = "lift";
    robotModel()
        .body(14, 15, 9) // width, length, height
        .slide(lift, {.y = -3, .z = 9, .length = 26, .angle = 90, .scale = 0.035}) // goes up 0.035 in per degree
        .arm(clamp, {.y = 5, .z = 9, .length = 6, .scale = 45, .on = "lift"}) // rides on the lift
        .roller(intake, {.y = 8, .z = 3, .length = 3, .width = 11});
});
```

You don't have to get the numbers right in code: change them in the viewer's **Robot** tab until it looks like your robot,
then press **Copy C++**.

| Shape | Moves like |
| --- | --- |
| `arm` | a 2-bar, swinging around its mounting point. Parts on it turn with it |
| `fourBar` | an arm that keeps the parts on it level. Mechanisms only |
| `slide` | a straight line, such as an elevator lift or a plain piston |
| `roller` | spins, such as an intake or flywheel. Mechanisms only |
| `claw` | two jaws that open as the position goes up |

The first argument is a mechanism or a piston. `body(width, length, height)` sets the frame size.

| `PartShape` | Default | Meaning |
| --- | --- | --- |
| `x`, `y`, `z` | 0 | inches right, forward and up from the center of the robot at floor level, with every mechanism at 0 |
| `length`, `width` | depends on the shape | inches. For a roller, `length` is its diameter |
| `angle` | 0 | which way it points at 0. 0 = forward, 90 = up, 180 = back |
| `scale` | depends on the shape | how far it moves per degree of the mechanism: degrees, or inches for a slide. For a piston, its full travel. Negative reverses it |
| `on` | the robot | the name of the mechanism or piston it's mounted on |

`robotModel()` always returns the same `RobotModel`. `json()` is what gets written at the top of the log.

### StartupCheck

`StartupCheck().run()` checks that every port is plugged in and used once, and that no button is bound twice. It rumbles and
shows the problems, and returns true if all is well. `init` runs it. It knows about the drive, mechanisms, expanders and
[Echo sensors](#sensors), but not pistons on the brain's own ports.

### Tuner

Change values live from the controller.

<!-- global -->
```cpp
Tuner tuner;

onStart tunerSetup([] {
    tuner.add("lift kP", lift.settings.kP, 0.1).add("lift kD", lift.settings.kD, 0.5);
    tuner.start();
});
```

| Method | What it does |
| --- | --- |
| `add(name, value, step)` | `value` must be a `float` that keeps existing, like a setting |
| `start()` | left and right pick a value, up and down change it |

It's off while a competition switch or field control is connected. The arrow buttons it uses aren't checked for clashes.
With an SD card, changes are [saved](#what-is-saved).

### What is saved

With an SD card in the brain, `/usd/echo.txt` keeps the selected auton, what autotune found, and `Tuner` changes. They are
written half a second after the last change.

**Your code wins.** Saved gains are only used while your code still has the numbers they were tuned from. Change the
number in your code and the saved one is ignored. When saved gains are used, it's printed and logged at startup. Delete
the file to forget everything.

## Sensors

`echo::Distance`, `echo::Optical`, `echo::Rotation` and `echo::Imu` are the PROS classes, except the startup check knows
about them. Every PROS method works on them. Each takes a port.

### DualImu

Two IMUs that act as one. It averages them, and carries on with one if the other drops out.

`DualImu(portA, portB, scaleA = 1, scaleB = 1)`. A scale fixes drift: real degrees turned divided by degrees reported.

<!-- global -->
```cpp
DualImu twoImus(17, 12);
OdomSensors twoImuSensors(nullptr, nullptr, nullptr, nullptr, &twoImus);
```

It has the usual `reset`, `get_rotation`, `get_heading`, `set_rotation`, `tare_rotation`, `get_status` and
`is_calibrating`. Other PROS methods only see the first IMU.

### Registering other devices

`registerDevice(port, type)` adds any device to the startup check. `deviceList()` returns them all.

```cpp
registerDevice(9, pros::DeviceType::gps);
```

## Math and control helpers

### Pose

A position with `x`, `y` and `theta`. `Pose(x, y, theta = 0)`

| Method | What it does |
| --- | --- |
| `a + b`, `a - b` | add or subtract x and y. Keeps the theta of `a` |
| `a * b` | dot product, a number |
| `a * 2`, `a / 2` | scale x and y |
| `a.distance(b)` | distance between them |
| `a.angle(b)` | direction from `a` to `b`, in radians, 0 along +x and counterclockwise |
| `a.lerp(b, t)` | a point between them. 0 is `a`, 1 is `b` |
| `a.rotate(angle)` | rotate around (0, 0), in radians |
| `format_as(pose)` | as text. The [logger](#terminal-logger) uses it, so you can print a pose directly |

### PID

`PID(kP, kI, kD, windupRange = 0, signFlipReset = false)`

| Method | What it does |
| --- | --- |
| `update(error)` | the output. Call it at a steady rate, such as every 10 ms |
| `reset()` | clear the memory. Call it before a new target |
| `setGains(p, i, d)` | change the gains |
| `getKP()`, `getKI()`, `getKD()` | read them |

`signFlipReset` clears the integral when the error changes sign.

```cpp
PID pid(2, 0, 10);
const float power = pid.update(90 - bot.getPose().theta);
```

### ExitCondition

True once a value stays close to 0 for long enough. `ExitCondition(range, time)`

| Method | What it does |
| --- | --- |
| `update(error)` | give it the latest error. Returns true when done |
| `getExit()` | true when done. It stays true until `reset` |
| `reset()` | start over |

### Timer

`Timer(time)` starts counting down immediately. Don't create one as a global.

| Method | What it does |
| --- | --- |
| `isDone()` | true when time is up |
| `getTimeLeft()`, `getTimePassed()`, `getTimeSet()` | milliseconds |
| `set(time)` | new time, starts over |
| `reset()` | start over |
| `pause()`, `resume()`, `isPaused()` | pause it |
| `waitUntilDone()` | wait for it |

### DriveCurve and ExpoDriveCurve

`ExpoDriveCurve(deadband, minOutput, curve)` makes a joystick gentler near the middle. Give it to the `Chassis`.
`minOutput` is the smallest power that moves the robot. A curve of 1 is linear. `curve(input)` applies it. The default is
`defaultDriveCurve`, which changes nothing.

These are for `chassis.arcade`, `tank` and `curvature`. `bot.drive` uses `DriverProfile`.

<!-- global -->
```cpp
ExpoDriveCurve throttleCurve(3, 10, 1.02);
ExpoDriveCurve steerCurve(3, 10, 1.02);
Chassis curvedChassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

// or write your own
class SquareCurve : public DriveCurve {
    public:
        float curve(float input) override { return input * std::fabs(input) / 127; }
};
```

### Functions

| Function | What it does |
| --- | --- |
| `slew(target, current, maxChange)` | move toward the target by at most this much. 0 = no limit |
| `angleError(target, position, radians = false, direction = AUTO)` | the turn needed from `position` to `target`, in degrees unless `radians` is true |
| `sanitizeAngle(angle, radians = false)` | wrap into 0 to 360, or 0 to 2π for radians |
| `radToDeg(rad)`, `degToRad(deg)` | convert |
| `sgn(value)` | -1 if negative, otherwise 1 |
| `avg(values)` | average of a `std::vector<float>` |
| `ema(current, previous, smooth)` | smooth a noisy value. 1 = no smoothing |
| `getCurvature(pose, other)` | curvature of the arc from one pose to a point. Radians, standard form |

```cpp
angleError(10, 350); // 20
sanitizeAngle(-90); // 270
```

## Terminal logger

Prints to the PROS terminal without slowing your code down. This is separate from the SD card log.

```cpp
infoSink()->setLowestLevel(Level::INFO);
infoSink()->info("pose {} lift {}", bot.getPose(), lift.position());
```

| Item | What it does |
| --- | --- |
| `infoSink()` | messages for people, in color |
| `telemetrySink()` | messages for other programs to read |
| `debug`, `info`, `warn`, `error`, `fatal` | print at that level. Each `{}` is replaced by an argument |
| `log(level, format, ...)` | the same, with the level as an argument |
| `setLowestLevel(level)` | hide anything below this. The default is `Level::WARN`, so **`info` is hidden until you change it** |
| `Level` | from lowest to highest: `DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL` |
| `bufferedStdout().print(format, ...)` | print plain text |

To send messages somewhere else, inherit from `BaseSink`: call `setFormat` in the constructor and override `sendMessage`.
`getExtraFormattingArgs` can add fields. A `Message` has `message`, `level` and `time`. `BaseSink({a, b})` sends to several
sinks. `Buffer` is the queue behind it: `pushToBuffer(text)`, `setRate(ms)` and `buffersEmpty()`. `BufferedStdout` and
`InfoSink` and `TelemetrySink` are the classes behind the functions above.

## Low-level odometry

`Chassis` uses these from `echo/chassis/odom.hpp`. You only need them to build your own chassis.

| Function | What it does |
| --- | --- |
| `setSensors(sensors, drivetrain)` | choose the sensors |
| `startOdometry()` | start the odometry task. `chassis.calibrate()` already does this |
| `update()` | one odometry step. The task calls it, don't call it too |
| `getPose(radians = false)`, `setPose(pose, radians = false)` | read or set the position |
| `getSpeed(radians = false)` | speed along the field axes, per second |
| `getLocalSpeed(radians = false)` | speed relative to the robot. y is forward |
| `estimatePose(time, radians = false)` | where the robot will be in this many **seconds** |

There is one odometry for the whole program, so only one chassis can use it.

## Common mistakes

| Problem | Cause |
| --- | --- |
| Settings struct won't compile | the settings are out of order |
| `12_in` won't compile | add `using namespace echo;` |
| A motion starts late | it was stored in a variable instead of used directly |
| Everything freezes after a button press | a delay on the shared task. Use a `Sequence` |
| Mechanisms and buttons do nothing | neither `echo::init` nor `echo::start` was called |
| Lift goes to the wrong height | it wasn't at the bottom when `zero()` ran |
| Distance reset does nothing | `bot.setFieldPose` wasn't called |
| `infoSink()->info` prints nothing | the lowest level is `WARN`. Change it with `setLowestLevel` |
| Robot drives the wrong distance | wrong gearset, wheel size or rpm |
| Turns keep going or go the wrong way | a drive side or the IMU setup is reversed |
| Port check shows "used twice" | two devices share a port, or a wall sensor was also declared as an `echo::Distance` |
