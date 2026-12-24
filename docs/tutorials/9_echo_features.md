# 9 - Echo Features

Everything Echo adds on top of the LemLib-style chassis from the earlier tutorials. Not yet tested on a robot, so follow
the test order at the end.

## Use only what you need
- Everything: `#include "echo/api.hpp"`, then `echo::init(chassis, bot)` in `initialize()`
- Only the chassis: `#include "echo/chassis/chassis.hpp"`, then `chassis.calibrate()`
- Only the mechanisms: `#include "echo/mechanism.hpp"`, then `echo::start()`

There is a [project for each](https://github.com/omg29/Echo-Lib/tree/master/examples).

## Adding a subsystem
1. Declare it in a header: `inline echo::Intake intake({7});` and `inline echo::Piston wing('C');`
2. Put its setup in a .cpp file, inside `echo::onStart setup([] { ... });`

That's it. Ports are checked and logged automatically, and double-bound buttons are reported. Use `echo::Distance`,
`echo::Optical` and `echo::Rotation` for sensors so they get checked too. Pistons on the brain's own ADI ports can't be
detected. Binds use the master controller unless you pass `pros::E_CONTROLLER_PARTNER` as the last argument.

## Dashboard
    echo::init(chassis, bot, {.controllerDashboard = true, .brainScreen = true, .logging = true});
Brain screen: tap the top strip (left/right) to pick the auton, tap below it to change page.

## Drive
[Motion extras](./10_motion_extras.md) has an example of every function here.

`moveToPoint`, `moveToPose`, `turnToHeading`, `turnToPoint` take the same parameters as LemLib and run the
same movement code. As in LemLib, a new motion waits for the running one.

    bot.moveToPoint(0, 48, 2000).slowBefore(12_in, 50).after(10_in, [] { lift.moveTo(500); });
    bot.moveToPoint(0, 60, 2000).slowAfter(30_in, 50).before(6_in, [] { clamp.extend(); }).collision(true, 300);
    bot.pivot(90, 1500, {.radius = 12, .side = echo::Side::LEFT});
    bot.driveUntil(front, 4, 2000);
    bot.mirror(true); bot.stepMode = true; bot.cancel();

Anti-tip applies to driver control, pivot and driveUntil only.

`swingToHeading`, `swingToPoint` and `follow` work like LemLib's, and take the same extras.

A motion started inside `.after()` or `.then()` runs next, before the rest of the auton continues.

With `mirror(true)`, motions, paths and `getPose()` are all flipped, so the same auton works on both sides.
`bot.rawPose()` is never flipped. Logs and the dashboard use it.

## Two IMUs
Replace `echo::Imu imu(17);` with `echo::DualImu imu(17, 12);` (your second port).

## Motion profiles
    bot.profileDrive(36, 2500);
    bot.profileTurn(90, 1200);
Tune kS, kV, kA, kX and maxAccel in BotSettings.

## Autotune
    selector.add("tune turn", [] { bot.autotuneTurn(); });
    selector.add("tune drive", [] { bot.autotuneDrive(); });
Run one from the selector, without a competition switch. Clear 4 ft around the robot. To be able
to stop it early, add `echo::onPress(pros::E_CONTROLLER_DIGITAL_B, [] { bot.cancel(); });`
With an SD card, the result is saved and used after a restart. Copy the printed kP and kD into the controller settings
once you like them.

## Localization
    bot.setFieldPose(x, y, heading);
    localizer.start();   // particle filter; it moves odom a little at a time, including mid-motion

## PTO
    echo::PTO pto(shifter, leftMotors, lift, {1}, {-1});  // drive ports, then mechanism ports

## Mechanisms
`move`, `moveTo`, `moveFor`, `moveUntil`, `stop`, `.timeout()`, `.wait()`.
Soft limits and interlocks apply to all of these. Only `home` ignores them. If `moveTo(...).timeout(ms)` runs out, the
mechanism holds the position it got to.

Types: Lift/Arm, Intake, Claw, Flywheel, Flipper, Catapult, Piston, PTO.

    intake.moveFor(800_ms);
    lift.addInterlock([](float target) { return target >= 0; });
    limit.get_value();  echo::when([] { return limit.get_value(); }, [] { lift.zero(); });

## Distance resets
Your (0, 0) can be anywhere. Tell it once where you are on the field with `bot.setFieldPose(x, y, heading)`,
then use `bot.setPose` or `bot.zero()` whenever you like. Use these, not `chassis.setPose`.

    distanceReset.reset();
    distanceReset.continuous(true);

## Tools
StartupCheck (automatic for declared ports), AutonSelector, Route (start from any section), Tuner.
With an SD card, the picked auton and tuned gains are still there after a restart. See
[what is saved](../guide.md#what-is-saved).

## Logging
`echo::init` starts logging. It writes /usd/run001.csv, run002.csv, ... Name mechanisms first
(`lift.name = "lift";`). Add your own notes with `echo::logEvent("grabbed pin");`.
Open a run in tools/log_viewer.html to replay it in 3D. Describe your robot with `echo::robotModel()` so its mechanisms
show up in the right place, and call `bot.setFieldPose(x, y, heading)` at the start of the auton so it shows where it was
on the field. The [guide](../guide.md#logging-and-3d-replay) has the details.

## Test order
Do these in order, with the SD card in. Stop at the first one that goes wrong.

1. Driver control with the wheels off the ground. Every motor should spin the right way
2. Push the robot by hand: x, y and heading on the screen should match
3. `moveToPoint` and `turnToHeading`
4. `slowBefore`, `slowAfter`, `after` and `before`
5. `collision` against a wall, at low speed
6. Each mechanism with a low `maxSpeed`, then its limits
7. Pick an auton, restart the brain, and check it's still picked
8. Distance resets
9. A full auton

For anything that goes wrong, keep the `/usd/run###.csv` file and write down what you ran, what you expected and what
happened.
