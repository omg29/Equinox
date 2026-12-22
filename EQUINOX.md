# Equinox

Based on LemLib (MIT, see LICENSE). Not yet tested on a robot.

## Setup
Call `equinox::start()` first in `initialize()`. Declare mechanisms, sequences and routes as globals
(they keep running in the background, so they must not be destroyed). `src/main.cpp` is a full example.

## Drive
    bot.driveTo(24, 36);                        // queued, returns right away
    bot.driveTo(0, 0, {.reverse = true}).wait();
    bot.driveTo(0, 48).slowAt(12_in, 50).after(10_in, [] { lift.moveTo(500); });
    bot.turnTo(90).chain();                     // flow into the next motion
    bot.pivot(90, {.radius = 12, .side = equinox::Side::LEFT});
    bot.driveUntil(front, 4);                   // until the sensor reads 4 in
    bot.driveTo(40, 0).stallExit();
    bot.mirror(true); bot.stepMode = true; bot.cancel();

## Mechanisms
`move`, `moveTo`, `moveFor`, `moveUntil`, `stop`, `.timeout()`, `.wait()`.
Types: Lift/Arm, Intake, Claw, Flywheel, Flipper, Catapult, Piston, PTO.

    intake.moveFor(800_ms);
    lift.addInterlock([](float target) { return target >= 0; });
    limit.get_value();  equinox::when([] { return limit.get_value(); }, [] { lift.zero(); });

## Distance resets
    distanceReset.reset();
    distanceReset.continuous(true);

## Tools
StartupCheck, AutonSelector, Route (start from any section), Tuner.

## Logging
`startLogging(bot, leftMotors, rightMotors);` writes /usd/run001.csv, run002.csv, ... Name mechanisms first
(`lift.name = "lift";`). Add your own notes with `equinox::logEvent("grabbed pin");`.
Open a run in tools/log_viewer.html.

## Test order
1. Untouched auton/driver control on blocks  2. driveTo and turnTo  3. speed zones and triggers
4. each mechanism at low maxSpeed  5. distance resets  6. everything else
