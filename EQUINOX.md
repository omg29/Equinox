# Equinox

Based on LemLib (MIT, see LICENSE). Not yet tested on a robot.

## Layout
- `src/main.cpp`: drive motors, IMU, odom pods, auton selector
- `include/subsystems.hpp`: every other motor, sensor and piston
- `src/<name>.cpp` + `include/<name>.hpp`: one pair per subsystem
- `src/autons.cpp`: routes. `src/macros.cpp`: sequences

## Adding a subsystem
1. Declare it in subsystems.hpp: `inline equinox::Intake intake({7});` and `inline equinox::Piston wing('C');`
2. Make intake.hpp and intake.cpp, and put its setup in `equinox::onStart setup([] { ... });`

That's it. Ports are checked and logged automatically, and double-bound buttons are reported. Use `equinox::Distance`, `equinox::Optical` and
`equinox::Rotation` for sensors so they get checked too. Pistons on the brain's own ADI ports can't be detected.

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
StartupCheck (automatic for declared ports), AutonSelector, Route (start from any section), Tuner.

## Logging
`equinox::init` starts logging. It writes /usd/run001.csv, run002.csv, ... Name mechanisms first
(`lift.name = "lift";`). Add your own notes with `equinox::logEvent("grabbed pin");`.
Open a run in tools/log_viewer.html.

## Test order
1. Untouched auton/driver control on blocks  2. driveTo and turnTo  3. speed zones and triggers
4. each mechanism at low maxSpeed  5. distance resets  6. everything else
