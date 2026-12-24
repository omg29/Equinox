# Moving from LemLib

Echo's chassis is LemLib's, so your settings and most of your autons carry over.

## 1. Swap the library

Remove LemLib from the project, [install Echo](./download.md), then change these:

| LemLib | Echo |
| --- | --- |
| `#include "lemlib/api.hpp"` | `#include "echo/api.hpp"` |
| `lemlib::` | `echo::` |

Your `Drivetrain`, `ControllerSettings`, `OdomSensors`, drive curves and `Chassis` keep the same arguments. So do all the
motions on `chassis`. At this point the robot should drive like it did before. Check that before going on.

## 2. Add Bot

`Bot` is what adds slow zones, actions, collision, mirroring and logging.

```cpp
echo::Bot bot(chassis, drivetrain);

void initialize() {
    echo::init(chassis, bot); // instead of chassis.calibrate()
}
```

Then use `bot` in your autons instead of `chassis`:

| LemLib | Echo |
| --- | --- |
| `chassis.moveToPoint(0, 24, 2000);` | `bot.moveToPoint(0, 24, 2000);` |
| `chassis.follow(path_txt, 15, 2000);` | `bot.follow(path_txt, 15, 2000);` |
| `chassis.setPose(0, 0, 0);` | `bot.setPose(0, 0, 0);` |
| `chassis.waitUntilDone();` | `bot.waitUntilDone();` |
| `chassis.waitUntil(10); lift.move(127);` | `.after(10, [] { lift.move(127); })` on the motion |
| `chassis.cancelMotion();` | `bot.endMotion();` |
| `chassis.cancelAllMotions();` | `bot.cancel();` |
| `chassis.arcade(y, x);` in your own loop | `bot.drive(controller);` |

Use one or the other for a whole auton. `after`, `collision` and the rest only see motions started on `bot`.

## 3. What's different

- `bot` motions have no `async` argument. They never block, and a new one waits for the one before it. Add `.wait()` to
  block, or call `bot.waitUntilDone()`.
- `angleError` and `sanitizeAngle` use degrees unless you pass `true` for radians. LemLib uses radians.
- `bot.setPose` waits for running motions first. `chassis.setPose` doesn't, as in LemLib.

Next, read [Motion extras](./tutorials/10_motion_extras.md) and [Echo features](./tutorials/9_echo_features.md), or look something up in the [complete guide](./guide.md).
