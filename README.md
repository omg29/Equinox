# Echo

A PROS library for VEX V5 robots: odometry, autonomous motion, mechanisms and match tools. Based on
[LemLib](https://github.com/LemLib/LemLib).

> Echo's own features have not been tested on a robot yet. Follow the
> [test order](docs/tutorials/9_echo_features.md#test-order) and be ready to turn the robot off.

## Features
- **Motion:** odometry, move to point, boomerang, turns, swings, pure pursuit and motion chaining
- **Motion extras:** slow zones, actions along the way, collision exit, motion profiles, pivots, and mirrored autons
- **Mechanisms:** lift, intake, claw, flywheel, flipper, catapult, pistons and PTO, with soft limits and interlocks
- **Match tools:** auton selector that remembers your pick, dashboard, port and button checks
- **3D replay:** everything the robot did, saved to the SD card and played back in 3D with its mechanisms moving. Open
  [the viewer](tools/log_viewer.html) and drop in [a sample run](tools/sample_run.csv)
- **Accuracy:** distance sensor resets, two-IMU support, particle filter and autotune

```cpp
bot.setPose(0, 0, 0);
bot.moveToPoint(0, 48, 2000).slowBefore(12_in, 50).after(10_in, [] { lift.moveTo(500); });
bot.moveToPoint(0, 60, 2000).collision(true, 300); // push against the wall for 300 ms, then go on
```

## Install
1. Download the newest `Echo@x.y.z.zip` from the [releases](https://github.com/omg29/Echo-Lib/releases) page into your project folder.
2. Open the PROS integrated terminal there and run these, with the version you downloaded:

```
pros c fetch Echo@x.y.z.zip
pros c apply Echo@x.y.z
```

Then put `#include "echo/api.hpp"` in your code and start from [src/main.cpp](src/main.cpp).

No release for your version? Run `pros make template` in this repository to build the zip.

## Learn it
- [Tutorials](docs/tutorials/1_getting_started.md), from installing PROS to motion chaining
- [Moving from LemLib](docs/moving_from_lemlib.md)
- [Motion extras](docs/tutorials/10_motion_extras.md), an example of `slowBefore`, `after`, `collision` and the rest
- [Echo features](docs/tutorials/9_echo_features.md), everything Echo adds
- [Complete guide](docs/guide.md), every class, method and setting
- [Examples](examples), including a full competition robot

## Good to know
- Units are inches and degrees. Only tank drives are supported.
- An inertial sensor and tracking wheels are recommended, but not required.
- You can use only the chassis or only the mechanisms.

## Contributing
Read [CONTRIBUTING.md](.github/CONTRIBUTING.md). Run the tests with `sh tests/run.sh`; they need only g++.

## License
MIT. Echo contains code from LemLib, Copyright (c) 2024 Liam Teale and LemLib contributors. See [LICENSE](LICENSE).
