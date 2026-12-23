#pragma once

#include "equinox/api.hpp" // IWYU pragma: keep

// all subsystem electronics. Drive motors, IMU and odom pods are in main.cpp
// 'inline' means each one is defined here once, no matching .cpp line needed

// lift (10 is a placeholder for the rotation sensor port)
inline equinox::Lift lift({-2, 9}, 10, {.kP = 1.5, .kD = 4, .kG = 8, .minPos = 0, .maxPos = 700});

// claw
inline equinox::Claw claw({14}, {.clampMm = 40});
inline equinox::Distance clawDistance(11);
inline equinox::Piston clawRotate(13, 'A'); // on the ADI expander

// toggles
inline equinox::Flipper toggleArm({-3}, -4, {.kP = 1.4});

// doinker
inline equinox::Piston doinker('B');

// distance reset sensors: port, x, y, facing
inline const std::vector<equinox::WallSensor> wallSensors {{15, -6, 0, -90}, {16, 6, 0, 90}};
