#pragma once

#include "echo/api.hpp" // IWYU pragma: keep

// all subsystem electronics. Drive motors, IMU and odom pods are in main.cpp
// 'inline' means each one is defined here once, no matching .cpp line needed

// lift (10 is a placeholder for the rotation sensor port)
inline echo::Lift lift({-2, 9}, 10, {.kP = 1.5, .kD = 4, .kG = 8, .minPos = -3, .maxPos = 700});

// claw
inline echo::Claw claw({14}, {.clampMm = 40});
inline echo::Distance clawDistance(11);
inline echo::Piston clawRotate(13, 'A'); // on the ADI expander

// toggles
inline echo::Flipper toggleArm({-3}, -4, {.kP = 1.4});

// doinker
inline echo::Piston doinker('B');

// distance reset sensors: port, x, y, facing
inline const std::vector<echo::WallSensor> wallSensors {{15, -6, 0, -90}, {16, 6, 0, 90}};
