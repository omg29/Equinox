#define FMT_HEADER_ONLY
#include "fmt/core.h"

#include "echo/pose.hpp"

echo::Pose::Pose(float x, float y, float theta) {
    this->x = x;
    this->y = y;
    this->theta = theta;
}

echo::Pose echo::Pose::operator+(const echo::Pose& other) const {
    return echo::Pose(this->x + other.x, this->y + other.y, this->theta);
}

echo::Pose echo::Pose::operator-(const echo::Pose& other) const {
    return echo::Pose(this->x - other.x, this->y - other.y, this->theta);
}

float echo::Pose::operator*(const echo::Pose& other) const { return this->x * other.x + this->y * other.y; }

echo::Pose echo::Pose::operator*(const float& other) const {
    return echo::Pose(this->x * other, this->y * other, this->theta);
}

echo::Pose echo::Pose::operator/(const float& other) const {
    return echo::Pose(this->x / other, this->y / other, this->theta);
}

echo::Pose echo::Pose::lerp(echo::Pose other, float t) const {
    return echo::Pose(this->x + (other.x - this->x) * t, this->y + (other.y - this->y) * t, this->theta);
}

float echo::Pose::distance(echo::Pose other) const { return std::hypot(this->x - other.x, this->y - other.y); }

float echo::Pose::angle(echo::Pose other) const { return std::atan2(other.y - this->y, other.x - this->x); }

echo::Pose echo::Pose::rotate(float angle) const {
    return echo::Pose(this->x * std::cos(angle) - this->y * std::sin(angle),
                        this->x * std::sin(angle) + this->y * std::cos(angle), this->theta);
}

std::string echo::format_as(const echo::Pose& pose) {
    // the double brackets become single brackets
    return fmt::format("echo::Pose {{ x: {}, y: {}, theta: {} }}", pose.x, pose.y, pose.theta);
}
