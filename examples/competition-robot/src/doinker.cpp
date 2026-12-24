#include "doinker.hpp"

namespace {
echo::onStart setup([] { doinker.bind(pros::E_CONTROLLER_DIGITAL_DOWN); });
} // namespace
