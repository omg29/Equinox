#include "doinker.hpp"

namespace {
equinox::onStart setup([] { doinker.bind(pros::E_CONTROLLER_DIGITAL_DOWN); });
} // namespace
