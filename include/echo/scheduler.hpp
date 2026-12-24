#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include "pros/misc.hpp"

namespace echo {
/** @brief unit suffixes: 12_in, 800_ms */
inline namespace literals {
constexpr float operator""_in(long double v) { return static_cast<float>(v); }

constexpr float operator""_in(unsigned long long v) { return static_cast<float>(v); }

constexpr std::uint32_t operator""_ms(unsigned long long v) { return static_cast<std::uint32_t>(v); }
} // namespace literals

/** @brief add a note to the SD card log. Safe to call from any task */
void logEvent(const std::string& text);
/** @brief take every note waiting to be written */
std::string takeEvents();

/** @brief run fn once, when echo::start() is called. Use it for subsystem setup */
struct onStart {
        explicit onStart(std::function<void()> fn);
};

/** @brief remember that a button is used, so double bindings get reported */
void claimButton(pros::controller_digital_e_t button, pros::controller_id_e_t from = pros::E_CONTROLLER_MASTER);
/** @brief buttons claimed more than once, empty if none */
std::string buttonClashes();
/** @brief run action when a button is pressed in driver control */
void onPress(pros::controller_digital_e_t button, std::function<void()> action,
             pros::controller_id_e_t from = pros::E_CONTROLLER_MASTER);
/** @brief start the shared task. Call first thing in initialize() */
void start();
/** @brief run a function every 10ms on the shared task. It must never block */
void every(std::function<void()> fn);
/** @brief run action once each time condition goes from false to true */
void when(std::function<bool()> condition, std::function<void()> action);
/** @brief true when called from the shared task */
bool onSchedulerTask();
} // namespace echo
