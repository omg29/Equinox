#pragma once
// Small values that outlive a restart, kept in /usd/echo.txt. Only used inside the library

#include <string>
#include <vector>
#include "pros/rtos.hpp"

#ifndef ECHO_USD
#define ECHO_USD "/usd/" // the tests save somewhere else
#endif

namespace echo {
/** @brief hold this while using the SD card, so two tasks never use it at once */
pros::Mutex& cardMutex();

/** @brief empty if there is no card or nothing was saved */
std::string savedText(const std::string& name);
/** @brief never blocks on the card: a background task writes it half a second after the last change */
void saveText(const std::string& name, const std::string& value);

/**
 * @brief the gains saved last time, or the ones from the code if there are none. Saved gains only count while the code
 * still has the numbers they were tuned from, so editing your code always wins
 */
std::vector<float> savedGains(const std::string& name, const std::vector<float>& code);
/** @brief call savedGains with this name first */
void saveGains(const std::string& name, const std::vector<float>& gains);
} // namespace echo
