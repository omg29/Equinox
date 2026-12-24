#pragma once

#include <string>
#include <cstdint>

namespace echo {
/**
 * @brief Level of the message, from least to most important
 *
 */
enum class Level { DEBUG, INFO, WARN, ERROR, FATAL };

/**
 * @brief A loggable message
 *
 */
struct Message {
        /* The message */
        std::string message;

        /** The level of the message */
        Level level;

        /** The time the message was logged, in milliseconds */
        uint32_t time;
};

/**
 * @brief Format a level
 *
 * @param level
 * @return std::string
 */
std::string format_as(Level level);
} // namespace echo
