#define FMT_HEADER_ONLY
#include "fmt/format.h"
#include "echo/logger/telemetrySink.hpp"
#include "echo/logger/stdout.hpp"

namespace echo {
TelemetrySink::TelemetrySink() { setFormat("TELE_{level}:{message}TELE_END"); }

void TelemetrySink::sendMessage(const Message& message) {
    bufferedStdout().print("\033[s{}\033[u\033[0J", message.message);
}
} // namespace echo
