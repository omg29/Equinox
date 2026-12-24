#include <cstdio>
#include <map>
#include <mutex>
#include <sstream>
#include "pros/misc.h"
#include "echo/scheduler.hpp"
#include "saved.hpp"

namespace {
constexpr const char* path = ECHO_USD "echo.txt"; // a name, a tab and a value on each line

struct Store {
        pros::Mutex mutex;
        std::map<std::string, std::string> values;
        std::map<std::string, std::string> code; // the gains written in the code
        bool loaded = false, writing = false;
        std::uint32_t changed = 0; // when, 0 = nothing to write
};

Store& store() {
    static Store s;
    return s;
}

std::string clean(std::string text) {
    for (char& c : text)
        if (c == '\t' || c == '\n' || c == '\r') c = ' ';
    return text;
}

/** @brief read the file once. Anything already set this run is kept. Hold the store's mutex */
void load(Store& s) {
    if (s.loaded || pros::c::usd_is_installed() != 1) return;
    s.loaded = true;
    std::lock_guard<pros::Mutex> lock(echo::cardMutex());
    FILE* file = std::fopen(path, "r");
    if (file == nullptr) return; // nothing saved yet
    std::string text;
    char block[256];
    while (const std::size_t n = std::fread(block, 1, sizeof(block), file)) text.append(block, n);
    std::fclose(file);
    std::istringstream lines(text);
    for (std::string line; std::getline(lines, line);) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::size_t tab = line.find('\t');
        if (tab != std::string::npos) s.values.emplace(line.substr(0, tab), line.substr(tab + 1));
    }
}

void writer() {
    Store& s = store();
    while (true) {
        pros::delay(100);
        std::string text;
        {
            std::lock_guard<pros::Mutex> lock(s.mutex);
            if (s.changed == 0 || pros::millis() - s.changed < 500) continue;
            if (pros::c::usd_is_installed() != 1) continue; // it may be put in later
            load(s); // so nothing already on the card is lost
            for (const auto& [name, value] : s.values) text += name + "\t" + value + "\n";
            s.changed = 0;
        }
        std::lock_guard<pros::Mutex> lock(echo::cardMutex());
        FILE* file = std::fopen(path, "w");
        if (file == nullptr) continue;
        std::fwrite(text.data(), 1, text.size(), file);
        std::fclose(file);
    }
}

std::string join(const std::vector<float>& gains) {
    std::string out;
    char number[32];
    for (float gain : gains) {
        std::snprintf(number, sizeof(number), "%.9g ", gain); // enough digits to get the same float back
        out += number;
    }
    return out;
}
} // namespace

pros::Mutex& echo::cardMutex() {
    static pros::Mutex mutex;
    return mutex;
}

std::string echo::savedText(const std::string& name) {
    Store& s = store();
    std::lock_guard<pros::Mutex> lock(s.mutex);
    load(s);
    const auto found = s.values.find(clean(name));
    return found == s.values.end() ? "" : found->second;
}

void echo::saveText(const std::string& name, const std::string& value) {
    Store& s = store();
    std::lock_guard<pros::Mutex> lock(s.mutex);
    s.values[clean(name)] = clean(value);
    s.changed = pros::millis();
    if (s.writing) return;
    s.writing = true;
    pros::Task(writer, "echo save");
}

std::vector<float> echo::savedGains(const std::string& name, const std::vector<float>& code) {
    const std::string base = join(code);
    {
        std::lock_guard<pros::Mutex> lock(store().mutex);
        store().code[name] = base;
    }
    const std::string text = savedText(name); // the code's gains, a |, then the tuned ones
    const std::size_t bar = text.find('|');
    if (bar == std::string::npos || text.substr(0, bar) != base) return code;
    std::istringstream numbers(text.substr(bar + 1));
    std::vector<float> gains;
    for (float gain; numbers >> gain;) gains.push_back(gain);
    if (gains.size() != code.size()) return code;
    if (gains != code) {
        const std::string message = "using saved " + name + " " + join(gains);
        logEvent(message);
        std::printf("%s\n", message.c_str());
    }
    return gains;
}

void echo::saveGains(const std::string& name, const std::vector<float>& gains) {
    std::string base;
    {
        std::lock_guard<pros::Mutex> lock(store().mutex);
        base = store().code[name];
    }
    saveText(name, base + "|" + join(gains));
}
