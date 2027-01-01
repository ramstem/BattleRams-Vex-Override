#include "robot/telemetry.hpp"

#include <cstdarg>
#include <cstdio>

#if __has_include("mvlib/api.hpp")
#include "globals.h"
#include "lemlib/logger/logger.hpp"
#include "mvlib/api.hpp"
#include "mvlib/Optional/lemlib.hpp"
#endif

namespace robot_telemetry {

void initialize() {
#if __has_include("mvlib/api.hpp")
    // MVLib uses the Brain's serial stream for binary packets.
    constexpr auto mute = static_cast<lemlib::Level>(static_cast<int>(lemlib::Level::FATAL) + 1);
    lemlib::infoSink()->setLowestLevel(mute);
    lemlib::telemetrySink()->setLowestLevel(mute);

    auto& logger = mvlib::Logger::getInstance();
    logger.setBuildDate(__DATE__);
    logger.setLogToSD(false);
    logger.setLogToTerminal(true);
    logger.setPrintTelemetry(true);
    mvlib::setOdom(&chassis);
    logger.setRobot({.leftDrivetrain = &leftMotors, .rightDrivetrain = &rightMotors});
    logger.start();
#endif
}

void log(const char* format, ...) {
    std::va_list args;
    va_start(args, format);
#if __has_include("mvlib/api.hpp")
    char message[512];
    const int length = std::vsnprintf(message, sizeof(message), format, args);
    if (length > 0) {
        const auto end = static_cast<unsigned>(length) < sizeof(message)
            ? static_cast<unsigned>(length) : sizeof(message) - 1;
        if (message[end - 1] == '\n') message[end - 1] = '\0';
        mvlib::Logger::getInstance().info("%s", message);
    }
#else
    std::vprintf(format, args);
#endif
    va_end(args);
}

} // namespace robot_telemetry
