#pragma once

namespace robot_telemetry {

void initialize();
void log(const char* format, ...) __attribute__((format(printf, 1, 2)));

} // namespace robot_telemetry
