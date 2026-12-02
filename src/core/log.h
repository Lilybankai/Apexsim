#pragma once
// apexsim.log next to the exe: versions, GPU, settings, warnings and errors. Thread-safe, flushed per line.
#include <string>

#define APEXSIM_VERSION "0.5.0 (M5 demo)"

void LogOpen(const std::string& path);   // truncates; safe to call once at start-up
void LogClose();
void Log(const char* fmt, ...);          // one line (a newline is added), prefixed with the time since start
