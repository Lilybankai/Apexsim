#include "log.h"
#include <windows.h>
#include <cstdio>
#include <cstdarg>
#include <mutex>

static FILE* gLog = nullptr;
static std::mutex gLogM;
static LARGE_INTEGER gT0, gFreq;

void LogOpen(const std::string& path) {
    std::lock_guard<std::mutex> g(gLogM);
    if (gLog) return;
    QueryPerformanceFrequency(&gFreq); QueryPerformanceCounter(&gT0);
    gLog = fopen(path.c_str(), "w");
}

void LogClose() {
    std::lock_guard<std::mutex> g(gLogM);
    if (gLog) { fclose(gLog); gLog = nullptr; }
}

void Log(const char* fmt, ...) {
    char buf[2048];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    std::lock_guard<std::mutex> g(gLogM);
    if (!gLog) return;
    LARGE_INTEGER t; QueryPerformanceCounter(&t);
    double s = gFreq.QuadPart ? double(t.QuadPart - gT0.QuadPart) / gFreq.QuadPart : 0;
    fprintf(gLog, "[%8.3f] %s\n", s, buf);
    fflush(gLog);
}
