#pragma once

#include "daisy_seed.h"
#include <stdio.h>

using namespace daisy;
using namespace daisy::seed;

class AbcsLogger
{
private:
    static DaisySeed *hw_instance;
    static bool debug_enabled;

public:
    // Initialize the logger with hardware instance
    static void Init(DaisySeed *hw, bool debug = true)
    {
        hw_instance = hw;
        debug_enabled = debug;
    }

    // Simple log message
    static void Log(const char *message)
    {
        if (!debug_enabled || hw_instance == nullptr)
            return;

        hw_instance->PrintLine("%s\r\n", message);
        System::Delay(5); // Small delay for buffer flushing
    }

    // Log with one integer parameter
    static void Log(const char *format, int value)
    {
        if (!debug_enabled || hw_instance == nullptr)
            return;

        char buffer[128];
        snprintf(buffer, sizeof(buffer), format, value);
        hw_instance->PrintLine("%s\r\n", buffer);
        System::Delay(5);
    }

    // Log with one float parameter
    static void Log(const char *format, float value)
    {
        if (!debug_enabled || hw_instance == nullptr)
            return;

        char buffer[128];
        snprintf(buffer, sizeof(buffer), format, value);
        hw_instance->PrintLine("%s\r\n", buffer);
        System::Delay(5);
    }

    // Log with two parameters (int, int)
    static void Log(const char *format, int value1, int value2)
    {
        if (!debug_enabled || hw_instance == nullptr)
            return;

        char buffer[128];
        snprintf(buffer, sizeof(buffer), format, value1, value2);
        hw_instance->PrintLine("%s\r\n", buffer);
        System::Delay(5);
    }

    // Log with three parameters (int, int, int) - useful for MIDI
    static void Log(const char *format, int value1, int value2, int value3)
    {
        if (!debug_enabled || hw_instance == nullptr)
            return;

        char buffer[128];
        snprintf(buffer, sizeof(buffer), format, value1, value2, value3);
        hw_instance->PrintLine("%s\r\n", buffer);
        System::Delay(5);
    }

    // General purpose log with variable arguments
    template <typename... Args>
    static void LogF(const char *format, Args... args)
    {
        if (!debug_enabled || hw_instance == nullptr)
            return;

        char buffer[128];
        snprintf(buffer, sizeof(buffer), format, args...);
        hw_instance->PrintLine("%s\r\n", buffer);
        System::Delay(5);
    }

    // Quick debug helpers
    static void Info(const char *message) { LogF("[INFO] %s", message); }
    static void Warning(const char *message) { LogF("[WARN] %s", message); }
    static void Error(const char *message) { LogF("[ERROR] %s", message); }

    // Enable/disable debug at runtime
    static void SetDebug(bool enabled) { debug_enabled = enabled; }
    static bool IsDebugEnabled() { return debug_enabled; }
};

// Static member definitions
DaisySeed *AbcsLogger::hw_instance = nullptr;
bool AbcsLogger::debug_enabled = true;

// Convenience macros for even easier use
#define LOG(msg) AbcsLogger::Log(msg)
#define LOG_INT(format, value) AbcsLogger::Log(format, value)
#define LOG_FLOAT(format, value) AbcsLogger::Log(format, value)
#define LOG_F(...) AbcsLogger::LogF(__VA_ARGS__)
#define LOG_INFO(msg) AbcsLogger::Info(msg)
#define LOG_WARN(msg) AbcsLogger::Warning(msg)
#define LOG_ERROR(msg) AbcsLogger::Error(msg)