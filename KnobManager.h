/*
 * KnobManager - Simplified potentiometer handling for the Abacusynth
 *
 * This class eliminates the repetitive threshold checking and callback logic
 * that was scattered throughout the main loop. Instead of manually checking
 * each knob's delta and calling different functions based on mode, you can:
 *
 * 1. Register knobs with their callback functions once during initialization
 * 2. Simply call UpdateAllKnobs() with current ADC values in the main loop
 * 3. The class handles threshold checking and only calls callbacks when needed
 *
 * Benefits:
 * - Reduces code duplication from ~50 lines to ~10 lines in main loop
 * - Centralized threshold management
 * - Easy to add new knobs or change behavior
 * - Mode-aware callbacks (MIDI vs Drone mode logic in one place)
 * - Better separation of concerns
 */

#pragma once

#include <functional>
#include <array>
#include <math.h>

class KnobManager
{
public:
    static constexpr int MAX_KNOBS = 8;
    static constexpr float DEFAULT_THRESHOLD = 0.006f;
    static constexpr float SMOOTH_COEFF = 0.35f;

    using KnobCallback = std::function<void(float value, float delta)>;

    struct KnobConfig
    {
        KnobCallback callback;
        float threshold = DEFAULT_THRESHOLD;
        bool enabled = true;
    };

private:
    std::array<float, MAX_KNOBS> prevValues{};
    std::array<float, MAX_KNOBS> smoothedValues{};
    std::array<bool, MAX_KNOBS> initialized{};
    std::array<KnobConfig, MAX_KNOBS> knobConfigs{};
    int numKnobs = 0;

public:
    KnobManager() = default;

    // Register a knob with its callback function
    int RegisterKnob(KnobCallback callback, float threshold = DEFAULT_THRESHOLD)
    {
        if (numKnobs >= MAX_KNOBS)
            return -1;

        int knobIndex = numKnobs++;
        knobConfigs[knobIndex] = {callback, threshold, true};
        prevValues[knobIndex] = 0.0f;
        smoothedValues[knobIndex] = 0.0f;
        initialized[knobIndex] = false;
        return knobIndex;
    }

    // Update a specific knob value
    void UpdateKnob(int knobIndex, float newValue)
    {
        if (knobIndex < 0 || knobIndex >= numKnobs)
            return;
        if (!knobConfigs[knobIndex].enabled)
            return;

        if (!initialized[knobIndex])
        {
            smoothedValues[knobIndex] = newValue;
            prevValues[knobIndex] = newValue;
            initialized[knobIndex] = true;
            knobConfigs[knobIndex].callback(newValue, 0.0f);
            return;
        }

        smoothedValues[knobIndex] += (newValue - smoothedValues[knobIndex]) * SMOOTH_COEFF;

        float delta = smoothedValues[knobIndex] - prevValues[knobIndex];
        if (fabs(delta) > knobConfigs[knobIndex].threshold)
        {
            knobConfigs[knobIndex].callback(smoothedValues[knobIndex], delta);
            prevValues[knobIndex] = smoothedValues[knobIndex];
        }
    }

    // Update all knobs from an array of values
    void UpdateAllKnobs(const float *values, int count)
    {
        int maxCount = (count < numKnobs) ? count : numKnobs;
        for (int i = 0; i < maxCount; i++)
        {
            UpdateKnob(i, values[i]);
        }
    }

    // Enable/disable a specific knob
    void SetKnobEnabled(int knobIndex, bool enabled)
    {
        if (knobIndex >= 0 && knobIndex < numKnobs)
        {
            knobConfigs[knobIndex].enabled = enabled;
        }
    }

    // Change the threshold for a specific knob
    void SetKnobThreshold(int knobIndex, float threshold)
    {
        if (knobIndex >= 0 && knobIndex < numKnobs)
        {
            knobConfigs[knobIndex].threshold = threshold;
        }
    }

    // Get the last stored value for a knob
    float GetLastValue(int knobIndex) const
    {
        if (knobIndex >= 0 && knobIndex < numKnobs)
        {
            return prevValues[knobIndex];
        }
        return 0.0f;
    }

    // Reset all stored values (useful when switching modes)
    void ResetAllValues()
    {
        for (int i = 0; i < numKnobs; i++)
        {
            prevValues[i] = 0.0f;
            smoothedValues[i] = 0.0f;
            initialized[i] = false;
        }
    }

    // Initialize all knobs with current physical positions to avoid jumps
    void InitializeAllKnobs(const float *values, int count)
    {
        int maxCount = (count < numKnobs) ? count : numKnobs;
        for (int i = 0; i < maxCount; i++)
        {
            prevValues[i] = values[i];
            smoothedValues[i] = values[i];
            initialized[i] = true;
            // Call the callback with delta = 0 to set initial parameter values
            knobConfigs[i].callback(values[i], 0.0f);
        }
    }
};