/*
 * HardwareManager - Manages all hardware inputs and provides state interface
 *
 * This module encapsulates:
 * - Rod sensors (breakbeams, encoders)
 * - Distance sensors
 * - Knobs/pots (ADC)
 * - Mode switch
 *
 * It provides a clean interface to query hardware state separate from audio logic
 */

#pragma once

#include "daisy_seed.h"
#include "daisysp.h"
#include "./RodSensors.h"
#include "./DistanceSensorManager.h"
#include "./KnobManager.h"
#include "./utils.h"
#include <functional>

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

#ifndef NUM_RODS
#define NUM_RODS 3
#endif
#ifndef NUM_KNOBS
#define NUM_KNOBS 5
#endif
#ifndef NUM_MODES
#define NUM_MODES 8
#endif

// Pin definitions (wrapped to avoid redeclaration)
#ifndef PIN_BREAKBEAM_IN_1
#define PIN_BREAKBEAM_IN_1 16
#define PIN_BREAKBEAM_IN_2 17
#define PIN_BREAKBEAM_IN_3 18
#define PIN_BREAKBEAM_IN_4 19

#define PIN_POT_GAIN 19
#define PIN_POT_ATTACK 20
#define PIN_POT_DECAY 21
#define PIN_POT_SUSTAIN 22
#define PIN_POT_RELEASE 23

#define PIN_ENC_1_A 0
#define PIN_ENC_1_B 1
#define PIN_ENC_1_BTN 2
#define PIN_ENC_2_A 3
#define PIN_ENC_2_B 4
#define PIN_ENC_2_BTN 5
#define PIN_ENC_3_A 6
#define PIN_ENC_3_B 7
#define PIN_ENC_3_BTN 8
#define PIN_ENC_4_A 25
#define PIN_ENC_4_B 26
#define PIN_ENC_4_BTN 27

#define PIN_MODE_SW 28
#endif

// Hardware state structure
struct RodState
{
    float rotationSpeed;
    int encoderValue;       // Value from rotary encoder
    int encoderButtonState; // State from encoder button (maps to waveform)
    bool longPress;
    float normalizedRange;
};

struct HardwareState
{
    RodState rods[NUM_RODS];
    float knobValues[NUM_KNOBS]; // Gain, Attack, Decay, Sustain, Release
    int mode;
    float modeRaw;
};

class HardwareManager
{
public:
    // Callback types for hardware events
    using LongPressCallback = std::function<void(size_t rodIndex)>;
    using EncoderButtonChangeCallback = std::function<void(size_t rodIndex, int encoderButtonState)>;
    using EncoderValueChangeCallback = std::function<void(size_t rodIndex, int encoderValue)>;

private:
    DaisySeed *hw_;
    RodSensors rodSensors_[NUM_RODS];
    DistanceSensorManager distanceSensorManager_;
    KnobManager knobManager_;

    HardwareState state_;

    // Callbacks
    LongPressCallback longPressCallback_;
    EncoderButtonChangeCallback encoderButtonChangeCallback_;
    EncoderValueChangeCallback encoderValueChangeCallback_;

    // Track previous states to detect changes
    bool prevLongPressState_[NUM_RODS];
    int prevEncoderButtonState_[NUM_RODS];
    int prevEncoderValue_[NUM_RODS];
    static constexpr int LONG_PRESS_THRESHOLD_MS = 700;

    // Update counters for periodic updates
    int distanceSensorUpdateCounter_;
    int knobUpdateCounter_;
    static constexpr int DISTANCE_SENSOR_UPDATE_INTERVAL = 2000;
    static constexpr int KNOB_UPDATE_INTERVAL = 32;

public:
    HardwareManager()
        : hw_(nullptr), distanceSensorUpdateCounter_(0), knobUpdateCounter_(0)
    {
        // Initialize state
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            state_.rods[i] = {0.0f, 0, 0, false, 0.0f};
            prevLongPressState_[i] = false;
            prevEncoderButtonState_[i] = -1; // Initialize to invalid value to trigger first update
            prevEncoderValue_[i] = -1;       // Initialize to invalid value to trigger first update
        }
        for (size_t i = 0; i < NUM_KNOBS; i++)
        {
            state_.knobValues[i] = 0.0f;
        }
        state_.mode = 0;
        state_.modeRaw = 0.0f;
    }

    ~HardwareManager() {}

    // Initialize all hardware components
    void Init(DaisySeed *hw)
    {
        hw_ = hw;

        // Initialize distance sensors
        distanceSensorManager_.Init(hw);

        // Initialize rod sensors
        rodSensors_[0].Init(1, hw->GetPin(PIN_BREAKBEAM_IN_1),
                            hw->GetPin(PIN_ENC_1_A), hw->GetPin(PIN_ENC_1_B),
                            hw->GetPin(PIN_ENC_1_BTN));
        rodSensors_[1].Init(2, hw->GetPin(PIN_BREAKBEAM_IN_2),
                            hw->GetPin(PIN_ENC_2_A), hw->GetPin(PIN_ENC_2_B),
                            hw->GetPin(PIN_ENC_2_BTN));
        rodSensors_[2].Init(3, hw->GetPin(PIN_BREAKBEAM_IN_3),
                            hw->GetPin(PIN_ENC_3_A), hw->GetPin(PIN_ENC_3_B),
                            hw->GetPin(PIN_ENC_3_BTN));

        // Setup ADC for knobs and mode switch
        const int numAdcChannels = 6;
        AdcChannelConfig adcConfig[numAdcChannels];

        adcConfig[0].InitSingle(hw->GetPin(PIN_POT_GAIN));
        adcConfig[1].InitSingle(hw->GetPin(PIN_POT_ATTACK));
        adcConfig[2].InitSingle(hw->GetPin(PIN_POT_DECAY));
        adcConfig[3].InitSingle(hw->GetPin(PIN_POT_SUSTAIN));
        adcConfig[4].InitSingle(hw->GetPin(PIN_POT_RELEASE));
        adcConfig[5].InitSingle(hw->GetPin(PIN_MODE_SW));

        hw->adc.Init(adcConfig, numAdcChannels);
        hw->adc.Start();

        System::Delay(100); // Give ADC time to settle

        // Read initial knob values
        float initialKnobValues[NUM_KNOBS] = {
            hw->adc.GetFloat(0), // Gain
            hw->adc.GetFloat(1), // Attack
            hw->adc.GetFloat(2), // Decay
            hw->adc.GetFloat(3), // Sustain
            hw->adc.GetFloat(4)  // Release
        };

        // Initialize knob manager with initial values
        knobManager_.InitializeAllKnobs(initialKnobValues, NUM_KNOBS);

        // Initialize state with current values
        for (size_t i = 0; i < NUM_KNOBS; i++)
        {
            state_.knobValues[i] = initialKnobValues[i];
        }
        state_.modeRaw = hw->adc.GetFloat(5);
        state_.mode = modeRawToMode(state_.modeRaw, 0);
    }

    // Register knob callbacks (delegates to KnobManager)
    int RegisterKnob(KnobManager::KnobCallback callback, float threshold = 0.03f)
    {
        return knobManager_.RegisterKnob(callback, threshold);
    }

    // Set callbacks for hardware events
    void SetLongPressCallback(LongPressCallback callback)
    {
        longPressCallback_ = callback;
    }

    void SetEncoderButtonChangeCallback(EncoderButtonChangeCallback callback)
    {
        encoderButtonChangeCallback_ = callback;
    }

    void SetEncoderValueChangeCallback(EncoderValueChangeCallback callback)
    {
        encoderValueChangeCallback_ = callback;
    }

    // Process hardware updates (call this in main loop)
    void Process()
    {
        // Process rod sensors (always update)
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodSensors_[i].Process();

            // Get current values
            int currentEncoderValue = rodSensors_[i].GetEncoderVal();
            int currentEncoderButtonState = rodSensors_[i].GetWaveformIndex();
            bool currentLongPress = rodSensors_[i].GetPressTime() > LONG_PRESS_THRESHOLD_MS;

            // Check for encoder value change
            if (currentEncoderValue != prevEncoderValue_[i])
            {
                prevEncoderValue_[i] = currentEncoderValue;
                if (encoderValueChangeCallback_)
                {
                    encoderValueChangeCallback_(i, currentEncoderValue);
                }
            }

            // Check for encoder button state change
            if (currentEncoderButtonState != prevEncoderButtonState_[i])
            {
                prevEncoderButtonState_[i] = currentEncoderButtonState;
                if (encoderButtonChangeCallback_)
                {
                    encoderButtonChangeCallback_(i, currentEncoderButtonState);
                }
            }

            // Check for long press rising edge
            if (!prevLongPressState_[i] && currentLongPress)
            {
                // Rising edge detected - call callback if set
                if (longPressCallback_)
                {
                    longPressCallback_(i);
                }
            }
            prevLongPressState_[i] = currentLongPress;

            // Update state
            state_.rods[i].rotationSpeed = rodSensors_[i].GetRotationSpeed();
            state_.rods[i].encoderValue = currentEncoderValue;
            state_.rods[i].encoderButtonState = currentEncoderButtonState;
            state_.rods[i].longPress = currentLongPress;
        }

        // Update distance sensors periodically (slow)
        distanceSensorUpdateCounter_++;
        if (distanceSensorUpdateCounter_ > DISTANCE_SENSOR_UPDATE_INTERVAL)
        {
            for (size_t i = 0; i < NUM_RODS; i++)
            {
                state_.rods[i].normalizedRange = distanceSensorManager_.GetNormalizedRange(i);
            }
            distanceSensorManager_.UpdateRanges();
            distanceSensorUpdateCounter_ = 0;
        }

        // Update knobs and mode switch periodically
        knobUpdateCounter_++;
        if (knobUpdateCounter_ > KNOB_UPDATE_INTERVAL)
        {
            // Update mode switch
            float newModeRaw = hw_->adc.GetFloat(5);
            int newMode = modeRawToMode(newModeRaw, state_.mode);
            if (newMode != state_.mode)
            {
                state_.mode = newMode;
            }
            state_.modeRaw = newModeRaw;

            // Update knobs
            float knobValues[NUM_KNOBS] = {
                hw_->adc.GetFloat(0), // Gain
                hw_->adc.GetFloat(1), // Attack
                hw_->adc.GetFloat(2), // Decay
                hw_->adc.GetFloat(3), // Sustain
                hw_->adc.GetFloat(4)  // Release
            };

            knobManager_.UpdateAllKnobs(knobValues, NUM_KNOBS);

            // Update state
            for (size_t i = 0; i < NUM_KNOBS; i++)
            {
                state_.knobValues[i] = knobValues[i];
            }

            knobUpdateCounter_ = 0;
        }
    }

    // Get current hardware state (read-only)
    const HardwareState &GetState() const { return state_; }

    // Convenience getters for individual components
    const RodState &GetRodState(size_t rodIndex) const
    {
        return state_.rods[rodIndex];
    }

    float GetKnobValue(size_t knobIndex) const
    {
        return state_.knobValues[knobIndex];
    }

    int GetMode() const { return state_.mode; }
    float GetModeRaw() const { return state_.modeRaw; }

    // Direct access to underlying components (for advanced use cases)
    RodSensors *GetRodSensors() { return rodSensors_; }
    DistanceSensorManager *GetDistanceSensorManager() { return &distanceSensorManager_; }
    KnobManager *GetKnobManager() { return &knobManager_; }
};
