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
#include "hid/led.h"
#include "./utils.h"
#include "./RodSensors.h"
#include "./DistanceSensorManager.h"
#include "./KnobManager.h"
#include <functional>
#include <stdint.h>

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

#define PIN_MIDI_MODE_SW 9

#define PIN_STATUS_LED 24
#endif

// Hardware state structure
struct RodState
{
    float rotationSpeed;
    int encoderValue;       // Value from rotary encoder
    int encoderButtonState; // State from encoder button (maps to waveform)
    int heldEncoderValue;   // Encoder value when button is held (maps to detune)
    bool longPress;
    float normalizedRange;
};

struct HardwareState
{
    RodState rods[NUM_RODS];
    float knobValues[NUM_KNOBS]; // Gain, Attack, Decay, Sustain, Release
    int mode;
    float modeRaw;
    bool midiModeSwitch;
};

class HardwareManager
{
public:
    // Callback types for hardware events
    using LongPressCallback = std::function<void(size_t rodIndex)>;
    using EncoderButtonChangeCallback = std::function<void(size_t rodIndex, int encoderButtonState)>;
    using EncoderValueChangeCallback = std::function<void(size_t rodIndex, int encoderValue)>;
    using HeldEncoderValueChangeCallback = std::function<void(size_t rodIndex, int heldEncoderValue)>;
    using EncoderButtonReleaseCallback = std::function<void(size_t rodIndex, bool heldEncoderValueChanged)>;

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
    HeldEncoderValueChangeCallback heldEncoderValueChangeCallback_;
    EncoderButtonReleaseCallback encoderButtonReleaseCallback_;

    // Track previous states to detect changes
    bool prevLongPressState_[NUM_RODS];
    int prevEncoderButtonState_[NUM_RODS];
    int prevEncoderValue_[NUM_RODS];
    int prevHeldEncoderValue_[NUM_RODS];

    // Track encoder button hold state for held encoder value changes
    bool encoderButtonHeld_[NUM_RODS];           // Is encoder button currently held?
    int encoderValueWhenPressed_[NUM_RODS];      // Encoder value when button was first pressed
    int heldEncoderAccumulatedValue_[NUM_RODS];  // Accumulated encoder value for detune (no rollover)
    bool heldEncoderValueChanged_[NUM_RODS];     // Did held encoder value change while button was held?
    bool longPressThresholdCrossed_[NUM_RODS];   // Did we cross the long press threshold while held?
    float heldEncoderValueChangeTime_[NUM_RODS]; // Timestamp when held encoder value last changed (for cooldown)
    bool suppressButtonStateChange_[NUM_RODS];   // Suppress encoder button state change callback after release with held value change

    static constexpr int LONG_PRESS_THRESHOLD_MS = 700;
    static constexpr float HELD_ENCODER_COOLDOWN_MS = 200.0f; // Cooldown period after held encoder value changes

    // Update counters for periodic updates
    int distanceSensorUpdateCounter_;
    int knobUpdateCounter_;
    static constexpr int DISTANCE_SENSOR_UPDATE_INTERVAL = 2000;
    static constexpr int KNOB_UPDATE_INTERVAL = 32;
    static constexpr uint32_t STATUS_LED_DEFAULT_OFF_MS = 60;
    static constexpr uint32_t STATUS_LED_DEFAULT_ON_MS = 80;
    static constexpr uint32_t STATUS_LED_PREVIEW_MS = 450;

    // Built-in and external status LEDs are normally on; inverse blink briefly turns them off.
    Led statusLed_;
    dsy_gpio midiModeSwitch_;
    bool statusLedState_;
    bool statusLedBlinkActive_;
    bool statusLedBlinkOffPhase_;
    uint8_t statusLedBlinksRemaining_;
    uint32_t statusLedNextTransitionMs_;
    uint32_t statusLedOffMs_;
    uint32_t statusLedOnMs_;
    uint32_t statusLedPreviewUntilMs_;
    float statusLedPreviewBrightness_;

    void ApplyStatusLedOutput()
    {
        if (hw_ == nullptr)
            return;

        if (!statusLedState_)
        {
            hw_->SetLed(false);
            statusLed_.Set(0.0f);
            return;
        }

        hw_->SetLed(true);
        uint32_t now = System::GetNow();
        bool previewActive = static_cast<int32_t>(statusLedPreviewUntilMs_ - now) > 0;
        statusLed_.Set(previewActive ? statusLedPreviewBrightness_ : 1.0f);
    }

    void SetStatusLed(bool state)
    {
        if (hw_ == nullptr)
            return;

        statusLedState_ = state;
        ApplyStatusLedOutput();
    }

    void ProcessStatusLedBlink()
    {
        if (hw_ == nullptr)
            return;

        if (!statusLedBlinkActive_)
        {
            ApplyStatusLedOutput();
            statusLed_.Update();
            return;
        }

        uint32_t now = System::GetNow();
        if (static_cast<int32_t>(now - statusLedNextTransitionMs_) < 0)
        {
            statusLed_.Update();
            return;
        }

        if (statusLedBlinkOffPhase_)
        {
            SetStatusLed(true);
            statusLedBlinkOffPhase_ = false;

            if (statusLedBlinksRemaining_ > 0)
                statusLedBlinksRemaining_--;

            if (statusLedBlinksRemaining_ == 0)
            {
                statusLedBlinkActive_ = false;
                ApplyStatusLedOutput();
                statusLed_.Update();
                return;
            }

            statusLedNextTransitionMs_ = now + statusLedOnMs_;
            statusLed_.Update();
            return;
        }

        SetStatusLed(false);
        statusLedBlinkOffPhase_ = true;
        statusLedNextTransitionMs_ = now + statusLedOffMs_;
        statusLed_.Update();
    }

public:
    HardwareManager()
        : hw_(nullptr), distanceSensorUpdateCounter_(0), knobUpdateCounter_(0),
          statusLedState_(true), statusLedBlinkActive_(false), statusLedBlinkOffPhase_(false),
          statusLedBlinksRemaining_(0), statusLedNextTransitionMs_(0),
          statusLedOffMs_(STATUS_LED_DEFAULT_OFF_MS),
          statusLedOnMs_(STATUS_LED_DEFAULT_ON_MS),
          statusLedPreviewUntilMs_(0),
          statusLedPreviewBrightness_(1.0f)
    {
        // Initialize state
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            state_.rods[i] = {0.0f, 0, 0, 0, false, 0.0f};
            prevLongPressState_[i] = false;
            prevEncoderButtonState_[i] = -1; // Initialize to invalid value to trigger first update
            prevEncoderValue_[i] = -1;       // Initialize to invalid value to trigger first update
            prevHeldEncoderValue_[i] = -1;
            encoderButtonHeld_[i] = false;
            encoderValueWhenPressed_[i] = -1;
            heldEncoderAccumulatedValue_[i] = 0;
            heldEncoderValueChanged_[i] = false;
            longPressThresholdCrossed_[i] = false;
            heldEncoderValueChangeTime_[i] = 0.0f;
            suppressButtonStateChange_[i] = false;
        }
        for (size_t i = 0; i < NUM_KNOBS; i++)
        {
            state_.knobValues[i] = 0.0f;
        }
        state_.mode = 0;
        state_.modeRaw = 0.0f;
        state_.midiModeSwitch = false;
    }

    ~HardwareManager() {}

    // Initialize all hardware components
    void Init(DaisySeed *hw)
    {
        hw_ = hw;

        statusLed_.Init(hw_->GetPin(PIN_STATUS_LED), false, 1000.0f);
        SetStatusLed(true);

        midiModeSwitch_.pin = hw_->GetPin(PIN_MIDI_MODE_SW);
        midiModeSwitch_.mode = DSY_GPIO_MODE_INPUT;
        midiModeSwitch_.pull = DSY_GPIO_PULLUP;
        dsy_gpio_init(&midiModeSwitch_);
        state_.midiModeSwitch = dsy_gpio_read(&midiModeSwitch_) != 0;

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
        rodSensors_[ROW_EFFECT_SATURATION_ROD].SetWaveformStateCount(FINAL_ROD_STATE_COUNT);
        rodSensors_[NUM_RODS - 1].SetWaveformStateCount(FINAL_ROD_STATE_COUNT);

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
    int RegisterKnob(KnobManager::KnobCallback callback, float threshold = KnobManager::DEFAULT_THRESHOLD)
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

    void SetHeldEncoderValueChangeCallback(HeldEncoderValueChangeCallback callback)
    {
        heldEncoderValueChangeCallback_ = callback;
    }

    void SetEncoderButtonReleaseCallback(EncoderButtonReleaseCallback callback)
    {
        encoderButtonReleaseCallback_ = callback;
    }

    void InverseBlinkStatusLed(uint8_t blinkCount = 1,
                               uint32_t offMs = STATUS_LED_DEFAULT_OFF_MS,
                               uint32_t onMs = STATUS_LED_DEFAULT_ON_MS)
    {
        if (hw_ == nullptr || blinkCount == 0)
            return;

        statusLedBlinkActive_ = true;
        statusLedBlinkOffPhase_ = true;
        statusLedBlinksRemaining_ = blinkCount;
        statusLedOffMs_ = offMs;
        statusLedOnMs_ = onMs;
        statusLedNextTransitionMs_ = System::GetNow() + statusLedOffMs_;
        SetStatusLed(false);
    }

    void PreviewStatusLedBrightness(float brightness, uint32_t durationMs = STATUS_LED_PREVIEW_MS)
    {
        if (hw_ == nullptr)
            return;

        statusLedPreviewBrightness_ = Clamp01(brightness);
        statusLedPreviewUntilMs_ = System::GetNow() + durationMs;

        if (!statusLedBlinkActive_)
        {
            SetStatusLed(true);
        }
    }

    // Process hardware updates (call this in main loop)
    void Process()
    {
        ProcessStatusLedBlink();
        state_.midiModeSwitch = dsy_gpio_read(&midiModeSwitch_) != 0;

        // Process rod sensors (always update)
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodSensors_[i].Process();

            // Get current values
            int currentEncoderValue = rodSensors_[i].GetEncoderVal();
            int currentEncoderButtonState = rodSensors_[i].GetWaveformIndex();
            float pressTime = rodSensors_[i].GetPressTime();
            bool encoderButtonCurrentlyHeld = pressTime > 0; // Button is held if press time > 0
            bool currentLongPress = pressTime > LONG_PRESS_THRESHOLD_MS;

            // Detect encoder button press (rising edge)
            if (!encoderButtonHeld_[i] && encoderButtonCurrentlyHeld)
            {
                // Button just pressed - store encoder value and reset flags
                // Only allow button press if held encoder value hasn't changed (to cancel accidental presses)
                if (!heldEncoderValueChanged_[i])
                {
                    encoderButtonHeld_[i] = true;
                    encoderValueWhenPressed_[i] = currentEncoderValue;
                    heldEncoderAccumulatedValue_[i] = 0; // Reset accumulated value when button is pressed
                    heldEncoderValueChanged_[i] = false;
                    longPressThresholdCrossed_[i] = false;
                    // Initialize held encoder value to 0 (center, no detune)
                    state_.rods[i].heldEncoderValue = 0;
                    prevHeldEncoderValue_[i] = currentEncoderValue;
                }
            }

            // Fire long press as soon as threshold is crossed (while still held),
            // but only if the encoder wasn't rotated during the hold
            if (encoderButtonHeld_[i] && currentLongPress && !longPressThresholdCrossed_[i])
            {
                longPressThresholdCrossed_[i] = true;
                if (!heldEncoderValueChanged_[i] && longPressCallback_)
                {
                    longPressCallback_(i);
                }
            }

            // Detect encoder button release (falling edge)
            if (encoderButtonHeld_[i] && !encoderButtonCurrentlyHeld)
            {
                // Button just released
                encoderButtonHeld_[i] = false;

                // Sync prevEncoderValue_ to current encoder value so normal tracking resumes correctly
                // This prevents jumps when encoder is rotated after release
                prevEncoderValue_[i] = currentEncoderValue;

                // If held encoder value changed, suppress button state change callback
                if (heldEncoderValueChanged_[i])
                {
                    suppressButtonStateChange_[i] = true;
                }

                // Fire button release callback (for resetting detune if no held encoder value change)
                if (encoderButtonReleaseCallback_)
                {
                    encoderButtonReleaseCallback_(i, heldEncoderValueChanged_[i]);
                }

                // Reset tracking (but keep heldEncoderValueChanged_ until cooldown expires)
                encoderValueWhenPressed_[i] = -1;
                longPressThresholdCrossed_[i] = false;
                // Note: heldEncoderValueChanged_ is reset after cooldown period expires
            }

            // Check for encoder value change
            // If button is held, don't update prevEncoderValue_ to prevent jumps when released
            if (encoderButtonHeld_[i] || encoderButtonCurrentlyHeld)
            {
                // Button is held - track encoder changes for held encoder value only
                // Don't update prevEncoderValue_ so normal encoder tracking resumes correctly on release
                if (currentEncoderValue != prevEncoderValue_[i])
                {
                    int encoderDelta = currentEncoderValue - prevEncoderValue_[i];

                    // Handle wrap-around: encoder wraps 0-9, so delta could be large
                    // Normalize delta to -1, 0, or 1 (or handle wrap-around)
                    if (encoderDelta > 5)
                    {
                        encoderDelta -= 10; // Wrapped from high to low (e.g., 9 -> 0)
                    }
                    else if (encoderDelta < -5)
                    {
                        encoderDelta += 10; // Wrapped from low to high (e.g., 0 -> 9)
                    }

                    // Accumulate encoder changes (no clamping - application layer handles bounds)
                    if (encoderDelta != 0)
                    {
                        heldEncoderAccumulatedValue_[i] += encoderDelta;

                        // Mark that held encoder value changed and cancel long press
                        heldEncoderValueChanged_[i] = true;
                        heldEncoderValueChangeTime_[i] = System::GetNow() * 1000.0f; // Store timestamp in ms
                        state_.rods[i].heldEncoderValue = heldEncoderAccumulatedValue_[i];

                        // Fire held encoder value change callback
                        if (heldEncoderValueChangeCallback_)
                        {
                            heldEncoderValueChangeCallback_(i, heldEncoderAccumulatedValue_[i]);
                        }
                    }

                    // Update prevEncoderValue_ to current to prevent re-triggering, but this won't affect
                    // normal encoder tracking since we're in held mode
                    prevEncoderValue_[i] = currentEncoderValue;
                }
                // Don't fire normal encoder value change callback when button is held
            }
            else
            {
                // Normal encoder value change (button not held)
                if (currentEncoderValue != prevEncoderValue_[i])
                {
                    prevEncoderValue_[i] = currentEncoderValue;

                    // Check if cooldown period has expired
                    float currentTime = System::GetNow() * 1000.0f;
                    float timeSinceHeldChange = currentTime - heldEncoderValueChangeTime_[i];
                    bool cooldownActive = heldEncoderValueChanged_[i] &&
                                          (timeSinceHeldChange < HELD_ENCODER_COOLDOWN_MS);

                    if (!cooldownActive)
                    {
                        // Cooldown expired - reset flag and allow normal callbacks
                        if (heldEncoderValueChanged_[i])
                        {
                            heldEncoderValueChanged_[i] = false;
                            heldEncoderValueChangeTime_[i] = 0.0f;
                        }

                        if (encoderValueChangeCallback_)
                        {
                            encoderValueChangeCallback_(i, currentEncoderValue);
                        }
                    }
                    // During cooldown, skip normal encoder value change callback
                }
            }

            // Check for encoder button state change (waveform)
            if (currentEncoderButtonState != prevEncoderButtonState_[i])
            {
                prevEncoderButtonState_[i] = currentEncoderButtonState;

                // Check if we should suppress this callback (button released after held encoder value change)
                if (suppressButtonStateChange_[i])
                {
                    // Suppress callback - button was released after held encoder value changed
                    // Reset suppression flag after cooldown expires
                    float currentTime = System::GetNow() * 1000.0f;
                    float timeSinceHeldChange = currentTime - heldEncoderValueChangeTime_[i];
                    if (timeSinceHeldChange >= HELD_ENCODER_COOLDOWN_MS)
                    {
                        suppressButtonStateChange_[i] = false;
                        heldEncoderValueChanged_[i] = false;
                        heldEncoderValueChangeTime_[i] = 0.0f;
                    }
                    // Skip callback during suppression period
                }
                else
                {
                    // Check if cooldown period is active (disable callback during cooldown)
                    float currentTime = System::GetNow() * 1000.0f;
                    float timeSinceHeldChange = currentTime - heldEncoderValueChangeTime_[i];
                    bool cooldownActive = heldEncoderValueChanged_[i] &&
                                          (timeSinceHeldChange < HELD_ENCODER_COOLDOWN_MS);

                    if (!cooldownActive)
                    {
                        if (encoderButtonChangeCallback_)
                        {
                            encoderButtonChangeCallback_(i, currentEncoderButtonState);
                        }
                    }
                    // During cooldown, skip encoder button state change callback
                }
            }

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
    bool IsMidiModeSwitchOn() const { return state_.midiModeSwitch; }

    bool IsEncoderButtonHeld(size_t rodIndex) const
    {
        if (rodIndex >= NUM_RODS)
            return false;
        return encoderButtonHeld_[rodIndex];
    }

    // Direct access to underlying components (for advanced use cases)
    RodSensors *GetRodSensors() { return rodSensors_; }
    DistanceSensorManager *GetDistanceSensorManager() { return &distanceSensorManager_; }
    KnobManager *GetKnobManager() { return &knobManager_; }
};
