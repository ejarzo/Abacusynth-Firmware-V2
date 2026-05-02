/*
 * AdditivePreset - Additive synthesis preset
 *
 * Each rod controls a harmonic oscillator. Sensor mappings:
 * - Rotation speed -> vibrato/tremolo LFO
 * - Distance -> filter cutoff (saw/square) or gain (sine/triangle)
 * - Encoder rotation -> harmonic multiplier
 * - Encoder button -> waveform shape
 * - Held encoder rotation -> detune in cents
 * - Long press -> toggle vibrato/tremolo
 *
 * Knobs in drone mode: freq1, freq2, amp1, amp2
 * Knobs in MIDI mode: attack, decay, sustain, release
 */

#pragma once

#include "./AudioPreset.h"

#ifndef MAX_POLYPHONY
#define MAX_POLYPHONY 4
#endif

#ifndef NUM_RODS
#define NUM_RODS 3
#endif

class AdditivePreset : public AudioPreset
{
private:
    RodOscillators<MAX_POLYPHONY> rodOscillators_[NUM_RODS];
    int rowStates_[NUM_RODS];
    float rodMixLevels_[NUM_RODS];
    float rodMixTargets_[NUM_RODS];
    RodSaturationEffect saturationEffect_;
    RodDelayEffect delayEffect_;
    bool delayEnabled_;
    VoiceManager<MAX_POLYPHONY> *voiceManager_;

public:
    AdditivePreset() : delayEnabled_(false), voiceManager_(nullptr)
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rowStates_[i] = 0;
            rodMixLevels_[i] = 1.0f;
            rodMixTargets_[i] = 1.0f;
        }
    }
    ~AdditivePreset() {}

    void SetVoiceManager(VoiceManager<MAX_POLYPHONY> *vm) { voiceManager_ = vm; }

    void Init(float sample_rate, daisy::DaisySeed *hw) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodOscillators_[i].Init(sample_rate);
        }
        saturationEffect_.Init(sample_rate);
        delayEffect_.Init(sample_rate);
    }

    float NextSample(float *amps, size_t polyphony, bool isMidiMode) override
    {
        float result = 0.0f;
        float activeOscillatorWeight = 0.0f;
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodMixLevels_[i] += (rodMixTargets_[i] - rodMixLevels_[i]) * 0.001f;

            float rodWeight = rodMixLevels_[i];
            result += rodOscillators_[i].Process(amps) * rodWeight;
            activeOscillatorWeight += rodWeight;
        }

        if (activeOscillatorWeight > 0.001f)
        {
            result /= activeOscillatorWeight;
        }

        result = saturationEffect_.Process(result);

        if (delayEnabled_)
        {
            result = delayEffect_.Process(result);
        }

        return result;
    }

    void ProcessSensors(const HardwareState &state, size_t polyphony) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            const RodState &rodState = state.rods[i];
            rowStates_[i] = rodState.encoderButtonState;
            rodMixTargets_[i] = IsRodEffectState(i, rowStates_[i]) ? 0.0f : 1.0f;
            if (IsSaturationEffectState(i, rodState.encoderButtonState))
            {
                saturationEffect_.SetEnabled(true);
                saturationEffect_.SetDriveFromRotation(rodState.rotationSpeed);
                saturationEffect_.SetToneFromRange(rodState.normalizedRange);
                saturationEffect_.SetMixFromEncoder(rodState.encoderValue);
                continue;
            }

            if (IsDelayEffectState(i, rodState.encoderButtonState))
            {
                delayEnabled_ = true;
                delayEffect_.SetDelayTimeFromRange(rodState.normalizedRange);
                delayEffect_.SetMixFromEncoder(rodState.encoderValue);
                delayEffect_.SetFeedbackFromRotation(rodState.rotationSpeed);
                continue;
            }

            if (i == ROW_EFFECT_SATURATION_ROD)
            {
                saturationEffect_.SetEnabled(false);
            }

            if (IsLastRod(i))
            {
                delayEnabled_ = false;
            }

            rodOscillators_[i].SetLfoFreq(rodState.rotationSpeed);
            rodOscillators_[i].SetRange(rodState.normalizedRange);
        }
    }

    void OnEncoderValueChange(size_t rodIndex, int value, const HardwareState &state) override
    {
        if (IsSaturationEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
        {
            saturationEffect_.SetMixFromEncoder(value);
            return;
        }

        if (IsDelayEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
        {
            delayEffect_.SetMixFromEncoder(value);
            return;
        }

        rodOscillators_[rodIndex].SetDetune(0.0f);
        rodOscillators_[rodIndex].SetHarmonic(value);
    }

    float GetEncoderPreviewValue(size_t rodIndex, int value, const HardwareState &state) override
    {
        if (IsSaturationEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
        {
            return saturationEffect_.GetMix();
        }

        if (IsDelayEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
        {
            return delayEffect_.GetMix();
        }

        int harmonic = value;
        if (harmonic < 1)
            harmonic = 1;
        if (harmonic > 10)
            harmonic = 10;
        return static_cast<float>(harmonic - 1) / 9.0f;
    }

    void OnEncoderButtonChange(size_t rodIndex, int buttonState, const HardwareState &state) override
    {
        rowStates_[rodIndex] = buttonState;
        rodMixTargets_[rodIndex] = IsRodEffectState(rodIndex, buttonState) ? 0.0f : 1.0f;
        if (IsSaturationEffectState(rodIndex, buttonState))
        {
            const RodState &rodState = state.rods[rodIndex];
            saturationEffect_.SetEnabled(true);
            saturationEffect_.SetDriveFromRotation(rodState.rotationSpeed);
            saturationEffect_.SetToneFromRange(rodState.normalizedRange);
            saturationEffect_.SetMixFromEncoder(rodState.encoderValue);
            return;
        }

        if (IsDelayEffectState(rodIndex, buttonState))
        {
            const RodState &rodState = state.rods[rodIndex];
            delayEnabled_ = true;
            delayEffect_.SetDelayTimeFromRange(rodState.normalizedRange);
            delayEffect_.SetMixFromEncoder(rodState.encoderValue);
            delayEffect_.SetFeedbackFromRotation(rodState.rotationSpeed);
            return;
        }

        if (rodIndex == ROW_EFFECT_SATURATION_ROD)
        {
            saturationEffect_.SetEnabled(false);
        }

        if (IsLastRod(rodIndex))
        {
            delayEnabled_ = false;
        }

        int waveformState = ClampWaveformState(buttonState);
        if (waveformState > 3)
        {
            rodOscillators_[rodIndex].SetNoise(true);
        }
        else
        {
            rodOscillators_[rodIndex].SetOscWaveform(waveforms[waveformState]);
        }
    }

    void OnHeldEncoderValueChange(size_t rodIndex, int value) override
    {
        if (IsSaturationEffectState(rodIndex, rowStates_[rodIndex]))
        {
            return;
        }

        if (IsDelayEffectState(rodIndex, rowStates_[rodIndex]))
        {
            return;
        }

        const int DETUNE_MIN_CENTS = -100;
        const int DETUNE_MAX_CENTS = 100;
        int clampedValue = value;
        if (clampedValue < DETUNE_MIN_CENTS)
            clampedValue = DETUNE_MIN_CENTS;
        if (clampedValue > DETUNE_MAX_CENTS)
            clampedValue = DETUNE_MAX_CENTS;
        rodOscillators_[rodIndex].SetDetune(static_cast<float>(clampedValue));
    }

    void OnLongPress(size_t rodIndex) override
    {
        if (IsSaturationEffectState(rodIndex, rowStates_[rodIndex]))
        {
            saturationEffect_.ToggleSaturationMode();
            return;
        }

        if (IsDelayEffectState(rodIndex, rowStates_[rodIndex]))
        {
            delayEffect_.ToggleWriteSaturation();
            return;
        }

        rodOscillators_[rodIndex].IncrementLfoTarget();
    }

    void OnKnobChange(int knobIndex, float value, float delta, bool isMidiMode) override
    {
        if (isMidiMode)
        {
            switch (knobIndex)
            {
            case 0:
                voiceManager_->SetAttack(knobToAttackTime(value));
                break;
            case 1:
                voiceManager_->SetDecay(knobToDecayTime(value));
                break;
            case 2:
                voiceManager_->SetSustain(value);
                break;
            case 3:
                voiceManager_->SetRelease(knobToReleaseTime(value));
                break;
            }
        }
        else
        {
            switch (knobIndex)
            {
            case 0:
                for (size_t i = 0; i < NUM_RODS; i++)
                    rodOscillators_[i].SetFundamentalFreq(potToFreq(value, 0, delta), 0);
                break;
            case 1:
                for (size_t i = 0; i < NUM_RODS; i++)
                    rodOscillators_[i].SetFundamentalFreq(potToFreq(value, 1, delta), 1);
                break;
            case 2:
                for (size_t i = 0; i < NUM_RODS; i++)
                    rodOscillators_[i].SetAmp(value, 0);
                break;
            case 3:
                for (size_t i = 0; i < NUM_RODS; i++)
                    rodOscillators_[i].SetAmp(value, 1);
                break;
            }
        }
    }

    void OnNoteOn(size_t voiceIndex, float freq, size_t polyphony) override
    {
        for (size_t j = 0; j < NUM_RODS; j++)
        {
            rodOscillators_[j].SetFundamentalFreq(freq, voiceIndex);
        }
    }

    void OnPitchBend(float multiplier) override
    {
        for (size_t j = 0; j < NUM_RODS; j++)
        {
            rodOscillators_[j].SetPitchBend(multiplier);
        }
    }

    void OnMidiModeChange(bool isMidiMode) override
    {
        if (isMidiMode)
        {
            for (size_t i = 0; i < NUM_RODS; i++)
            {
                rodOscillators_[i].SetAmp(1);
            }
        }
    }

    void SetPolyphony(size_t polyphony) override
    {
        for (size_t j = 0; j < NUM_RODS; j++)
        {
            rodOscillators_[j].SetCurrentPolyphony(polyphony);
        }
    }
};
