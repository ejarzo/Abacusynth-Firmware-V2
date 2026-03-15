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
    VoiceManager<MAX_POLYPHONY> *voiceManager_;

public:
    AdditivePreset() : voiceManager_(nullptr) {}
    ~AdditivePreset() {}

    void SetVoiceManager(VoiceManager<MAX_POLYPHONY> *vm) { voiceManager_ = vm; }

    void Init(float sample_rate, daisy::DaisySeed *hw) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodOscillators_[i].Init(sample_rate);
        }
    }

    float NextSample(float *amps, size_t polyphony, bool isMidiMode) override
    {
        float result = 0.0f;
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            result += rodOscillators_[i].Process(amps);
        }
        return result / NUM_RODS;
    }

    void ProcessSensors(const HardwareState &state, size_t polyphony) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            const RodState &rodState = state.rods[i];
            rodOscillators_[i].SetLfoFreq(rodState.rotationSpeed);
            rodOscillators_[i].SetRange(rodState.normalizedRange);
        }
    }

    void OnEncoderValueChange(size_t rodIndex, int value, const HardwareState &state) override
    {
        rodOscillators_[rodIndex].SetDetune(0.0f);
        rodOscillators_[rodIndex].SetHarmonic(value);
    }

    void OnEncoderButtonChange(size_t rodIndex, int buttonState, const HardwareState &state) override
    {
        if (buttonState > 3)
        {
            rodOscillators_[rodIndex].SetNoise(true);
        }
        else
        {
            rodOscillators_[rodIndex].SetOscWaveform(waveforms[buttonState]);
        }
    }

    void OnHeldEncoderValueChange(size_t rodIndex, int value) override
    {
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
        rodOscillators_[rodIndex].IncrementLfoTarget();
    }

    void OnKnobChange(int knobIndex, float value, float delta, bool isMidiMode) override
    {
        if (isMidiMode)
        {
            switch (knobIndex)
            {
            case 0:
                voiceManager_->SetAttack((value - 0.1f) * 5.f);
                break;
            case 1:
                voiceManager_->SetDecay(value * 5.f);
                break;
            case 2:
                voiceManager_->SetSustain(value);
                break;
            case 3:
                voiceManager_->SetRelease(value * 5.f);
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
