#pragma once

#include "daisysp.h"
#include "./AudioPreset.h"
#include "./HardwareManager.h"
#include <cstddef>
#include <math.h>

#ifndef MAX_POLYPHONY
#define MAX_POLYPHONY 4
#endif

#ifndef NUM_RODS
#define NUM_RODS 3
#endif

#ifndef NUM_WAVEFORMS
#define NUM_WAVEFORMS 5
#endif

template <size_t max_voices>
class VoiceManager;

class SineRodPreset : public AudioPreset
{
private:
    enum QuantizeMode
    {
        QUANTIZE_OFF = 0,
        QUANTIZE_CHROMATIC = 1,
        QUANTIZE_E_MAJOR = 2,
        NUM_QUANTIZE_MODES = 3,
    };

    Oscillator oscillators_[NUM_RODS][MAX_POLYPHONY];
    WhiteNoise rodNoiseOscs_[NUM_RODS][MAX_POLYPHONY];
    WhiteNoise textureNoise_;
    Svf toneFilter_;
    RodDelayEffect delayEffect_;
    RodSaturationEffect saturationEffect_;
    VoiceManager<MAX_POLYPHONY> *voiceManager_;
    float rodLevels_[NUM_RODS];
    float rodLevelTargets_[NUM_RODS];
    float rodFreqs_[NUM_RODS];
    float rodFreqTargets_[NUM_RODS];
    float baseMidiNote_;
    float sampleRate_;
    float glideTimeSeconds_;
    float glideCoeff_;
    float textureAmount_;
    float textureAmountTarget_;
    float filterCutoff_;
    float filterCutoffTarget_;
    int transposeSemitones_;
    float pitchBend_;
    size_t currentPolyphony_;
    QuantizeMode quantizeMode_;
    bool rodIsNoise_[NUM_RODS];

    static constexpr float ROTATION_VOLUME_MIN_RPS = 0.08f;
    static constexpr float ROTATION_VOLUME_MAX_RPS = 12.0f;
    static constexpr float DISTANCE_PITCH_RANGE_SEMITONES = 12.0f;
    static constexpr float ROD_FOURTH_RATIO = 1.3348398f; // 2^(5/12), like adjacent bass guitar strings.
    static constexpr float MIN_GLIDE_SECONDS = 0.003f;
    static constexpr float MAX_GLIDE_SECONDS = 1.5f;

    void SetGlideTime(float seconds)
    {
        glideTimeSeconds_ = seconds;
        if (glideTimeSeconds_ <= MIN_GLIDE_SECONDS)
        {
            glideCoeff_ = 1.0f;
            return;
        }

        glideCoeff_ = 1.0f - expf(-1.0f / (sampleRate_ * glideTimeSeconds_));
    }

    bool IsEMajorPitchClass(int midiNote) const
    {
        int pitchClass = (midiNote % 12 + 12) % 12;
        return pitchClass == 4 ||  // E
               pitchClass == 6 ||  // F#
               pitchClass == 8 ||  // G#
               pitchClass == 9 ||  // A
               pitchClass == 11 || // B
               pitchClass == 1 ||  // C#
               pitchClass == 3;    // D#
    }

    float QuantizeToEMajor(float midiNote) const
    {
        int center = static_cast<int>(floorf(midiNote + 0.5f));
        int nearest = center;
        float nearestDistance = 999.0f;

        for (int candidate = center - 6; candidate <= center + 6; candidate++)
        {
            if (!IsEMajorPitchClass(candidate))
                continue;

            float distance = fabsf(midiNote - static_cast<float>(candidate));
            if (distance < nearestDistance)
            {
                nearest = candidate;
                nearestDistance = distance;
            }
        }

        return static_cast<float>(nearest);
    }

    float QuantizeMidiNote(float midiNote) const
    {
        if (quantizeMode_ == QUANTIZE_OFF)
        {
            return midiNote;
        }

        if (quantizeMode_ == QUANTIZE_CHROMATIC)
        {
            return floorf(midiNote + 0.5f);
        }

        return QuantizeToEMajor(midiNote);
    }

    float RangeToFrequency(float normalizedRange, size_t rodIndex) const
    {
        float normal = Clamp01(normalizedRange);
        float midiNote = baseMidiNote_ + normal * DISTANCE_PITCH_RANGE_SEMITONES + static_cast<float>(transposeSemitones_);
        float freq = mtof(QuantizeMidiNote(midiNote));
        for (size_t i = 0; i < rodIndex; i++)
        {
            freq *= ROD_FOURTH_RATIO;
        }
        return freq;
    }

    float RotationToLevel(float rotationSpeed) const
    {
        float normal = (rotationSpeed - ROTATION_VOLUME_MIN_RPS) /
                       (ROTATION_VOLUME_MAX_RPS - ROTATION_VOLUME_MIN_RPS);
        return Clamp01(normal);
    }

    void ApplyRodWaveform(size_t rodIndex, int buttonState)
    {
        if (rodIndex >= NUM_RODS)
            return;

        int waveformState = ClampWaveformState(buttonState);
        rodIsNoise_[rodIndex] = waveformState >= NUM_WAVEFORMS - 1;
        if (rodIsNoise_[rodIndex])
            return;

        for (size_t i = 0; i < MAX_POLYPHONY; i++)
        {
            oscillators_[rodIndex][i].SetWaveform(waveforms[waveformState]);
        }
    }

public:
    SineRodPreset()
        : voiceManager_(nullptr),
          baseMidiNote_(38.0f),
          sampleRate_(48000.0f),
          glideTimeSeconds_(0.2f),
          glideCoeff_(0.0001f),
          textureAmount_(0.0f),
          textureAmountTarget_(0.0f),
          filterCutoff_(12000.0f),
          filterCutoffTarget_(12000.0f),
          transposeSemitones_(0),
          pitchBend_(1.0f),
          currentPolyphony_(MAX_POLYPHONY),
          quantizeMode_(QUANTIZE_E_MAJOR)
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodLevels_[i] = 0.0f;
            rodLevelTargets_[i] = 0.0f;
            rodFreqs_[i] = mtof(50);
            rodFreqTargets_[i] = mtof(50);
            rodIsNoise_[i] = false;
        }
    }

    void SetVoiceManager(VoiceManager<MAX_POLYPHONY> *vm) { voiceManager_ = vm; }

    void Init(float sample_rate, DaisySeed *hw) override
    {
        sampleRate_ = sample_rate;
        SetGlideTime(glideTimeSeconds_);
        textureNoise_.Init();
        textureNoise_.SetAmp(1.0f);
        toneFilter_.Init(sample_rate);
        toneFilter_.SetFreq(filterCutoff_);
        toneFilter_.SetRes(0.15f);
        delayEffect_.Init(sample_rate);
        saturationEffect_.Init(sample_rate);
        saturationEffect_.SetEnabled(true);

        for (size_t i = 0; i < NUM_RODS; i++)
        {
            for (size_t j = 0; j < MAX_POLYPHONY; j++)
            {
                oscillators_[i][j].Init(sample_rate);
                oscillators_[i][j].SetWaveform(Oscillator::WAVE_SIN);
                oscillators_[i][j].SetAmp(1.0f);
                oscillators_[i][j].SetFreq(rodFreqs_[i]);
                rodNoiseOscs_[i][j].Init();
                rodNoiseOscs_[i][j].SetAmp(0.45f);
            }
        }
    }

    float NextSample(float *amps, size_t polyphony, bool isMidiMode) override
    {
        float result = 0.0f;
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodLevels_[i] += (rodLevelTargets_[i] - rodLevels_[i]) * 0.001f;
            rodFreqs_[i] += (rodFreqTargets_[i] - rodFreqs_[i]) * glideCoeff_;

            float rodSignal = 0.0f;
            for (size_t j = 0; j < polyphony; j++)
            {
                if (rodIsNoise_[i])
                {
                    rodSignal += rodNoiseOscs_[i][j].Process() * amps[j];
                }
                else
                {
                    oscillators_[i][j].SetFreq(rodFreqs_[i] * pitchBend_);
                    rodSignal += oscillators_[i][j].Process() * amps[j];
                }
            }

            result += rodSignal * rodLevels_[i];
        }

        textureAmount_ += (textureAmountTarget_ - textureAmount_) * 0.001f;
        filterCutoff_ += (filterCutoffTarget_ - filterCutoff_) * 0.001f;
        toneFilter_.SetFreq(filterCutoff_);

        float signal = result * (0.75f / static_cast<float>(NUM_RODS));
        signal += textureNoise_.Process() * textureAmount_;
        toneFilter_.Process(signal);
        signal = toneFilter_.Low();
        signal = saturationEffect_.Process(signal);
        signal = delayEffect_.Process(signal);
        return signal;
    }

    void ProcessSensors(const HardwareState &state, size_t polyphony) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodLevelTargets_[i] = RotationToLevel(state.rods[i].rotationSpeed);
            rodFreqTargets_[i] = RangeToFrequency(state.rods[i].normalizedRange, i);
        }
    }

    void OnEncoderValueChange(size_t rodIndex, int value, const HardwareState &state) override
    {
        if (rodIndex == 0)
        {
            int step = (value % 10 + 10) % 10;
            if (step < 5)
                quantizeMode_ = QUANTIZE_CHROMATIC;
            else
                quantizeMode_ = QUANTIZE_E_MAJOR;
            return;
        }

        if (rodIndex == 1)
        {
            int step = (value % 10 + 10) % 10;
            float normalizedStep = static_cast<float>(step) / 9.0f;

            // Keep some dry signal at max so repeats are obvious, and add repeats as the delay control rises.
            delayEffect_.SetMix(normalizedStep * 0.7f);
            delayEffect_.SetFeedback(normalizedStep * 0.72f);
            return;
        }

        if (rodIndex == 2)
        {
            saturationEffect_.SetMixFromEncoder(value);
        }
    }

    void OnEncoderButtonChange(size_t rodIndex, int buttonState, const HardwareState &state) override
    {
        ApplyRodWaveform(rodIndex, buttonState);
    }

    void OnHeldEncoderValueChange(size_t rodIndex, int value) override
    {
        if (rodIndex == 0)
        {
            transposeSemitones_ = static_cast<int>(constrain(static_cast<float>(value), -24, 24));
            return;
        }

        if (rodIndex == 1)
        {
            delayEffect_.SetFeedback(Clamp01(static_cast<float>(value) / 100.0f));
            return;
        }

        if (rodIndex == 2)
        {
            saturationEffect_.SetToneFromRange(Clamp01((static_cast<float>(value) + 100.0f) / 200.0f));
        }
    }

    void OnLongPress(size_t rodIndex) override
    {
        quantizeMode_ = static_cast<QuantizeMode>((quantizeMode_ + 1) % NUM_QUANTIZE_MODES);
    }

    void OnKnobChange(int knobIndex, float value, float delta, bool isMidiMode) override
    {
        switch (knobIndex)
        {
        case 0:
            baseMidiNote_ = 26.0f + Clamp01(value) * 36.0f;
            break;
        case 1:
        {
            float glideAmount = Clamp01(value);
            SetGlideTime(MIN_GLIDE_SECONDS + glideAmount * glideAmount * MAX_GLIDE_SECONDS);
            break;
        }
        case 2:
            textureAmountTarget_ = Clamp01(value) * 0.2f;
            break;
        case 3:
            filterCutoffTarget_ = mtof(35.0f + Clamp01(value) * 95.0f);
            break;
        }
    }

    void OnNoteOn(size_t voiceIndex, float freq, size_t polyphony) override {}

    void OnPitchBend(float multiplier) override
    {
        pitchBend_ = multiplier;
    }

    void OnMidiModeChange(bool isMidiMode) override
    {
        if (isMidiMode)
        {
            pitchBend_ = 1.0f;
        }
    }

    void SetPolyphony(size_t polyphony) override
    {
        currentPolyphony_ = polyphony;
    }
};
