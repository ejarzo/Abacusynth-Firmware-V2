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
public:
    struct RodConfig
    {
        int waveformState = 0;
        int harmonic = 1;
        float detuneCents = 0.0f;
        int lfoTarget = 1;
        bool allowEffects = true;
        bool encoderControlsHarmonic = true;
        bool buttonControlsWaveform = true;
        bool heldEncoderControlsDetune = true;
        bool resetDetuneOnHarmonicChange = true;
        bool longPressControlsLfoTarget = true;
        bool spinControlsLfo = true;
        bool rangeControlsRange = true;
        bool randomizePhaseOnApply = false;
    };

    struct Config
    {
        RodConfig rods[NUM_RODS];
        float lfoMaxDepths[NUM_LFO_TARGETS];
        bool allowSaturationEffect = true;
        bool allowDelayEffect = true;
    };

private:
    RodOscillators<MAX_POLYPHONY> rodOscillators_[NUM_RODS];
    int rowStates_[NUM_RODS];
    float rodMixLevels_[NUM_RODS];
    float rodMixTargets_[NUM_RODS];
    RodSaturationEffect saturationEffect_;
    RodDelayEffect delayEffect_;
    bool delayEnabled_;
    bool initialized_;
    Config config_;
    VoiceManager<MAX_POLYPHONY> *voiceManager_;

    enum WaveformState
    {
        WAVEFORM_SINE = 0,
        WAVEFORM_TRIANGLE = 1,
        WAVEFORM_SAW = 2,
        WAVEFORM_SQUARE = 3,
        WAVEFORM_NOISE = 4,
    };

    static void ConfigureRod(Config &config, size_t rodIndex, int waveformState, int harmonic, float detuneCents, int lfoTarget = 1)
    {
        if (rodIndex >= NUM_RODS)
            return;

        config.rods[rodIndex].waveformState = waveformState;
        config.rods[rodIndex].harmonic = harmonic;
        config.rods[rodIndex].detuneCents = detuneCents;
        config.rods[rodIndex].lfoTarget = lfoTarget;
        config.rods[rodIndex].resetDetuneOnHarmonicChange = detuneCents == 0.0f;
        config.rods[rodIndex].randomizePhaseOnApply = detuneCents != 0.0f || waveformState == WAVEFORM_SAW || waveformState == WAVEFORM_SQUARE;
    }

    static Config MakeDefaultConfig()
    {
        Config config;
        for (size_t i = 0; i < NUM_LFO_TARGETS; i++)
        {
            config.lfoMaxDepths[i] = 1.0f;
        }
        config.lfoMaxDepths[0] = 0.86f;
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            config.rods[i].waveformState = 0;
            config.rods[i].harmonic = 1;
            config.rods[i].detuneCents = 0.0f;
            config.rods[i].lfoTarget = 1;
        }
        return config;
    }

    static Config MakeOctaveOrganConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_TRIANGLE, 1, 0.0f);
        ConfigureRod(config, 1, WAVEFORM_TRIANGLE, 2, 0.0f);
        ConfigureRod(config, 2, WAVEFORM_TRIANGLE, 4, 0.0f);
        return config;
    }

    static Config MakeFifthsDroneConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_TRIANGLE, 1, -3.0f);
        ConfigureRod(config, 1, WAVEFORM_TRIANGLE, 3, 0.0f);
        ConfigureRod(config, 2, WAVEFORM_TRIANGLE, 2, 3.0f);
        return config;
    }

    static Config MakeShimmerStackConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_TRIANGLE, 1, 0.0f, 1);
        ConfigureRod(config, 1, WAVEFORM_TRIANGLE, 2, 5.0f, 1);
        ConfigureRod(config, 2, WAVEFORM_TRIANGLE, 6, -5.0f, 1);
        return config;
    }

    static Config MakeDirtyUnisonConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_SAW, 1, -18.0f);
        ConfigureRod(config, 1, WAVEFORM_SQUARE, 1, 0.0f);
        ConfigureRod(config, 2, WAVEFORM_SAW, 1, 18.0f);
        return config;
    }

    static Config MakeBellPartialConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_SINE, 1, 0.0f);
        ConfigureRod(config, 1, WAVEFORM_SINE, 3, 8.0f);
        ConfigureRod(config, 2, WAVEFORM_SINE, 7, -11.0f);
        return config;
    }

    static Config MakeHollowPwmConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_SQUARE, 1, -7.0f, 0);
        ConfigureRod(config, 1, WAVEFORM_SQUARE, 1, 7.0f, 0);
        ConfigureRod(config, 2, WAVEFORM_SQUARE, 2, 0.0f, 0);
        return config;
    }

    static Config MakeBassReinforceConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_SINE, 1, 0.0f);
        ConfigureRod(config, 1, WAVEFORM_TRIANGLE, 1, -4.0f);
        ConfigureRod(config, 2, WAVEFORM_SAW, 2, 2.0f);
        return config;
    }

    static Config MakeNoiseTopperConfig()
    {
        Config config = MakeDefaultConfig();
        ConfigureRod(config, 0, WAVEFORM_SINE, 1, 0.0f);
        ConfigureRod(config, 1, WAVEFORM_SAW, 2, 0.0f);
        ConfigureRod(config, 2, WAVEFORM_NOISE, 1, 0.0f);
        return config;
    }

    static Config MakeSuperSawConfig()
    {
        Config config = MakeDefaultConfig();
        float center = (static_cast<float>(NUM_RODS) - 1.0f) * 0.5f;
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            ConfigureRod(config, i, WAVEFORM_SAW, 1, (static_cast<float>(i) - center) * 12.0f);
            config.rods[i].resetDetuneOnHarmonicChange = false;
            config.rods[i].randomizePhaseOnApply = true;
        }
        return config;
    }

public:
    AdditivePreset() : delayEnabled_(false), initialized_(false), config_(MakeDefaultConfig()), voiceManager_(nullptr)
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

    void SetConfig(const Config &config)
    {
        config_ = config;
        if (initialized_)
        {
            ApplyConfig();
        }
    }

    const Config &GetConfig() const { return config_; }

    static Config DefaultConfig() { return MakeDefaultConfig(); }
    static Config OctaveOrganConfig() { return MakeOctaveOrganConfig(); }
    static Config FifthsDroneConfig() { return MakeFifthsDroneConfig(); }
    static Config ShimmerStackConfig() { return MakeShimmerStackConfig(); }
    static Config DirtyUnisonConfig() { return MakeDirtyUnisonConfig(); }
    static Config BellPartialConfig() { return MakeBellPartialConfig(); }
    static Config HollowPwmConfig() { return MakeHollowPwmConfig(); }
    static Config BassReinforceConfig() { return MakeBassReinforceConfig(); }
    static Config NoiseTopperConfig() { return MakeNoiseTopperConfig(); }
    static Config SuperSawConfig() { return MakeSuperSawConfig(); }

    void Init(float sample_rate, daisy::DaisySeed *hw) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodOscillators_[i].Init(sample_rate);
        }
        saturationEffect_.Init(sample_rate);
        delayEffect_.Init(sample_rate);
        initialized_ = true;
        ApplyConfig();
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
            bool saturationSelected = config_.allowSaturationEffect &&
                                      config_.rods[i].allowEffects &&
                                      IsSaturationEffectState(i, rowStates_[i]);
            bool delaySelected = config_.allowDelayEffect &&
                                 config_.rods[i].allowEffects &&
                                 IsDelayEffectState(i, rowStates_[i]);
            rodMixTargets_[i] = (saturationSelected || delaySelected) ? 0.0f : 1.0f;

            if (saturationSelected)
            {
                saturationEffect_.SetEnabled(true);
                saturationEffect_.SetDriveFromRotation(rodState.rotationSpeed);
                saturationEffect_.SetToneFromRange(rodState.normalizedRange);
                saturationEffect_.SetMixFromEncoder(rodState.encoderValue);
                continue;
            }

            if (delaySelected)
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

            if (config_.rods[i].spinControlsLfo)
            {
                rodOscillators_[i].SetLfoFreq(rodState.rotationSpeed);
            }
            if (config_.rods[i].rangeControlsRange)
            {
                rodOscillators_[i].SetRange(rodState.normalizedRange);
            }
        }
    }

    void OnEncoderValueChange(size_t rodIndex, int value, const HardwareState &state) override
    {
        if (config_.allowSaturationEffect && config_.rods[rodIndex].allowEffects &&
            IsSaturationEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
        {
            saturationEffect_.SetMixFromEncoder(value);
            return;
        }

        if (config_.allowDelayEffect && config_.rods[rodIndex].allowEffects &&
            IsDelayEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
        {
            delayEffect_.SetMixFromEncoder(value);
            return;
        }

        if (!config_.rods[rodIndex].encoderControlsHarmonic)
            return;

        if (config_.rods[rodIndex].resetDetuneOnHarmonicChange)
        {
            rodOscillators_[rodIndex].SetDetune(0.0f);
        }
        rodOscillators_[rodIndex].SetHarmonic(value);
    }

    float GetEncoderPreviewValue(size_t rodIndex, int value, const HardwareState &state) override
    {
        if (config_.allowSaturationEffect && config_.rods[rodIndex].allowEffects &&
            IsSaturationEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
        {
            return saturationEffect_.GetMix();
        }

        if (config_.allowDelayEffect && config_.rods[rodIndex].allowEffects &&
            IsDelayEffectState(rodIndex, state.rods[rodIndex].encoderButtonState))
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
        bool saturationSelected = config_.allowSaturationEffect &&
                                  config_.rods[rodIndex].allowEffects &&
                                  IsSaturationEffectState(rodIndex, buttonState);
        bool delaySelected = config_.allowDelayEffect &&
                             config_.rods[rodIndex].allowEffects &&
                             IsDelayEffectState(rodIndex, buttonState);
        rodMixTargets_[rodIndex] = (saturationSelected || delaySelected) ? 0.0f : 1.0f;

        if (saturationSelected)
        {
            const RodState &rodState = state.rods[rodIndex];
            saturationEffect_.SetEnabled(true);
            saturationEffect_.SetDriveFromRotation(rodState.rotationSpeed);
            saturationEffect_.SetToneFromRange(rodState.normalizedRange);
            saturationEffect_.SetMixFromEncoder(rodState.encoderValue);
            return;
        }

        if (delaySelected)
        {
            const RodState &rodState = state.rods[rodIndex];
            delayEnabled_ = true;
            delayEffect_.SetDelayTimeFromRange(rodState.normalizedRange);
            delayEffect_.SetMixFromEncoder(rodState.encoderValue);
            delayEffect_.SetFeedbackFromRotation(rodState.rotationSpeed);
            return;
        }

        if (!config_.rods[rodIndex].buttonControlsWaveform)
        {
            ApplyRodConfig(rodIndex);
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
        if (config_.allowSaturationEffect && config_.rods[rodIndex].allowEffects &&
            IsSaturationEffectState(rodIndex, rowStates_[rodIndex]))
        {
            return;
        }

        if (config_.allowDelayEffect && config_.rods[rodIndex].allowEffects &&
            IsDelayEffectState(rodIndex, rowStates_[rodIndex]))
        {
            return;
        }

        if (!config_.rods[rodIndex].heldEncoderControlsDetune)
            return;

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
        if (config_.allowSaturationEffect && config_.rods[rodIndex].allowEffects &&
            IsSaturationEffectState(rodIndex, rowStates_[rodIndex]))
        {
            saturationEffect_.ToggleSaturationMode();
            return;
        }

        if (config_.allowDelayEffect && config_.rods[rodIndex].allowEffects &&
            IsDelayEffectState(rodIndex, rowStates_[rodIndex]))
        {
            delayEffect_.ToggleWriteSaturation();
            return;
        }

        if (!config_.rods[rodIndex].longPressControlsLfoTarget)
            return;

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

    void ApplyConfig()
    {
        delayEnabled_ = false;
        saturationEffect_.SetEnabled(false);

        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rowStates_[i] = config_.rods[i].waveformState;
            rodMixTargets_[i] = IsConfiguredEffectState(i) ? 0.0f : 1.0f;
            ApplyRodConfig(i);
        }
    }

    void ApplyRodConfig(size_t rodIndex)
    {
        const RodConfig &rodConfig = config_.rods[rodIndex];
        for (size_t i = 0; i < NUM_LFO_TARGETS; i++)
        {
            rodOscillators_[rodIndex].SetLfoMaxDepth(i, config_.lfoMaxDepths[i]);
        }
        int waveformState = ClampWaveformState(rodConfig.waveformState);
        if (waveformState > 3)
        {
            rodOscillators_[rodIndex].SetNoise(true);
        }
        else
        {
            rodOscillators_[rodIndex].SetOscWaveform(waveforms[waveformState]);
        }
        rodOscillators_[rodIndex].SetHarmonic(rodConfig.harmonic);
        rodOscillators_[rodIndex].SetDetune(rodConfig.detuneCents);
        rodOscillators_[rodIndex].SetLfoTarget(rodConfig.lfoTarget);
        if (rodConfig.randomizePhaseOnApply)
        {
            rodOscillators_[rodIndex].RandomizePhase();
        }
    }

    bool IsConfiguredEffectState(size_t rodIndex) const
    {
        return config_.rods[rodIndex].allowEffects &&
               ((config_.allowSaturationEffect && IsSaturationEffectState(rodIndex, rowStates_[rodIndex])) ||
                (config_.allowDelayEffect && IsDelayEffectState(rodIndex, rowStates_[rodIndex])));
    }
};
