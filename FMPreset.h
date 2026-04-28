/*
 * FMPreset - FM synthesis preset
 *
 * Polyphonic FM synth with per-rod sensor mappings:
 * - Rod 0 distance -> DJ filter position
 * - Rod 1 rotation speed -> LFO frequency
 * - Rod 1 encoder -> carrier:modulator ratio
 * - Rod 1 distance -> modulation index
 *
 * Knobs in drone mode: carrier freq 1, carrier freq 2, amp 1, amp 2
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

class HardwareManager;

class FMPreset : public AudioPreset
{
private:
    FMSynth fmSynths_[MAX_POLYPHONY];
    Line fmAmpLines_[2];
    float fmAmp_[2];
    float fmAmpTargets_[2];
    uint8_t fmAmpLineFinished_[2];
    VoiceManager<MAX_POLYPHONY> *voiceManager_;
    HardwareManager *hardwareManager_;
    size_t currentPolyphony_;

public:
    FMPreset() : voiceManager_(nullptr), hardwareManager_(nullptr), currentPolyphony_(MAX_POLYPHONY)
    {
        fmAmp_[0] = 1.0f;
        fmAmp_[1] = 1.0f;
        fmAmpTargets_[0] = 1.0f;
        fmAmpTargets_[1] = 1.0f;
        fmAmpLineFinished_[0] = 1;
        fmAmpLineFinished_[1] = 1;
    }
    ~FMPreset() {}

    void SetVoiceManager(VoiceManager<MAX_POLYPHONY> *vm) { voiceManager_ = vm; }
    void SetHardwareManager(HardwareManager *hm) { hardwareManager_ = hm; }

    void Init(float sample_rate, daisy::DaisySeed *hw) override
    {
        for (size_t i = 0; i < 2; i++)
        {
            fmAmpLines_[i].Init(sample_rate);
            fmAmpLineFinished_[i] = 1;
        }

        for (size_t i = 0; i < MAX_POLYPHONY; i++)
        {
            fmSynths_[i].Init(sample_rate, hw);
        }
    }

    float NextSample(float *amps, size_t polyphony, bool isMidiMode) override
    {
        for (size_t i = 0; i < 2; i++)
        {
            if (!fmAmpLineFinished_[i])
            {
                fmAmp_[i] = fmAmpLines_[i].Process(&fmAmpLineFinished_[i]);
            }
        }

        float result = 0.0f;
        for (size_t i = 0; i < MAX_POLYPHONY; i++)
        {
            float fmSignal = fmSynths_[i].Process() * amps[i];
            if (!isMidiMode && i < 2)
            {
                fmSignal *= fmAmp_[i];
            }
            result += fmSignal;
        }
        return result * 0.8f;
    }

    void ProcessSensors(const HardwareState &state, size_t polyphony) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            const RodState &rodState = state.rods[i];
            if (IsDelayEffectState(i, rodState.encoderButtonState))
                continue;

            int waveformState = ClampWaveformState(rodState.encoderButtonState);
            for (size_t j = 0; j < polyphony; j++)
            {
                fmSynths_[j].HandleSensorUpdate(
                    i, rodState.rotationSpeed, rodState.encoderValue,
                    waveforms[waveformState], rodState.normalizedRange);
            }
        }
    }

    void OnEncoderValueChange(size_t rodIndex, int value, const HardwareState &state) override
    {
        const RodState &rodState = state.rods[rodIndex];
        if (IsDelayEffectState(rodIndex, rodState.encoderButtonState))
            return;

        int waveformState = ClampWaveformState(rodState.encoderButtonState);
        for (size_t j = 0; j < currentPolyphony_; j++)
        {
            fmSynths_[j].HandleSensorUpdate(
                rodIndex, rodState.rotationSpeed, value,
                waveforms[waveformState], rodState.normalizedRange);
        }
    }

    void OnEncoderButtonChange(size_t rodIndex, int buttonState, const HardwareState &state) override
    {
        const RodState &rodState = state.rods[rodIndex];
        if (IsDelayEffectState(rodIndex, buttonState))
            return;

        int waveformState = ClampWaveformState(buttonState);
        for (size_t j = 0; j < currentPolyphony_; j++)
        {
            fmSynths_[j].HandleSensorUpdate(
                rodIndex, rodState.rotationSpeed, rodState.encoderValue,
                waveforms[waveformState], rodState.normalizedRange);
        }
    }

    void OnHeldEncoderValueChange(size_t rodIndex, int value) override
    {
    }

    void OnLongPress(size_t rodIndex) override
    {
    }

    void OnKnobChange(int knobIndex, float value, float delta, bool isMidiMode) override
    {
        if (isMidiMode)
        {
            // Check if an encoder is held to route knobs to FM envelopes
            bool enc1Held = hardwareManager_ && hardwareManager_->IsEncoderButtonHeld(1);
            bool enc2Held = hardwareManager_ && hardwareManager_->IsEncoderButtonHeld(2);

            if (enc1Held)
            {
                // Held encoder 1 → mod index envelope ADSR
                for (size_t j = 0; j < MAX_POLYPHONY; j++)
                {
                    switch (knobIndex)
                    {
                    case 0: fmSynths_[j].SetModIndexEnvAttack(knobToAttackTime(value)); break;
                    case 1: fmSynths_[j].SetModIndexEnvDecay(knobToDecayTime(value)); break;
                    case 2: fmSynths_[j].SetModIndexEnvSustain(value); break;
                    case 3: fmSynths_[j].SetModIndexEnvRelease(knobToReleaseTime(value)); break;
                    }
                }
            }
            else if (enc2Held)
            {
                // Held encoder 2 → feedback envelope ADSR
                for (size_t j = 0; j < MAX_POLYPHONY; j++)
                {
                    switch (knobIndex)
                    {
                    case 0: fmSynths_[j].SetFeedbackEnvAttack(knobToAttackTime(value)); break;
                    case 1: fmSynths_[j].SetFeedbackEnvDecay(knobToDecayTime(value)); break;
                    case 2: fmSynths_[j].SetFeedbackEnvSustain(value); break;
                    case 3: fmSynths_[j].SetFeedbackEnvRelease(knobToReleaseTime(value)); break;
                    }
                }
            }
            else
            {
                // No encoder held → voice amplitude ADSR (normal behavior)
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
        }
        else
        {
            switch (knobIndex)
            {
            case 0:
            {
                float freq = potToFreq(value, 0, delta);
                fmSynths_[0].SetCarrierFreq(freq);
                break;
            }
            case 1:
            {
                float freq = potToFreq(value, 1, delta);
                if (currentPolyphony_ > 1)
                {
                    fmSynths_[1].SetCarrierFreq(freq);
                }
                break;
            }
            case 2:
                SetDroneAmp(0, value);
                break;
            case 3:
                SetDroneAmp(1, value);
                break;
            }
        }
    }

    void OnNoteOn(size_t voiceIndex, float freq, size_t polyphony) override
    {
        fmSynths_[voiceIndex].SetCarrierFreq(freq);
        fmSynths_[voiceIndex].SetModulatorFreq(freq * 2.f);
    }

    void OnVoiceTrigger(size_t voiceIndex) override
    {
        fmSynths_[voiceIndex].TriggerEnvelopes();
    }

    void OnNoteOff(int note, int velocity) override
    {
        Voice *voices = voiceManager_->GetVoices();
        for (size_t i = 0; i < currentPolyphony_; i++)
        {
            if (voices[i].IsActive() && voices[i].GetNote() == note)
            {
                fmSynths_[i].ReleaseEnvelopes();
            }
        }
    }

    void PeriodicUpdate(const HardwareState &state, size_t polyphony) override
    {
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            float rotationSpeed = state.rods[i].rotationSpeed;
            for (size_t j = 0; j < polyphony; j++)
            {
                fmSynths_[j].HandleRotationSpeedUpdate(i, rotationSpeed);
            }
        }
    }

    void SetPolyphony(size_t polyphony) override
    {
        currentPolyphony_ = polyphony;
    }

    void SetDroneAmp(size_t ampIndex, float value)
    {
        if (ampIndex >= 2)
            return;

        float targetAmp = fclamp(value, 0.0f, 1.0f);
        if (fabsf(targetAmp - fmAmpTargets_[ampIndex]) <= 0.001f)
            return;

        fmAmpTargets_[ampIndex] = targetAmp;
        fmAmpLines_[ampIndex].Start(fmAmp_[ampIndex], fmAmpTargets_[ampIndex], 0.03f);
        fmAmpLineFinished_[ampIndex] = 0;
    }
};
