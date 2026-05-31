#pragma once

#include "daisysp.h"
#include "./AudioPreset.h"
#include <cstddef>
#include <math.h>

#ifndef MAX_POLYPHONY
#define MAX_POLYPHONY 4
#endif

template <size_t max_voices>
class VoiceManager;

class Acid303Preset : public AudioPreset
{
private:
    static constexpr size_t MAX_HELD_NOTES_ = 8;
    static constexpr float MIN_SLIDE_SECONDS_ = 0.006f;
    static constexpr float MAX_SLIDE_SECONDS_ = 0.75f;
    static constexpr float MIN_DECAY_SECONDS_ = 0.045f;
    static constexpr float MAX_DECAY_SECONDS_ = 1.8f;
    static constexpr float MIN_AMP_DECAY_SECONDS_ = 0.035f;
    static constexpr float MAX_AMP_DECAY_SECONDS_ = 1.4f;
    static constexpr float AMP_ATTACK_SECONDS_ = 0.009f;
    static constexpr float AMP_RETRIGGER_LEVEL_ = 0.05f;
    static constexpr float AMP_SUSTAIN_FLOOR_ = 0.13f;
    static constexpr float AMP_DECAY_BYPASS_THRESHOLD_ = 0.995f;
    static constexpr float RESONANCE_MIN_ = 0.08f;
    static constexpr float RESONANCE_MAX_ = 0.90f;
    static constexpr float RESONANCE_SMOOTH_COEFF_ = 0.0015f;
    static constexpr float OUTPUT_GAIN_ = 1.45f;

    Oscillator sawOsc_;
    Oscillator squareOsc_;
    Svf filter_;
    RodSaturationEffect saturationEffect_;
    VoiceManager<MAX_POLYPHONY> *voiceManager_;

    float sampleRate_;
    float currentFreq_;
    float targetFreq_;
    float glideCoeff_;
    float pitchBend_;
    float filterEnv_;
    float filterDecayCoeff_;
    float ampEnv_;
    float ampAttackCoeff_;
    float ampReleaseCoeff_;
    float ampDecayEnv_;
    float ampDecayCoeff_;
    float cutoffBase_;
    float cutoffDistance_;
    float envAmount_;
    float resonance_;
    float resonanceTarget_;
    float waveformBlend_;
    float accentDepth_;
    float accentGain_;
    float slideTimeSeconds_;
    float driveTrim_;
    int accentThreshold_;
    int currentNote_;
    int heldNotes_[MAX_HELD_NOTES_];
    size_t heldNoteCount_;
    bool ampGate_;
    bool ampDecayEnabled_;

    float RotationToNormal(float rotationSpeed) const
    {
        return Clamp01(rotationSpeed / 8.0f);
    }

    void SetSlideTime(float seconds)
    {
        slideTimeSeconds_ = seconds;
        if (slideTimeSeconds_ <= MIN_SLIDE_SECONDS_)
        {
            glideCoeff_ = 1.0f;
            return;
        }

        glideCoeff_ = 1.0f - expf(-1.0f / (sampleRate_ * slideTimeSeconds_));
    }

    void SetFilterDecay(float seconds)
    {
        float decay = fmaxf(seconds, MIN_DECAY_SECONDS_);
        filterDecayCoeff_ = expf(-1.0f / (sampleRate_ * decay));
    }

    void SetAmpDecay(float seconds)
    {
        float decay = fmaxf(seconds, MIN_AMP_DECAY_SECONDS_);
        ampDecayCoeff_ = expf(-1.0f / (sampleRate_ * decay));
    }

    float NormalToFilterDecay(float normal) const
    {
        return MIN_DECAY_SECONDS_ * powf(MAX_DECAY_SECONDS_ / MIN_DECAY_SECONDS_, Clamp01(normal));
    }

    float NormalToSlideTime(float normal) const
    {
        float clamped = Clamp01(normal);
        return MIN_SLIDE_SECONDS_ + clamped * clamped * MAX_SLIDE_SECONDS_;
    }

    float NormalToAmpDecay(float normal) const
    {
        return MIN_AMP_DECAY_SECONDS_ * powf(MAX_AMP_DECAY_SECONDS_ / MIN_AMP_DECAY_SECONDS_, Clamp01(normal));
    }

    float NormalToResonance(float normal) const
    {
        float clamped = Clamp01(normal);
        return RESONANCE_MIN_ + clamped * clamped * (RESONANCE_MAX_ - RESONANCE_MIN_);
    }

    void SetResonanceFromNormal(float normal)
    {
        resonanceTarget_ = NormalToResonance(normal);
    }

    void SetAmpDecayFromNormal(float normal)
    {
        float clamped = Clamp01(normal);
        ampDecayEnabled_ = clamped < AMP_DECAY_BYPASS_THRESHOLD_;
        if (ampDecayEnabled_)
        {
            SetAmpDecay(NormalToAmpDecay(clamped));
        }
    }

    void PushHeldNote(int note)
    {
        RemoveHeldNote(note);
        for (size_t i = heldNoteCount_; i > 0; i--)
        {
            if (i < MAX_HELD_NOTES_)
            {
                heldNotes_[i] = heldNotes_[i - 1];
            }
        }
        heldNotes_[0] = note;
        if (heldNoteCount_ < MAX_HELD_NOTES_)
        {
            heldNoteCount_++;
        }
    }

    void RemoveHeldNote(int note)
    {
        for (size_t i = 0; i < heldNoteCount_; i++)
        {
            if (heldNotes_[i] != note)
                continue;

            for (size_t j = i; j + 1 < heldNoteCount_; j++)
            {
                heldNotes_[j] = heldNotes_[j + 1];
            }
            heldNoteCount_--;
            return;
        }
    }

    float CalculateAccent(int velocity) const
    {
        if (velocity < accentThreshold_)
            return 0.0f;

        float range = static_cast<float>(127 - accentThreshold_);
        if (range < 1.0f)
            range = 1.0f;

        return Clamp01(static_cast<float>(velocity - accentThreshold_) / range) * accentDepth_;
    }

    void SetTargetNote(int note, bool retriggerEnvelope, float accent)
    {
        currentNote_ = note;
        targetFreq_ = mtof(note);
        accentGain_ = accent;

        if (currentFreq_ <= 0.0f || retriggerEnvelope)
        {
            currentFreq_ = targetFreq_;
        }

        if (retriggerEnvelope)
        {
            filterEnv_ = 1.0f;
            if (ampDecayEnabled_)
            {
                ampDecayEnv_ = 1.0f;
                ampEnv_ = fminf(ampEnv_, AMP_RETRIGGER_LEVEL_);
            }
        }
        else if (accent > 0.0f && filterEnv_ < accent)
        {
            filterEnv_ = accent;
        }

        ampGate_ = true;
    }

    void AllNotesOff()
    {
        heldNoteCount_ = 0;
        currentNote_ = -1;
        ampGate_ = false;
        accentGain_ = 0.0f;
    }

    float SoftClip(float value) const
    {
        return value / (1.0f + fabsf(value));
    }

public:
    Acid303Preset()
        : voiceManager_(nullptr),
          sampleRate_(48000.0f),
          currentFreq_(mtof(36)),
          targetFreq_(mtof(36)),
          glideCoeff_(1.0f),
          pitchBend_(1.0f),
          filterEnv_(0.0f),
          filterDecayCoeff_(0.999f),
          ampEnv_(0.0f),
          ampAttackCoeff_(0.05f),
          ampReleaseCoeff_(0.001f),
          ampDecayEnv_(0.0f),
          ampDecayCoeff_(0.999f),
          cutoffBase_(0.35f),
          cutoffDistance_(0.35f),
          envAmount_(0.45f),
          resonance_(0.35f),
          resonanceTarget_(0.35f),
          waveformBlend_(0.0f),
          accentDepth_(0.65f),
          accentGain_(0.0f),
          slideTimeSeconds_(0.06f),
          driveTrim_(1.0f),
          accentThreshold_(100),
          currentNote_(-1),
          heldNoteCount_(0),
          ampGate_(false),
          ampDecayEnabled_(true)
    {
        for (size_t i = 0; i < MAX_HELD_NOTES_; i++)
        {
            heldNotes_[i] = -1;
        }
    }

    void SetVoiceManager(VoiceManager<MAX_POLYPHONY> *vm) { voiceManager_ = vm; }

    void Init(float sample_rate, DaisySeed *hw) override
    {
        sampleRate_ = sample_rate;
        sawOsc_.Init(sample_rate);
        sawOsc_.SetWaveform(Oscillator::WAVE_POLYBLEP_SAW);
        sawOsc_.SetAmp(1.0f);
        squareOsc_.Init(sample_rate);
        squareOsc_.SetWaveform(Oscillator::WAVE_POLYBLEP_SQUARE);
        squareOsc_.SetAmp(1.0f);

        filter_.Init(sample_rate);
        filter_.SetFreq(1200.0f);
        filter_.SetRes(resonance_);
        filter_.SetDrive(0.45f);

        saturationEffect_.Init(sample_rate);
        saturationEffect_.SetEnabled(true);
        saturationEffect_.SetMix(0.25f);
        SetSlideTime(slideTimeSeconds_);
        SetFilterDecay(0.35f);
        SetAmpDecay(0.25f);
        ampAttackCoeff_ = 1.0f - expf(-1.0f / (sampleRate_ * AMP_ATTACK_SECONDS_));
        ampReleaseCoeff_ = 1.0f - expf(-1.0f / (sampleRate_ * 0.09f));
    }

    float NextSample(float *amps, size_t polyphony, bool isMidiMode) override
    {
        currentFreq_ += (targetFreq_ - currentFreq_) * glideCoeff_;
        float oscFreq = currentFreq_ * pitchBend_;
        sawOsc_.SetFreq(oscFreq);
        squareOsc_.SetFreq(oscFreq);

        float saw = sawOsc_.Process();
        float square = squareOsc_.Process();
        float signal = saw * (1.0f - waveformBlend_) + square * waveformBlend_;

        filterEnv_ *= filterDecayCoeff_;
        ampDecayEnv_ *= ampDecayCoeff_;
        float ampTarget = ampGate_ ? 1.0f : 0.0f;
        float ampCoeff = ampGate_ ? ampAttackCoeff_ : ampReleaseCoeff_;
        ampEnv_ += (ampTarget - ampEnv_) * ampCoeff;
        float ampDecayLevel = ampDecayEnabled_ ? AMP_SUSTAIN_FLOOR_ + ampDecayEnv_ * (1.0f - AMP_SUSTAIN_FLOOR_) : 1.0f;
        resonance_ += (resonanceTarget_ - resonance_) * RESONANCE_SMOOTH_COEFF_;

        float cutoffMidi = 30.0f +
                           cutoffBase_ * 30.0f +
                           cutoffDistance_ * 42.0f +
                           filterEnv_ * (envAmount_ * 34.0f + accentGain_ * 24.0f);
        float cutoff = mtof(cutoffMidi);
        if (cutoff < 120.0f)
            cutoff = 120.0f;
        if (cutoff > 14000.0f)
            cutoff = 14000.0f;

        filter_.SetFreq(cutoff);
        filter_.SetRes(resonance_);
        filter_.Process(signal);
        signal = filter_.Low();

        signal = saturationEffect_.Process(signal);
        float accentAmp = 1.0f + accentGain_ * 0.45f;
        signal = SoftClip(signal * driveTrim_ * accentAmp) / driveTrim_;
        return signal * ampEnv_ * ampDecayLevel * OUTPUT_GAIN_;
    }

    void ProcessSensors(const HardwareState &state, size_t polyphony) override
    {
        cutoffDistance_ = Clamp01(state.rods[0].normalizedRange);
        envAmount_ = 0.08f + RotationToNormal(state.rods[0].rotationSpeed) * 0.92f;

        cutoffBase_ = Clamp01(state.rods[1].normalizedRange);

        float driveNormal = RotationToNormal(state.rods[1].rotationSpeed);
        saturationEffect_.SetDriveFromRotation(state.rods[1].rotationSpeed);
        saturationEffect_.SetMix(0.12f + driveNormal * 0.58f);
        driveTrim_ = 1.0f + driveNormal * driveNormal * 2.0f;

        SetFilterDecay(NormalToFilterDecay(state.rods[2].normalizedRange));

        accentDepth_ = 0.2f + RotationToNormal(state.rods[2].rotationSpeed) * 0.8f;
    }

    void OnEncoderValueChange(size_t rodIndex, int value, const HardwareState &state) override
    {
        if (rodIndex == 0)
        {
            int step = UpdateCappedEncoderStep(CappedEncoderSlot(rodIndex, state.rods[rodIndex].encoderButtonState), value);
            SetResonanceFromNormal(static_cast<float>(step) / 9.0f);
            return;
        }

        if (rodIndex == 1)
        {
            int step = UpdateCappedEncoderStep(CappedEncoderSlot(rodIndex, state.rods[rodIndex].encoderButtonState), value);
            waveformBlend_ = static_cast<float>(step) / 9.0f;
            return;
        }

        if (rodIndex == 2)
        {
            int step = UpdateCappedEncoderStep(CappedEncoderSlot(rodIndex, state.rods[rodIndex].encoderButtonState), value);
            SetAmpDecayFromNormal(static_cast<float>(step) / 9.0f);
        }
    }

    float GetEncoderPreviewValue(size_t rodIndex, int value, const HardwareState &state) override
    {
        if (rodIndex >= NUM_RODS)
            return 0.0f;

        size_t slot = CappedEncoderSlot(rodIndex, state.rods[rodIndex].encoderButtonState);
        return static_cast<float>(GetCappedEncoderStep(slot, value)) / 9.0f;
    }

    void OnEncoderButtonChange(size_t rodIndex, int buttonState, const HardwareState &state) override
    {
        if (rodIndex == 1)
        {
            waveformBlend_ = Clamp01(static_cast<float>(ClampWaveformState(buttonState)) / 3.0f);
        }
    }

    void OnHeldEncoderValueChange(size_t rodIndex, int value) override
    {
        if (rodIndex == 0)
        {
            SetResonanceFromNormal((static_cast<float>(value) + 100.0f) / 200.0f);
            return;
        }

        if (rodIndex == 1)
        {
            SetResonanceFromNormal((static_cast<float>(value) + 100.0f) / 200.0f);
            return;
        }

        if (rodIndex == 2)
        {
            accentThreshold_ = 60 + static_cast<int>(Clamp01((static_cast<float>(value) + 100.0f) / 200.0f) * 60.0f);
        }
    }

    void OnLongPress(size_t rodIndex) override
    {
        if (rodIndex == 0)
        {
            cutoffBase_ = 0.35f;
            return;
        }

        if (rodIndex == 1)
        {
            waveformBlend_ = 0.0f;
            return;
        }

        if (rodIndex == 2)
        {
            accentThreshold_ = 100;
        }
    }

    void OnKnobChange(int knobIndex, float value, float delta, bool isMidiMode) override
    {
        float normal = Clamp01(value);
        switch (knobIndex)
        {
        case 0:
            SetSlideTime(NormalToSlideTime(normal));
            break;
        case 1:
            accentThreshold_ = 60 + static_cast<int>(normal * 60.0f);
            break;
        case 2:
            SetFilterDecay(NormalToFilterDecay(normal));
            break;
        case 3:
            waveformBlend_ = normal;
            break;
        }
    }

    void OnMidiNoteOn(int note, int velocity, int channel) override
    {
        bool retriggerEnvelope = heldNoteCount_ == 0;
        PushHeldNote(note);
        SetTargetNote(note, retriggerEnvelope, CalculateAccent(velocity));
    }

    void OnMidiNoteOff(int note, int velocity) override
    {
        RemoveHeldNote(note);
        if (heldNoteCount_ == 0)
        {
            currentNote_ = -1;
            ampGate_ = false;
            accentGain_ = 0.0f;
            return;
        }

        SetTargetNote(heldNotes_[0], false, 0.0f);
    }

    void OnNoteOn(size_t voiceIndex, float freq, size_t polyphony) override {}

    void OnNoteOff(int note, int velocity) override {}

    void OnPitchBend(float multiplier) override
    {
        pitchBend_ = multiplier;
    }

    void OnMidiModeChange(bool isMidiMode) override
    {
        if (!isMidiMode)
        {
            AllNotesOff();
        }
        pitchBend_ = 1.0f;
    }

    void SetPolyphony(size_t polyphony) override {}
};
