/*
 * AudioPreset - Abstract base class for swappable audio processing presets
 *
 * Each preset encapsulates:
 * - Audio engine(s) and their processing
 * - How hardware sensor values map to audio parameters
 * - Knob behavior (drone mode vs MIDI mode)
 * - Hardware event handling (encoders, buttons, long press)
 *
 * The main firmware delegates all audio-related events through this interface,
 * allowing presets to be swapped at runtime via the mode switch.
 */

#pragma once

#include "daisysp.h"
#include "./utils.h"
#include <cstddef>

namespace daisy
{
    class DaisySeed;
}

struct HardwareState;

class RodSaturationEffect
{
private:
    daisysp::Svf toneFilter_;
    float drive_;
    float targetDrive_;
    float mix_;
    float targetMix_;
    float bypassAmount_;
    float targetBypassAmount_;
    float cutoff_;
    float targetCutoff_;
    float outputTrim_;
    float targetOutputTrim_;
    int mixStep_;
    int lastMixEncoderValue_;
    bool mixEncoderInitialized_;
    bool hardMode_;

public:
    RodSaturationEffect()
        : drive_(1.0f),
          targetDrive_(1.0f),
          mix_(0.0f),
          targetMix_(0.0f),
          bypassAmount_(0.0f),
          targetBypassAmount_(0.0f),
          cutoff_(7000.0f),
          targetCutoff_(7000.0f),
          outputTrim_(1.0f),
          targetOutputTrim_(1.0f),
          mixStep_(0),
          lastMixEncoderValue_(0),
          mixEncoderInitialized_(false),
          hardMode_(false)
    {
    }

    void Init(float sampleRate)
    {
        toneFilter_.Init(sampleRate);
        toneFilter_.SetFreq(cutoff_);
        toneFilter_.SetRes(0.12f);
        drive_ = targetDrive_ = 1.0f;
        mix_ = targetMix_ = 0.0f;
        bypassAmount_ = targetBypassAmount_ = 0.0f;
        cutoff_ = targetCutoff_ = 7000.0f;
        outputTrim_ = targetOutputTrim_ = 1.0f;
        mixStep_ = 0;
        lastMixEncoderValue_ = 0;
        mixEncoderInitialized_ = false;
        hardMode_ = false;
    }

    float Process(float input)
    {
        drive_ += (targetDrive_ - drive_) * 0.0015f;
        outputTrim_ += (targetOutputTrim_ - outputTrim_) * 0.0015f;
        mix_ += (targetMix_ - mix_) * 0.001f;
        bypassAmount_ += (targetBypassAmount_ - bypassAmount_) * 0.001f;

        float cutoffDelta = targetCutoff_ - cutoff_;
        if (fabsf(cutoffDelta) > 1.0f)
        {
            cutoff_ += cutoffDelta * 0.001f;
            toneFilter_.SetFreq(cutoff_);
        }

        float driven = input * drive_;
        float saturated = hardMode_ ? HardClip(driven) : SoftClip(driven);
        toneFilter_.Process(saturated * outputTrim_);
        float wet = toneFilter_.Low();
        float effectiveMix = mix_ * bypassAmount_;
        return input * (1.0f - effectiveMix) + wet * effectiveMix;
    }

    void SetDriveFromRotation(float rotationSpeed)
    {
        float normal = Clamp01(rotationSpeed / 4.0f);
        if (normal < 0.015f)
            normal = 0.0f;

        float curve = normal * normal;
        targetDrive_ = 1.0f + curve * 8.0f;
        targetOutputTrim_ = 1.0f / (1.0f + curve * 1.8f);
    }

    void SetToneFromRange(float normalizedRange)
    {
        float normal = Clamp01(normalizedRange);
        float curve = normal * normal;
        targetCutoff_ = 900.0f + curve * 11000.0f;
    }

    void SetMix(float normalizedRange)
    {
        targetMix_ = Clamp01(normalizedRange);
    }

    float GetMix() const
    {
        return targetMix_;
    }

    void SetEnabled(bool enabled)
    {
        targetBypassAmount_ = enabled ? 1.0f : 0.0f;
    }

    void SetMixFromEncoder(int encoderValue)
    {
        int step = (encoderValue % 10 + 10) % 10;
        if (!mixEncoderInitialized_)
        {
            mixStep_ = step;
            lastMixEncoderValue_ = step;
            mixEncoderInitialized_ = true;
        }
        else
        {
            int delta = step - lastMixEncoderValue_;
            if (delta > 5)
                delta -= 10;
            else if (delta < -5)
                delta += 10;

            mixStep_ += delta;
            if (mixStep_ < 0)
                mixStep_ = 0;
            if (mixStep_ > 9)
                mixStep_ = 9;

            lastMixEncoderValue_ = step;
        }

        SetMix(static_cast<float>(mixStep_) / 9.0f);
    }

    void ToggleSaturationMode()
    {
        hardMode_ = !hardMode_;
    }

    float SoftClip(float value)
    {
        return value / (1.0f + fabsf(value));
    }

    float HardClip(float value)
    {
        if (value > 1.0f)
            return 1.0f;
        if (value < -1.0f)
            return -1.0f;
        return value;
    }
};

class RodDelayEffect
{
private:
    static constexpr size_t MAX_DELAY_SAMPLES = 24000;
    static constexpr float MIN_DELAY_SECONDS = 0.04f;
    static constexpr float MAX_DELAY_SECONDS = 0.5f;
    static constexpr float MAX_FEEDBACK = 0.88f;
    static constexpr float TWO_PI = 6.28318530718f;

    daisysp::DelayLine<float, MAX_DELAY_SAMPLES> delay_;
    float sampleRate_;
    float currentDelaySamples_;
    float targetDelaySamples_;
    float feedback_;
    float targetFeedback_;
    float mix_;
    float targetMix_;
    float feedbackFilter_;
    float feedbackFilterCoeff_;
    float targetFeedbackFilterCoeff_;
    float drive_;
    float targetDrive_;
    float feedbackSaturationAmount_;
    float targetFeedbackSaturationAmount_;
    float writeSaturationAmount_;
    float writeSaturationDrive_;
    float modulationDepthSamples_;
    float modulationRate_;
    float targetRange_;
    float smoothedRange_;
    float previousRange_;
    float rangeMovement_;
    float sinZ_;
    float cosZ_;
    int mixStep_;
    int lastMixEncoderValue_;
    uint32_t lfoNormalizeCounter_;
    bool previousRangeInitialized_;
    bool mixEncoderInitialized_;
    bool writeSaturationEnabled_;

public:
    RodDelayEffect()
        : sampleRate_(48000.0f),
          currentDelaySamples_(4800.0f),
          targetDelaySamples_(4800.0f),
          feedback_(0.0f),
          targetFeedback_(0.0f),
          mix_(0.0f),
          targetMix_(0.0f),
          feedbackFilter_(0.0f),
          feedbackFilterCoeff_(0.08f),
          targetFeedbackFilterCoeff_(0.08f),
          drive_(1.0f),
          targetDrive_(1.0f),
          feedbackSaturationAmount_(0.0f),
          targetFeedbackSaturationAmount_(0.0f),
          writeSaturationAmount_(0.0f),
          writeSaturationDrive_(1.0f),
          modulationDepthSamples_(0.0f),
          modulationRate_(0.15f),
          targetRange_(0.25f),
          smoothedRange_(0.25f),
          previousRange_(0.25f),
          rangeMovement_(0.0f),
          sinZ_(0.0f),
          cosZ_(1.0f),
          mixStep_(0),
          lastMixEncoderValue_(0),
          lfoNormalizeCounter_(0),
          previousRangeInitialized_(false),
          mixEncoderInitialized_(false),
          writeSaturationEnabled_(false)
    {
    }

    void Init(float sampleRate)
    {
        sampleRate_ = sampleRate;
        delay_.Init();
        feedbackFilter_ = 0.0f;
        feedback_ = targetFeedback_ = 0.0f;
        drive_ = targetDrive_ = 1.0f;
        feedbackSaturationAmount_ = targetFeedbackSaturationAmount_ = 0.0f;
        feedbackFilterCoeff_ = targetFeedbackFilterCoeff_ = 0.08f;
        sinZ_ = 0.0f;
        cosZ_ = 1.0f;
        lfoNormalizeCounter_ = 0;
        targetRange_ = 0.25f;
        smoothedRange_ = 0.25f;
        previousRange_ = 0.25f;
        rangeMovement_ = 0.0f;
        previousRangeInitialized_ = false;
        mixStep_ = 0;
        lastMixEncoderValue_ = 0;
        mixEncoderInitialized_ = false;
        writeSaturationEnabled_ = false;
        ApplyWriteSaturationMode();
        SetDelayTimeFromRange(0.25f);
        currentDelaySamples_ = targetDelaySamples_;
        SetMixFromEncoder(0);
        SetFeedbackFromRotation(0.0f);
    }

    float Process(float input)
    {
        UpdateSmoothedRange();
        mix_ += (targetMix_ - mix_) * 0.001f;
        currentDelaySamples_ += (targetDelaySamples_ - currentDelaySamples_) * 0.001f;
        feedback_ += (targetFeedback_ - feedback_) * 0.0015f;
        drive_ += (targetDrive_ - drive_) * 0.0015f;
        feedbackSaturationAmount_ += (targetFeedbackSaturationAmount_ - feedbackSaturationAmount_) * 0.0015f;
        feedbackFilterCoeff_ += (targetFeedbackFilterCoeff_ - feedbackFilterCoeff_) * 0.0015f;
        rangeMovement_ *= 0.9995f;
        modulationDepthSamples_ = sampleRate_ * (0.00002f + rangeMovement_ * 0.00125f);
        modulationRate_ = 0.12f + rangeMovement_ * 1.6f;

        float lfoIncrement = TWO_PI * modulationRate_ / sampleRate_;
        sinZ_ = sinZ_ + lfoIncrement * cosZ_;
        cosZ_ = cosZ_ - lfoIncrement * sinZ_;
        NormalizeLfo();

        float modulatedDelay = currentDelaySamples_ + sinZ_ * modulationDepthSamples_;
        if (modulatedDelay < 1.0f)
            modulatedDelay = 1.0f;
        if (modulatedDelay > MAX_DELAY_SAMPLES - 1)
            modulatedDelay = MAX_DELAY_SAMPLES - 1;

        delay_.SetDelay(modulatedDelay);
        float delayed = delay_.Read();

        feedbackFilter_ += (delayed - feedbackFilter_) * feedbackFilterCoeff_;
        float driven = SaturateFeedback(feedbackFilter_);
        delay_.Write(SaturateWrite(input + driven * feedback_));

        return input * (1.0f - mix_) + delayed * mix_;
    }

    void SetMix(float normalizedRange)
    {
        targetMix_ = Clamp01(normalizedRange);
    }

    float GetMix() const
    {
        return targetMix_;
    }

    void SetMixFromEncoder(int encoderValue)
    {
        int step = (encoderValue % 10 + 10) % 10;
        if (!mixEncoderInitialized_)
        {
            mixStep_ = step;
            lastMixEncoderValue_ = step;
            mixEncoderInitialized_ = true;
        }
        else
        {
            int delta = step - lastMixEncoderValue_;
            if (delta > 5)
                delta -= 10;
            else if (delta < -5)
                delta += 10;

            mixStep_ += delta;
            if (mixStep_ < 0)
                mixStep_ = 0;
            if (mixStep_ > 9)
                mixStep_ = 9;

            lastMixEncoderValue_ = step;
        }

        SetMix(static_cast<float>(mixStep_) / 9.0f);
    }

    void SetDelayTimeFromRange(float normalizedRange)
    {
        float normal = Clamp01(normalizedRange);
        targetRange_ = normal;

        if (!previousRangeInitialized_)
        {
            smoothedRange_ = normal;
            previousRange_ = normal;
            targetDelaySamples_ = RangeToDelaySamples(normal);
            previousRangeInitialized_ = true;
        }
    }

    void SetFeedbackFromRotation(float rotationSpeed)
    {
        float normal = Clamp01(rotationSpeed / 4.0f);
        if (normal < 0.015f)
            normal = 0.0f;

        SetFeedback(normal);
    }

    void SetFeedback(float normalizedFeedback)
    {
        float normal = Clamp01(normalizedFeedback);
        float feedbackCurve = normal * normal * (3.0f - 2.0f * normal);
        targetFeedback_ = feedbackCurve * MAX_FEEDBACK;
        targetDrive_ = 1.0f + normal * 0.45f;
        targetFeedbackSaturationAmount_ = feedbackCurve * 0.35f;
        targetFeedbackFilterCoeff_ = 0.12f + normal * 0.08f;
    }

    void ToggleWriteSaturation()
    {
        writeSaturationEnabled_ = !writeSaturationEnabled_;
        ApplyWriteSaturationMode();
    }

    void ApplyWriteSaturationMode()
    {
        if (writeSaturationEnabled_)
        {
            writeSaturationAmount_ = 0.34f;
            writeSaturationDrive_ = 2.4f;
        }
        else
        {
            writeSaturationAmount_ = 0.035f;
            writeSaturationDrive_ = 1.05f;
        }
    }

    float SaturateFeedback(float value)
    {
        if (feedbackSaturationAmount_ <= 0.0f)
            return value;

        float clipped = SoftClip(value * drive_) / drive_;
        return value * (1.0f - feedbackSaturationAmount_) + clipped * feedbackSaturationAmount_;
    }

    float SaturateWrite(float value)
    {
        if (writeSaturationAmount_ <= 0.0f)
            return value;

        float clipped = SoftClip(value * writeSaturationDrive_) / writeSaturationDrive_;
        return value * (1.0f - writeSaturationAmount_) + clipped * writeSaturationAmount_;
    }

    float SoftClip(float value)
    {
        return value / (1.0f + fabsf(value));
    }

    void UpdateSmoothedRange()
    {
        smoothedRange_ += (targetRange_ - smoothedRange_) * 0.00025f;
        float rangeDelta = fabsf(smoothedRange_ - previousRange_);
        previousRange_ = smoothedRange_;

        float movement = Clamp01(rangeDelta * 9000.0f);
        if (movement > rangeMovement_)
            rangeMovement_ = movement;

        targetDelaySamples_ = RangeToDelaySamples(smoothedRange_);
    }

    float RangeToDelaySamples(float normalizedRange)
    {
        float delaySeconds = MIN_DELAY_SECONDS + (MAX_DELAY_SECONDS - MIN_DELAY_SECONDS) * Clamp01(normalizedRange);
        float delaySamples = delaySeconds * sampleRate_;
        if (delaySamples > MAX_DELAY_SAMPLES - 1)
            delaySamples = MAX_DELAY_SAMPLES - 1;
        return delaySamples;
    }

    void NormalizeLfo()
    {
        lfoNormalizeCounter_++;
        if (lfoNormalizeCounter_ < 512)
            return;

        lfoNormalizeCounter_ = 0;
        float magnitude = sinZ_ * sinZ_ + cosZ_ * cosZ_;
        if (magnitude > 0.0f)
        {
            float scale = 1.0f / sqrtf(magnitude);
            sinZ_ *= scale;
            cosZ_ *= scale;
        }
        else
        {
            sinZ_ = 0.0f;
            cosZ_ = 1.0f;
        }
    }
};

class AudioPreset
{
protected:
    static constexpr size_t CAPPED_ENCODER_STATES_PER_ROD = FINAL_ROD_STATE_COUNT;
    static constexpr size_t CAPPED_ENCODER_SLOT_COUNT = NUM_RODS * CAPPED_ENCODER_STATES_PER_ROD;

    int cappedEncoderSteps_[CAPPED_ENCODER_SLOT_COUNT];
    int cappedEncoderLastValues_[CAPPED_ENCODER_SLOT_COUNT];
    bool cappedEncoderInitialized_[CAPPED_ENCODER_SLOT_COUNT];

    size_t CappedEncoderSlot(size_t rodIndex, int activeState) const
    {
        if (rodIndex >= NUM_RODS)
            rodIndex = NUM_RODS - 1;

        int state = activeState;
        if (state < 0)
            state = 0;
        if (state >= static_cast<int>(CAPPED_ENCODER_STATES_PER_ROD))
            state = static_cast<int>(CAPPED_ENCODER_STATES_PER_ROD) - 1;

        return rodIndex * CAPPED_ENCODER_STATES_PER_ROD + static_cast<size_t>(state);
    }

    int UpdateCappedEncoderStep(size_t slot, int encoderValue, int minStep = 0, int maxStep = 9)
    {
        if (slot >= CAPPED_ENCODER_SLOT_COUNT)
            return minStep;

        int step = (encoderValue % 10 + 10) % 10;
        if (!cappedEncoderInitialized_[slot])
        {
            cappedEncoderSteps_[slot] = step;
            cappedEncoderLastValues_[slot] = step;
            cappedEncoderInitialized_[slot] = true;
            return cappedEncoderSteps_[slot];
        }

        int delta = step - cappedEncoderLastValues_[slot];
        if (delta > 5)
            delta -= 10;
        else if (delta < -5)
            delta += 10;

        cappedEncoderSteps_[slot] += delta;
        if (cappedEncoderSteps_[slot] < minStep)
            cappedEncoderSteps_[slot] = minStep;
        if (cappedEncoderSteps_[slot] > maxStep)
            cappedEncoderSteps_[slot] = maxStep;

        cappedEncoderLastValues_[slot] = step;
        return cappedEncoderSteps_[slot];
    }

    int GetCappedEncoderStep(size_t slot, int fallbackValue, int minStep = 0, int maxStep = 9) const
    {
        if (slot >= CAPPED_ENCODER_SLOT_COUNT || !cappedEncoderInitialized_[slot])
        {
            int fallback = fallbackValue;
            if (fallback < minStep)
                fallback = minStep;
            if (fallback > maxStep)
                fallback = maxStep;
            return fallback;
        }

        return cappedEncoderSteps_[slot];
    }

public:
    AudioPreset()
    {
        for (size_t i = 0; i < CAPPED_ENCODER_SLOT_COUNT; i++)
        {
            cappedEncoderSteps_[i] = 0;
            cappedEncoderLastValues_[i] = 0;
            cappedEncoderInitialized_[i] = false;
        }
    }

    virtual ~AudioPreset() {}

    virtual void Init(float sample_rate, daisy::DaisySeed *hw) = 0;

    /** Produce one mixed audio sample given per-voice ADSR amplitudes */
    virtual float NextSample(float *amps, size_t polyphony, bool isMidiMode) = 0;

    /** Map continuous sensor values to audio parameters (called each audio block) */
    virtual void ProcessSensors(const HardwareState &state, size_t polyphony) = 0;

    /** Encoder rotation changed (normal mode, button not held) */
    virtual void OnEncoderValueChange(size_t rodIndex, int value, const HardwareState &state) = 0;

    /** Encoder button press cycled through states */
    virtual void OnEncoderButtonChange(size_t rodIndex, int buttonState, const HardwareState &state) = 0;

    /** Encoder rotated while button is held */
    virtual void OnHeldEncoderValueChange(size_t rodIndex, int value) = 0;

    /** Long press detected on encoder button */
    virtual void OnLongPress(size_t rodIndex) = 0;

    /** Encoder button released */
    virtual void OnEncoderButtonRelease(size_t rodIndex, bool heldChanged) {}

    /**
     * Knob changed (non-gain knobs only, gain is handled globally)
     * @param knobIndex 0=attack/freq1, 1=decay/freq2, 2=sustain/amp1, 3=release/amp2
     */
    virtual void OnKnobChange(int knobIndex, float value, float delta, bool isMidiMode) = 0;

    /** A voice was triggered - update audio engine for this voice */
    virtual void OnNoteOn(size_t voiceIndex, float freq, size_t polyphony) = 0;

    /** A specific voice's envelope was triggered (called only for the newly allocated voice) */
    virtual void OnVoiceTrigger(size_t voiceIndex) {}

    /** Note released - release any per-voice envelopes */
    virtual void OnNoteOff(int note, int velocity) {}

    /** Raw MIDI note-on before shared voice allocation; useful for mono note stacks/accent. */
    virtual void OnMidiNoteOn(int note, int velocity, int channel) {}

    /** Raw MIDI note-off before shared voice release. */
    virtual void OnMidiNoteOff(int note, int velocity) {}

    /** Pitch bend received */
    virtual void OnPitchBend(float multiplier) {}

    /** MIDI/drone mode changed */
    virtual void OnMidiModeChange(bool isMidiMode) {}

    /** Lower-frequency periodic update for expensive operations */
    virtual void PeriodicUpdate(const HardwareState &state, size_t polyphony) {}

    /** Polyphony count changed */
    virtual void SetPolyphony(size_t polyphony) {}

    /** Value to preview on the status LED after an encoder value change. */
    virtual float GetEncoderPreviewValue(size_t rodIndex, int value, const HardwareState &state)
    {
        return static_cast<float>(value) / 9.0f;
    }
};
