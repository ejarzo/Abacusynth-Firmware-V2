#include "daisy_seed.h"
#include "daisysp.h"
#include <math.h>
#include "Logger.h"
#include "DJFilter.h"

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

static constexpr float FM_ENV_ATTACK_SHAPE = 0.35f;

class FMSynth
{
public:
    DaisySeed *hw;

    Line gainLine;
    Line lfoDepthLine;
    Line lfoFreqLine;
    Line modulationIndexLine;
    Line feedbackLine;
    Line djFilterLine;    // Smooth DJ filter transitions
    Line djResonanceLine; // Smooth resonance transitions

    Adsr modIndexEnv_;
    Adsr feedbackEnv_;
    bool envGate_ = true;

    float lfoFreq;
    float lfoDepth;
    float prevDepth;
    float lfoFreqTarget;
    float lfoDepthTarget;
    float modulationIndexTarget;
    uint8_t lfoDepthLineFinished;
    uint8_t lfoFreqLineFinished;
    uint8_t modulationIndexLineFinished;
    uint8_t feedbackLineFinished;
    uint8_t djFilterLineFinished;
    uint8_t djResonanceLineFinished;

    int ratioIndex; // Now the main ratio selector

    // DJ filter change threshold
    float prevDJFilterDistance;
    static constexpr float djFilterThreshold = 0.01f; // Only update if change > 2%

    /*
        Efficient LFO
        https://www.earlevel.com/main/2003/03/02/the-digital-state-variable-filter/
    */
    float sinZ = 0.0;
    float cosZ = 1.0;

    int lfoTarget = 1;

    DJFilter djFilter; // DJ filter instance

    FMSynth() {}
    ~FMSynth() {}

    void Init(float sample_rate, DaisySeed *_hw)
    {
        // HW for debugging
        hw = _hw;

        LOG("FMSynth init");

        // init oscillators
        car_.Init(sample_rate);
        mod_.Init(sample_rate);

        // set some reasonable values
        lfreq_ = 440.f;
        lfoFreq = 0.0001f;
        lfoDepth = 0.0f;
        lfoFreqTarget = lfoFreq;
        lfoDepthTarget = 0.0f;
        prevDepth = 0.0f;
        // // pitchBend = 1.0f;
        ratioIndex = 0;
        SetFrequency(lfreq_);

        car_.SetAmp(1.f);
        mod_.SetAmp(1.f);

        car_.SetWaveform(Oscillator::WAVE_SIN);
        mod_.SetWaveform(Oscillator::WAVE_SIN);

        idx_ = 0.01f;
        modulationIndexTarget = idx_;

        // // flt.Init(sample_rate);
        // // gainLine.Init(sample_rate);
        lfoDepthLine.Init(sample_rate);
        lfoFreqLine.Init(sample_rate);
        modulationIndexLine.Init(sample_rate);
        feedbackLine.Init(sample_rate);
        lfoDepthLineFinished = 1;
        lfoFreqLineFinished = 1;
        modulationIndexLineFinished = 1;
        feedbackLineFinished = 1;
        djFilterLineFinished = 1;
        djResonanceLineFinished = 1;
        feedback_ = 0.0f;
        smoothFeedback_ = 0.0f;
        prevModOutput_ = 0.0f;
        prevModOutput2_ = 0.0f;
        djFilterLine.Init(sample_rate);
        djResonanceLine.Init(sample_rate);

        modIndexEnv_.Init(sample_rate, 1);
        modIndexEnv_.SetAttackTime(0.001f, FM_ENV_ATTACK_SHAPE);
        modIndexEnv_.SetTime(ADSR_SEG_DECAY, 0.1f);
        modIndexEnv_.SetSustainLevel(1.0f);
        modIndexEnv_.SetTime(ADSR_SEG_RELEASE, 0.1f);

        feedbackEnv_.Init(sample_rate, 1);
        feedbackEnv_.SetAttackTime(0.001f, FM_ENV_ATTACK_SHAPE);
        feedbackEnv_.SetTime(ADSR_SEG_DECAY, 0.1f);
        feedbackEnv_.SetSustainLevel(1.0f);
        feedbackEnv_.SetTime(ADSR_SEG_RELEASE, 0.1f);

        envGate_ = true;

        // Initialize DJ filter
        djFilter.Init(sample_rate);
        djFilter.SetFilter(0.1f);    // Start in bypass position
        djFilter.SetResonance(0.1f); // Moderate resonance

        // Initialize DJ filter tracking
        prevDJFilterDistance = 0.1f; // Start at center position
    }

    float Process()
    {
        static constexpr float ratios[8] = {
            0.5f, // subharmonic
            1.0f, // unison
            1.5f, // perfect fifth
            2.0f, // octave
            3.0f, // octave + fifth
            4.0f, // two octaves
            5.0f, // two octaves + major third
            7.0f  // two octaves + minor seventh
        };

        // iterate LFO
        sinZ = sinZ + lfoFreq * cosZ;
        cosZ = cosZ - lfoFreq * sinZ;
        lfoDepth = lfoDepth * 0.05 + prevDepth * 0.95;
        prevDepth = lfoDepth;

        // Clamp ratioIndex to valid range
        int idx = ratioIndex;
        if (idx < 0)
            idx = 0;
        if (idx > 7)
            idx = 7;
        float ratio = ratios[idx];

        // Only update frequencies if changed
        if (lastRatio_ != ratio || lastFreq_ != freq_)
        {
            lastRatio_ = ratio;
            lastFreq_ = freq_;
            car_.SetFreq(lastFreq_);
            mod_.SetFreq(lastFreq_ * lastRatio_);
        }

        // Smooth modulation index transitions
        if (!modulationIndexLineFinished)
        {
            idx_ = modulationIndexLine.Process(&modulationIndexLineFinished);
        }
        if (!lfoDepthLineFinished)
        {
            lfoDepth = lfoDepthLine.Process(&lfoDepthLineFinished);
        }
        if (!lfoFreqLineFinished)
        {
            lfoFreq = lfoFreqLine.Process(&lfoFreqLineFinished);
        }
        // if (!djFilterLineFinished)
        // {
        //     float filterPos = djFilterLine.Process(&djFilterLineFinished);
        //     djFilter.SetFilter(filterPos);
        // }
        // if (!djResonanceLineFinished)
        // {
        //     float resonance = djResonanceLine.Process(&djResonanceLineFinished);
        //     djFilter.SetResonance(resonance);
        // }

        // Smooth feedback transitions
        if (!feedbackLineFinished)
        {
            smoothFeedback_ = feedbackLine.Process(&feedbackLineFinished);
        }

        float modEnvVal = modIndexEnv_.Process(envGate_);
        float fbEnvVal = feedbackEnv_.Process(envGate_);

        // Apply LFO to modulation index for subtle modulation depth variation, modulate both up and down
        float lfoModulation = sinZ * lfoDepth * 0.2f; // 0.2f makes it subtle
        float modulatedIdx = idx_ * (1.0f + lfoModulation) * modEnvVal;

        // DX7-style operator feedback: average last 2 samples for stability,
        // feed back into modulator's phase input. Turns sine into saw-like at high values.
        // PhaseAdd is undone after Process() to prevent permanent phase drift (pitch shift).
        float effectiveFeedback = smoothFeedback_ * fbEnvVal;
        float fbSignal = 0.0f;
        if (effectiveFeedback > 0.001f)
        {
            fbSignal = (prevModOutput_ + prevModOutput2_) * 0.5f * effectiveFeedback;
            mod_.PhaseAdd(fbSignal);
        }

        float modval = mod_.Process();

        if (fbSignal != 0.0f)
        {
            mod_.PhaseAdd(-fbSignal);
        }

        prevModOutput2_ = prevModOutput_;
        prevModOutput_ = modval;

        car_.PhaseAdd(modval * modulatedIdx);
        float fmOut = car_.Process();

        // Apply DJ filter to the final output
        return djFilter.Process(fmOut);
    }

    void SetLfoFreq(float freq)
    {
        float targetDepth = fclamp(freq / 4, 0.f, 1.f);
        if (fabsf(targetDepth - lfoDepthTarget) > 0.001f)
        {
            lfoDepthTarget = targetDepth;
            lfoDepthLine.Start(lfoDepth, lfoDepthTarget, 0.1f);
            lfoDepthLineFinished = 0;
        }
        float targetFreq = freq / 10000.0;
        if (fabsf(targetFreq - lfoFreqTarget) > 0.000001f)
        {
            lfoFreqTarget = targetFreq;
            lfoFreqLine.Start(lfoFreq, lfoFreqTarget, 0.1f);
            lfoFreqLineFinished = 0;
        }
    }

    void SetFrequency(float freq)
    {
        freq_ = fabsf(freq);
    }

    void SetRatioIndex(int idx)
    {
        // Clamp to valid range
        if (idx < 0)
            idx = 0;
        if (idx > 7)
            idx = 7;
        ratioIndex = idx;
    }

    int GetRatioIndex() const
    {
        return ratioIndex;
    }

    void SetIndex(float index)
    {
        float targetIndex = index * kIdxScalar;
        if (fabsf(targetIndex - modulationIndexTarget) <= 0.0001f)
            return;

        modulationIndexTarget = targetIndex;
        modulationIndexLine.Start(idx_, modulationIndexTarget, 0.1f);
        modulationIndexLineFinished = 0;
    }

    /** Set operator feedback amount with smooth transition
     * @param amount 0.0 = pure sine, ~0.5 = triangle-ish, ~1.0 = near-sawtooth
     */
    void SetFeedback(float amount)
    {
        float targetFeedback = fclamp(amount, 0.0f, 1.2f);
        if (fabsf(targetFeedback - feedback_) <= 0.001f)
            return;

        feedback_ = targetFeedback;
        feedbackLine.Start(smoothFeedback_, feedback_, 0.05f);
        feedbackLineFinished = 0;
    }

    float GetFeedback() const { return feedback_; }

    void TriggerEnvelopes()
    {
        envGate_ = true;
        modIndexEnv_.Retrigger(false);
        feedbackEnv_.Retrigger(false);
    }

    void ReleaseEnvelopes()
    {
        envGate_ = false;
    }

    void SetModIndexEnvAttack(float v) { modIndexEnv_.SetAttackTime(fmaxf(v, 0.001f), FM_ENV_ATTACK_SHAPE); }
    void SetModIndexEnvDecay(float v) { modIndexEnv_.SetTime(ADSR_SEG_DECAY, fmaxf(v, 0.001f)); }
    void SetModIndexEnvSustain(float v) { modIndexEnv_.SetSustainLevel(v); }
    void SetModIndexEnvRelease(float v) { modIndexEnv_.SetTime(ADSR_SEG_RELEASE, fmaxf(v, 0.002f)); }

    void SetFeedbackEnvAttack(float v) { feedbackEnv_.SetAttackTime(fmaxf(v, 0.001f), FM_ENV_ATTACK_SHAPE); }
    void SetFeedbackEnvDecay(float v) { feedbackEnv_.SetTime(ADSR_SEG_DECAY, fmaxf(v, 0.001f)); }
    void SetFeedbackEnvSustain(float v) { feedbackEnv_.SetSustainLevel(v); }
    void SetFeedbackEnvRelease(float v) { feedbackEnv_.SetTime(ADSR_SEG_RELEASE, fmaxf(v, 0.002f)); }

    float GetIndex()
    {
        return idx_ * kIdxScalarRecip;
    }

    void Reset()
    {
        car_.Reset();
        mod_.Reset();
    }

    // // Set the carrier frequency
    void SetCarrierFreq(float freq)
    {
        SetFrequency(freq);
    }

    // // Set the modulator frequency
    void SetModulatorFreq(float freq)
    {
        // modulatorFreq = freq;
        // modulator.SetFreq(modulatorFreq);
    }

    // // Set the modulation index (like reference implementation)
    // void SetModulationIndex(float index)
    // {
    //     modulationIndex = fclamp(index, 0.0f, 20.0f); // Reasonable range
    // }

    // void SetCarrierWaveform(uint8_t wf)
    // {
    //     carrier.SetWaveform(wf);
    // }

    void SetModulatorWaveform(uint8_t wf)
    {
        // modulator.SetWaveform(wf);
    }

    /** Set DJ filter position with smooth transition
     * @param position 0.0 = full lowpass, 0.5 = bypass, 1.0 = full highpass
     */
    void SetDJFilter(float position)
    {
        float targetPosition = fclamp(position, 0.0f, 1.0f);
        // djFilterLine.Start(djFilter.GetFilter(), targetPosition, 0.1f);
        djFilter.SetFilter(targetPosition);
    }

    /** Set DJ filter resonance with smooth transition
     * @param resonance 0.0 = no resonance, 1.0 = maximum resonance
     */
    void SetDJResonance(float resonance)
    {
        float targetResonance = fclamp(resonance, 0.0f, 1.0f);
        djResonanceLine.Start(djFilter.GetResonance(), targetResonance, 0.1f);
        djResonanceLineFinished = 0;
    }

    /** Get current DJ filter position */
    float GetDJFilter() const { return djFilter.GetFilter(); }

    /** Get current DJ filter resonance */
    float GetDJResonance() const { return djFilter.GetResonance(); }

    /** Set DJ filter drive for additional character */
    void SetDJDrive(float drive)
    {
        djFilter.SetDrive(drive);
    }

    // void UpdateFrequency()
    // {
    //     carrierFreq = carrierBaseFreq * carrierHarmonic;
    //     modulatorFreq = carrierFreq * modulatorRatio1;
    //     modulator.SetFreq(modulatorFreq); // Essential - this sets the modulator frequency!
    // }

    void HandleRotationSpeedUpdate(int rodIndex, float rotationSpeed)
    {
        // hw->PrintLine("Rotation Speed: %d", int(rotationSpeed * 100.f));
        // if (rodIndex == 1)
        // {
        //     SetLfoFreq(rotationSpeed);
        // }
    }

    void HandleSensorUpdate(int rodIndex, float rotationSpeed, int harmonic, uint8_t waveform, float distanceRangeNormal)
    {
        if (rodIndex == 0)
        {
            // Only update DJ filter if distance has changed significantly
            float distanceChange = fabsf(distanceRangeNormal - prevDJFilterDistance);
            if (distanceChange > djFilterThreshold)
            {
                SetDJFilter(distanceRangeNormal);
                prevDJFilterDistance = distanceRangeNormal;
            }
            // SetDJResonance(distanceRangeNormal);
        }
        if (rodIndex == 1)
        {
            SetLfoFreq(rotationSpeed);
            SetRatioIndex(harmonic);
            // Map 0-0.5 to 0-0.1, and 0.5-1 to 0.1-0.6 (nonlinear curve)
            float idx;
            if (distanceRangeNormal < 0.5f)
            {
                idx = distanceRangeNormal * 0.2f; // 0-0.5 -> 0-0.1
            }
            else
            {
                float t = (distanceRangeNormal - 0.5f) * 2.0f; // 0-0.5
                idx = 0.1f + t * 0.5f;                         // 0.5-1 -> 0.1-0.6
            }
            SetIndex(idx);
        }
        if (rodIndex == 2)
        {
            // Distance 0-1 -> feedback 0.0 to ~1.1 (pure sine to near-sawtooth)
            SetFeedback(distanceRangeNormal * 0.6f);
        }
    }

private:
    static constexpr float kIdxScalar = 0.1f;
    static constexpr float kIdxScalarRecip = 1.f / kIdxScalar;

    Oscillator mod_, car_;
    float idx_;
    float freq_, lfreq_;
    float lastFreq_ = 0.0f;
    float lastRatio_ = 0.0f;

    // Operator feedback (DX7-style: average of last 2 samples for stability)
    float feedback_ = 0.0f;
    float smoothFeedback_ = 0.0f;
    float prevModOutput_ = 0.0f;
    float prevModOutput2_ = 0.0f;
};