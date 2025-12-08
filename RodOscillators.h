// #include "daisy_seed.h"
#include "daisysp.h"
#include <math.h>

using namespace daisy;
using namespace daisysp;

template <size_t max_polyphony>
class RodOscillators
{
private:
    Oscillator oscillators[max_polyphony];
    WhiteNoise noiseOscs[max_polyphony];

    /* Fundamental frequencies for each voice */
    float oscFreqs[max_polyphony];
    /* Real frequencies after multiplied by harmonic */
    float realFreqs[max_polyphony];
    /* Depth of vibrato for each voice */
    float vibratoDepths[max_polyphony];

    Svf flt;
    Svf noiseFlt; // Additional filter for noise mode
    Line gainLine;
    Line lfoDepthLine;
    Line lfoFreqLine;
    Line filterCutoffLine;

    float lfoFreq;
    float lfoDepth;
    float prevDepth;

    size_t currentPolyphony;

    uint8_t waveform;
    uint8_t lfoTarget;
    uint8_t harmonicMultiplier;

    float filterCutoff;
    float prevFilterCutoff;

    float pitchBend;
    float vibratoDepth;
    float detune; // Detune amount in cents (from held encoder value, 100 cents = 1 semitone)
    float gain;
    uint8_t gainLineFinished;
    uint8_t lfoDepthLineFinished;
    uint8_t lfoFreqLineFinished;
    uint8_t filterCutoffLineFinished;

    bool isNoise = false;

    /*
      Efficient LFO
      https://www.earlevel.com/main/2003/03/02/the-digital-state-variable-filter/
    */
    float sinZ = 0.0;
    float cosZ = 1.0;

    void UpdateOscFreqs()
    {
        for (size_t i = 0; i < currentPolyphony; i++)
        {
            float fq = oscFreqs[i] * harmonicMultiplier;
            realFreqs[i] = fq;
            /* Vibrato depth is based on frequency */
            vibratoDepths[i] = fq * 0.015f;
            oscillators[i].SetFreq(fq);
            if (isNoise)
            {
                noiseFlt.SetFreq(fq);
            }
        }
    }

public:
    RodOscillators() {};
    ~RodOscillators() {};

    void Init(float sample_rate)
    {
        detune = 0.0f; // Initialize detune to zero
        for (size_t i = 0; i < max_polyphony; i++)
        {
            oscFreqs[i] = 0.0f;
            realFreqs[i] = 0.0f;
            oscillators[i].Init(sample_rate);
            oscillators[i].SetAmp(1.0f);

            noiseOscs[i].Init();
            noiseOscs[i].SetAmp(0.2f);
        }

        flt.Init(sample_rate);
        noiseFlt.Init(sample_rate);
        gainLine.Init(sample_rate);
        lfoDepthLine.Init(sample_rate);
        lfoFreqLine.Init(sample_rate);
        filterCutoffLine.Init(sample_rate);

        currentPolyphony = max_polyphony;

        gain = 1.0f;
        lfoFreq = 0.0f;
        lfoDepth = 0.0f;
        prevDepth = 0.0f;
        pitchBend = 1.0f;

        filterCutoff = 15000;
        prevFilterCutoff = 15000;

        harmonicMultiplier = 1;

        flt.SetFreq(filterCutoff);
        flt.SetRes(0.2f);

        noiseFlt.SetFreq(440); // Default freq
        noiseFlt.SetRes(0.8f); // High resonance for noise filter

        SetLfoTarget(1);
    }

    void Loop()
    {
        // Filter cutoff smoothing is now handled by Line object in Process()
        // This function can be used for other periodic updates if needed
    }

    void SetCurrentPolyphony(size_t numVoices)
    {
        currentPolyphony = numVoices;
    }

    float Process(float amps[max_polyphony])
    {
        // flt.SetFreq(filterCutoff);
        // filterCutoff = filterCutoff * 0.08 + prevFilterCutoff * 0.92;
        // flt.SetFreq(filterCutoff);
        // prevFilterCutoff = filterCutoff;

        // iterate LFO
        sinZ = sinZ + lfoFreq * cosZ;
        cosZ = cosZ - lfoFreq * sinZ;

        // Slide LFO Depth
        lfoDepth = lfoDepth * 0.05 + prevDepth * 0.95;
        prevDepth = lfoDepth;

        if (!gainLineFinished)
        {
            gain = gainLine.Process(&gainLineFinished);
        }
        if (!lfoDepthLineFinished)
        {
            lfoDepth = lfoDepthLine.Process(&lfoDepthLineFinished);
        }
        if (!lfoFreqLineFinished)
        {
            lfoFreq = lfoFreqLine.Process(&lfoFreqLineFinished);
        }
        if (!filterCutoffLineFinished)
        {
            filterCutoff = filterCutoffLine.Process(&filterCutoffLineFinished);
            flt.SetFreq(filterCutoff);
        }

        float sum = 0.0f;

        for (size_t i = 0; i < currentPolyphony; i++)
        {
            if (isNoise)
            {
                float noiseOut = noiseOscs[i].Process() * amps[i];
                noiseFlt.Process(noiseOut);
                sum += noiseFlt.Band(); // Use bandpass output for resonant noise
                continue;
            }

            float fq = realFreqs[i];
            if (pitchBend != 1.f)
            {
                /* TODO: Pitch bend affects the harmonics differently */
                fq *= pitchBend;
            }

            // Apply detune (in cents: 100 cents = 1 semitone)
            if (detune != 0.0f)
            {
                fq *= powf(2.0f, detune / 1200.0f);
            }

            /* Vibrato */
            if (lfoTarget == 0)
            {
                float vibrato = lfoDepth * vibratoDepths[i] * sinZ;
                fq += vibrato;
                oscillators[i].SetFreq(fq + vibrato);
            }
            else if (pitchBend != 1.f || detune != 0.0f)
            {
                oscillators[i].SetFreq(fq);
            }
            sum += oscillators[i].Process() * amps[i];
        }

        float sig = sum;

        /* Tremolo */
        if (lfoTarget == 1)
        {
            float modSig = sinZ * 0.5F + 1.0F;
            sig = sig * (1 - lfoDepth) + (sig * modSig) * lfoDepth;
        }

        float sigOut = sig;

        /* Only filter saw and square */
        if (isSaw(waveform) || isSquare(waveform))
        {
            flt.Process(sigOut);
            sigOut = flt.Low();
        }

        return sigOut * gain;
    }

    void SetLfoTarget(int target)
    {
        lfoTarget = target;
        if (lfoTarget == 0)
        {
            return;
        }

        /* Reset freq when switching away from vibrato */
        for (size_t i = 0; i < currentPolyphony; i++)
        {
            float fq = realFreqs[i];
            if (pitchBend != 1.f)
            {
                fq *= pitchBend;
            }
            oscillators[i].SetFreq(fq);
        }
    }

    void SetPitchBend(float fq)
    {
        pitchBend = fq;
    }

    void SetDetune(float cents)
    {
        detune = cents;
    }

    void IncrementLfoTarget()
    {
        lfoTarget++;
        lfoTarget = (lfoTarget % NUM_LFO_TARGETS + NUM_LFO_TARGETS) % NUM_LFO_TARGETS;
        SetLfoTarget(lfoTarget);
    }

    void SetHarmonic(int harmonic)
    {
        if (harmonic == int(harmonicMultiplier))
            return;

        harmonicMultiplier = float(constrain(harmonic, 1, 10));
        UpdateOscFreqs();
    }

    void SetNoise(bool noise)
    {
        isNoise = noise;
    }

    void SetOscWaveform(uint8_t wf)
    {
        isNoise = false;
        if (waveform == wf)
            return;

        waveform = wf;
        for (size_t i = 0; i < max_polyphony; i++)
        {
            oscillators[i].SetWaveform(waveform);

            // adjust volumes
            if (isSaw(waveform))
            {
                oscillators[i].SetAmp(0.7F);
            }

            if (isSquare(waveform))
            {
                oscillators[i].SetAmp(0.8F);
            }
        }
    }

    void SetFundamentalFreq(float freq, int target)
    {
        oscFreqs[target] = freq;
        UpdateOscFreqs();
    }

    void SetLfoFreq(float freq)
    {
        // lfoFreq = freq / 10000.0;

        /* Auto set depth based on freq */
        // SetLfoDepth(fclamp(freq / 4, 0.f, 1.f));

        // lfoDepth = fclamp(freq / 4, 0.f, 1.f);
        float targetDepth = fclamp(freq / 4, 0.f, 1.f);
        lfoDepthLine.Start(lfoDepth, targetDepth, 0.1f);
        float targetFreq = freq / 10000.0;
        lfoFreqLine.Start(lfoFreq, targetFreq, 0.1f);
    }

    // void SetLfoDepth(float depth)
    // {
    //     lfoDepth = depth * 0.05 + prevDepth * 0.95;
    //     prevDepth = lfoDepth;
    //     // vibratoDepth = lfoDepth * (realFreq * 0.05);
    // }

    void SetFilterCutoff(float freq)
    {
        // Start smooth transition to new frequency over 0.1 seconds
        filterCutoffLine.Start(filterCutoff, freq, 0.1f);
    }

    /* range from 0-1 */
    void SetRange(float range)
    {
        float freq = mtof(range * 80.f + 50);
        // float freq = rangeToFilterFreq(range);
        SetFilterCutoff(freq);

        /* Filter sawtooth and square waves */
        if (isSaw(waveform) || isSquare(waveform))
        {
            SetGain(1);
        }

        /* Set gain for sine and triangle */
        else
        {
            // SetFilterCutoff(15000);
            SetGain(range);
        }

        if (range < 0.05)
        {
            SetGain(0);
        }
    }

    void SetAmp(float amp)
    {
        for (size_t i = 0; i < max_polyphony; i++)
        {
            oscillators[i].SetAmp(amp);
        }
    }
    void SetAmp(float amp, int target)
    {
        oscillators[target].SetAmp(amp);
    }
    void SetGain(float targetGain) { gainLine.Start(gain, fclamp(targetGain, 0, 1), 0.2); }
};
