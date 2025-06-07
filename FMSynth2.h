#include "daisy_seed.h"
#include "daisysp.h"
#include <math.h>

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

class FMSynth2
{
public:
    DaisySeed *hw;

    Line gainLine;
    Line lfoDepthLine;
    Line lfoFreqLine;

    float lfoFreq;
    float lfoDepth;
    float prevDepth;
    uint8_t lfoDepthLineFinished;
    uint8_t lfoFreqLineFinished;

    /*
        Efficient LFO
        https://www.earlevel.com/main/2003/03/02/the-digital-state-variable-filter/
    */
    float sinZ = 0.0;
    float cosZ = 1.0;

    int lfoTarget = 1;

    FMSynth2() {}
    ~FMSynth2() {}

    void Init(float sample_rate, DaisySeed *_hw)
    {
        // HW for debugging
        hw = _hw;

        // Initialize both oscillators
        carrier.Init(sample_rate);
        modulator.Init(sample_rate);

        // flt.Init(sample_rate);
        // gainLine.Init(sample_rate);
        lfoDepthLine.Init(sample_rate);
        lfoFreqLine.Init(sample_rate);

        // currentPolyphony = max_polyphony;

        // gain = 1.0f;
        lfoFreq = 0.0f;
        lfoDepth = 0.0f;
        prevDepth = 0.0f;
        // pitchBend = 1.0f;

        // Set both oscillators to sine wave
        carrier.SetWaveform(Oscillator::WAVE_SIN);
        modulator.SetWaveform(Oscillator::WAVE_SIN);

        // Set initial frequencies
        carrierBaseFreq = 220.0f; // A3 note
        carrierFreq = carrierBaseFreq * carrierHarmonic;
        modulatorFreq = 440.0f;   // A4 note, can be set to any value for different effects
        modulationIndex = 500.0f; // Initial modulation index, adjust for more/less FM effect
        carrierHarmonic = 1;
        modulatorRatio1 = 2;
        modulatorRatio2 = 3;

        // Apply initial settings
        carrier.SetFreq(carrierFreq);
        modulator.SetFreq(carrierFreq * modulatorRatio1);
    }

    float Process()
    {
        // iterate LFO
        sinZ = sinZ + lfoFreq * cosZ;
        cosZ = cosZ - lfoFreq * sinZ;

        if (!lfoDepthLineFinished)
        {
            lfoDepth = lfoDepthLine.Process(&lfoDepthLineFinished);
        }
        if (!lfoFreqLineFinished)
        {
            lfoFreq = lfoFreqLine.Process(&lfoFreqLineFinished);
        }

        // if (true)
        // {
        //     float vibrato = lfoDepth * sinZ;
        //     // fq += vibrato;
        //     modulator.SetFreq(modulatorFreq + vibrato);
        // }

        // Calculate the modulator's output
        float modSignal = modulator.Process() * modulationIndex;
        float sig = modSignal;

        /* Tremolo */
        if (lfoTarget == 1)
        {
            float modSig = sinZ * 0.5F + 1.0F;
            sig = sig * (1 - lfoDepth) + (sig * modSig) * lfoDepth;
        }

        // Apply the modulation to the carrier frequency
        carrier.SetFreq((carrierFreq) + sig);

        // Return the carrier's output
        return carrier.Process();
    }

    void SetLfoFreq(float freq)
    {
        float targetDepth = fclamp(freq / 4, 0.f, 1.f);
        lfoDepthLine.Start(lfoDepth, targetDepth, 0.1f);
        float targetFreq = freq / 10000.0;
        lfoFreqLine.Start(lfoFreq, targetFreq, 0.1f);
    }

    // Set the carrier frequency
    void SetCarrierFreq(float freq)
    {
        carrierBaseFreq = freq;
        UpdateFrequency();
    }

    // Set the modulator frequency
    void SetModulatorFreq(float freq)
    {
        // modulatorFreq = freq;
        // modulator.SetFreq(modulatorFreq);
    }

    // Set the modulation index
    void SetModulationIndex(float index)
    {
        modulationIndex = index;
    }

    void SetCarrierWaveform(uint8_t wf)
    {
        carrier.SetWaveform(wf);
    }

    void SetModulatorWaveform(uint8_t wf)
    {
        modulator.SetWaveform(wf);
    }

    void UpdateFrequency()
    {
        carrierFreq = carrierBaseFreq * carrierHarmonic;
        modulatorFreq = carrierFreq * modulatorRatio1;
        modulator.SetFreq(modulatorFreq);
    }

    void HandleRotationSpeedUpdate(int rodIndex, float rotationSpeed)
    {
        hw->PrintLine("Rotation Speed: %d", int(rotationSpeed * 100.f));
        if (rodIndex == 1)
        {
            SetLfoFreq(rotationSpeed);
        }
    }

    void HandleSensorUpdate(int rodIndex, float rotationSpeed, int harmonic, uint8_t waveform, float distanceRangeNormal)
    {
        if (rodIndex == 0)
        {
            // SetCarrierWaveform(waveform);
            if (harmonic != carrierHarmonic)
            {
                carrierHarmonic = harmonic;
                UpdateFrequency();
            }
            // SetLfoFreq(rotationSpeed);
        }
        if (rodIndex == 1)
        {
            // float fq = mtof(voices[j].GetNote());
            // rodOscillators[i].SetFundamentalFreq(fq, j);
            // SetLfoFreq(rotationSpeed);
            if (harmonic != modulatorRatio1)
            {
                modulatorRatio1 = harmonic;
                modulatorFreq = carrierFreq * modulatorRatio1;
                modulator.SetFreq(modulatorFreq);
            }
            SetModulatorWaveform(waveform);
            SetModulationIndex(distanceRangeNormal * 4000.f);
            // SetModulatorFreq(440.f + rotationSpeed * 100.f);
            SetModulatorFreq(harmonic * carrierFreq);
        }
    }

private:
    Oscillator carrier, modulator;
    float carrierBaseFreq, carrierFreq, modulatorFreq, modulationIndex;
    int carrierHarmonic, modulatorRatio1, modulatorRatio2;
};