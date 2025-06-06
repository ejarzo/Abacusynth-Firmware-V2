/*
    The Abacusynth is a hardware synthesizer inspired by the Abacus
    It is a polyphonic synthesizer with 3 or 4 rods that each hold a spinner.
    Each rod represents an oscillator set to a harmonic of the fundamental frequency.
    So for the 3 rod version, each note has 3 oscillators.

    Each rod has a rotary encoder that is set by default to select the harmonic of the fundamental frequency.
    It can also be pressed as a button to change the waveform shape (sine, triangle, saw, square, noise).
    Holding down the button toggles between tremolo and vibrato for the spinning effect.

    The spinners' distance and rotation speed can be mapped to parameters of the synthesizer.
    By default the rotation speed maps to either vibrato or tremolo, and the distance maps
    to a low pass filter cutoff frequency.

    The front panel has a mode selector switch that can be used to select the mode of the synthesizer.
    It also has 5 pots
    The synth starts in "drone mode" where two of the pots control two note voices, and the other control
    the volume of the two voices.

    When MIDI is received, the synth switches to "MIDI mode" where the pots control the ADSR and gain
    for each incoming note.

    The software runs on the daisy seed platform and handles all sensor inputs and audio processing

    The original had no mode switch and was configured as an additive synth.
    I'm currently working on the FM synth mode.
 */

#include "daisy_seed.h"
#include "daisysp.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

#define DEBUG false

#define MAX_POLYPHONY 4

#define NUM_WAVEFORMS 5
#define NUM_LFO_TARGETS 2
#define LONG_PRESS_THRESHOLD 700
#define NUM_RODS 3

#define MIN_RANGE 10.f
#define MAX_RANGE 120.f

#include "./utils.h"
#include "./RodOscillators.h"
#include "./FmSynth.h"
#include "./RodSensors.h"
#include "./VoiceManager.h"
#include "./DistanceSensorManager.h"
#include "./KnobManager.h"

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

/* Breakbeams */
#define PIN_BREAKBEAM_IN_1 16
#define PIN_BREAKBEAM_IN_2 17
#define PIN_BREAKBEAM_IN_3 18
#define PIN_BREAKBEAM_IN_4 19

/* Pots */
#define PIN_POT_GAIN 19

#define PIN_POT_ATTACK 20
#define PIN_POT_DECAY 21
#define PIN_POT_SUSTAIN 22
#define PIN_POT_RELEASE 23

/* Distance Sensors */
#define TCA_IDX_1 0
#define TCA_IDX_2 1
#define TCA_IDX_3 4
#define TCA_IDX_4 3

/* Encoders */
#define PIN_ENC_1_A 0
#define PIN_ENC_1_B 1
#define PIN_ENC_1_BTN 2

#define PIN_ENC_2_A 3
#define PIN_ENC_2_B 4
#define PIN_ENC_2_BTN 5

#define PIN_ENC_3_A 6
#define PIN_ENC_3_B 7
#define PIN_ENC_3_BTN 8

#define PIN_ENC_4_A 25
#define PIN_ENC_4_B 26
#define PIN_ENC_4_BTN 27

#define KNOB_CHANGE_THRESH 0.03f

// Mode selector switch
#define NUM_MODES 8
#define PIN_MODE_SW 28

/* Which multiplexer input maps to which rod */
// uint8_t tcaIndexMap[NUM_RODS] = {
//     // TCA_IDX_1,
//     // TCA_IDX_2,
//     // TCA_IDX_3,
//     // TCA_IDX_4,
// };

/* Available waveforms */
uint8_t waveforms[NUM_WAVEFORMS] = {
    Oscillator::WAVE_SIN,
    Oscillator::WAVE_POLYBLEP_TRI,
    Oscillator::WAVE_POLYBLEP_SAW,
    Oscillator::WAVE_POLYBLEP_SQUARE,
    4 // Noise
};

DaisySeed hw;
MidiUartHandler midi;
MidiUartHandler::Config midi_config;

/* Test filter */
// Overdrive overdrive;

/* FM Synth */
Fm2 fm;
FMSynth fmSynth;

/* polyphonic fm synths */
FMSynth fmSynths[MAX_POLYPHONY];

/* Limiter */
Limiter limiter;

/* Filter */
Svf filt;

/* Polyphony voices */
static VoiceManager<MAX_POLYPHONY> voiceHandler;
Voice *voices = voiceHandler.GetVoices();

/* ADSR amplitude envelopes for each voice */
float amps[MAX_POLYPHONY];

/* DSP for each rod */
static RodOscillators<MAX_POLYPHONY> rodOscillators[NUM_RODS];

/* Sensor parsing for each rod */
static RodSensors rodSensors[NUM_RODS];

/* Managing the I2C multiplexer for the distance sensors */
DistanceSensorManager distanceSensorManager;

/* Gain */
AnalogControl gainPot;
float gain = 1.f;
float prevGain = 1.f;

/* Mode Switch */
AnalogControl modeSwitch;
float modeRaw = 0.f;
int modeInt = 0;
// float prevModeRaw = 0.f;

/* Knob Management */
KnobManager knobManager;
int attackKnobId, decayKnobId, sustainKnobId, releaseKnobId;

int adsrMode = 1;
int midiMode = false;

size_t currentPolyphony = MAX_POLYPHONY;

/* ============================================================================ */
void SetPolyphony(size_t newPolyphony)
{
    if (currentPolyphony == newPolyphony)
        return;

    currentPolyphony = newPolyphony;
    voiceHandler.SetCurrentPolyphony(newPolyphony);
    for (size_t j = 0; j < NUM_RODS; j++)
    {
        rodOscillators[j].SetCurrentPolyphony(newPolyphony);
    }
}

void NextSamples(float &sig)
{
    float result = 0.0;

    /* Get amplitude envelopes from voices */
    for (size_t i = 0; i < currentPolyphony; i++)
    {
        Voice *v = &voices[i];
        amps[i] = v->Process();
    }

    /* FM Test Mode */
    if (modeInt == 1)
    {
        float sig1 = rodOscillators[0].Process(amps);
        float sig2 = rodOscillators[1].Process(amps);
        float sig3 = rodOscillators[2].Process(amps);
        sig = ((sig3 * sig2) + sig1) / 2;
    }

    /* FM V2 */
    if (modeInt == 2)
    {
        // float sig1 = fm.Process();
        // float sig1 = fmSynth.Process();
        // sig = sig1;
        for (size_t i = 0; i < MAX_POLYPHONY; i++)
        {
            result += fmSynths[i].Process() * amps[i];
            sig = result * .8f;
        }
    }

    /* additive mode */
    else
    {
        /* Pass amps to each rod */
        for (size_t i = 0; i < NUM_RODS; i++)
        {

            result += rodOscillators[i].Process(amps);
            sig = result / NUM_RODS;
        }
        // result += rodOscillators[i].Process(amps);
        // result *= rodOscillators[i].Process(amps);
    }
}

int count = 0;
void AudioCallback(AudioHandle::InterleavingInputBuffer in,
                   AudioHandle::InterleavingOutputBuffer out,
                   size_t size)
{
    for (size_t i = 0; i < NUM_RODS; i++)
    {
        rodSensors[i].Process();
        float rotationSpeed = rodSensors[i].GetRotationSpeed();
        int harmonic = rodSensors[i].GetEncoderVal();
        int waveform = rodSensors[i].GetWaveformIndex();

        rodOscillators[i].SetHarmonic(harmonic);
        rodOscillators[i].SetLfoFreq(rotationSpeed);
        if (waveform > 3)
        {
            rodOscillators[i].SetNoise(true);
        }
        else
        {
            rodOscillators[i].SetOscWaveform(waveforms[waveform]);
        }

        /* TODO clean up */
        int addrIdx = i;
        float normalRange = distanceSensorManager.GetNormalizedRange(addrIdx);

        if (modeInt == 2)
        {
            for (size_t j = 0; j < currentPolyphony; j++)
            {
                fmSynths[j].HandleSensorUpdate(
                    i, rotationSpeed, harmonic, waveforms[waveform], normalRange);
            }
        }
        else
        {
            rodOscillators[i].SetRange(normalRange);
            if (rodSensors[i].GetLongPress())
            {
                rodOscillators[i].IncrementLfoTarget();
            }
        }
    }

    float sig;
    sig = 0.0f;
    for (size_t i = 0; i < size; i += 2)
    {
        NextSamples(sig);
        // sig = overdrive.Process(sig);
        filt.Process(sig);
        sig = filt.Low();
        out[i] = out[i + 1] = sig * gain;
    }

    // limiter
    limiter.ProcessBlock(out, size, 1.f);
}

void TriggerNote(int note, int velocity)
{
    /* TODO: better way of doing this? */

    /* Get voice */
    Voice *freeVoice = voiceHandler.FindFreeVoice(note);
    if (freeVoice == NULL)
        return;

    /* Set note but don't trigger */
    freeVoice->OnNoteOn(note, velocity);

    /* Update oscillators with all notes (do we need to do all?) */
    /* Would need freeVoice index */
    for (size_t i = 0; i < currentPolyphony; i++)
    {
        Voice *v = &voices[i];
        float noteFreq = mtof(v->GetNote());
        fmSynths[i].SetCarrierFreq(noteFreq);
        fmSynths[i].SetModulatorFreq(noteFreq * 2.f);
        for (size_t j = 0; j < NUM_RODS; j++)
        {
            rodOscillators[j].SetFundamentalFreq(noteFreq, i);
        }
    }
    fm.SetFrequency(mtof(note));
    // float fq = mtof(note);
    // fmSynth.SetCarrierFreq(fq);
    // fmSynth.SetModulatorFreq(fq * 2.f);

    /* Trigger ADSR */
    freeVoice->TriggerNote();
}

void HandleMidiMessage(MidiEvent m)
{
    switch (m.type)
    {
    case PitchBend:
    {
        PitchBendEvent p = m.AsPitchBend();
        float divider = p.value > 0 ? 8191.f : 8192.f;
        float semiTones = 1.f;
        float fqPerSemiTone = semiTones / 12.f;
        float percent = p.value / divider;
        float fqMultiplier = pow(2.f, percent * fqPerSemiTone);
        for (size_t j = 0; j < NUM_RODS; j++)
        {
            rodOscillators[j].SetPitchBend(fqMultiplier);
        }
        break;
    }
    case NoteOn:
    {
        /* Cancels drone when midi key is pressed */
        if (!midiMode)
        {
            voiceHandler.FreeAllVoices();
            for (size_t i = 0; i < NUM_RODS; i++)
            {
                rodOscillators[i].SetAmp(1);
            }
            midiMode = true;
            // Reset knob values when switching to MIDI mode
            knobManager.ResetAllValues();
        }

        NoteOnEvent p = m.AsNoteOn();
        if (DEBUG)
        {
            hw.PrintLine("Note ON:\t%d\t%d\t%d\r\n", p.channel, p.note, p.velocity);
            // int mode = modeRawToMode(modeRaw);
            // hw.PrintLine("Mode: %d\n", mode);
        }

        /* zero indexed */
        int channel = p.channel + 1;

        /* TODO: move to voice manager, get polyphony from voice manager */

        /* "Hack" to set ADSR based on MIDI channel */
        if (adsrMode != channel)
        {
            adsrMode = channel;
            switch (adsrMode)
            {
            case 2:
                voiceHandler.setADSR(3.f, 2.f, 0.3f, 3.f);
                SetPolyphony(MAX_POLYPHONY);
                break;
            case 3:
                voiceHandler.setADSR(0.005f, 9.f, 0.1f, 2.f);
                SetPolyphony(MAX_POLYPHONY);
                break;
            case 4:
                voiceHandler.setADSR(0.001f, 0.1f, 0.4f, 0.4f);
                SetPolyphony(1);
                break;
            case 5:
                voiceHandler.setADSR(0.003f, 0.3f, 0.1f, 0.5f);
                SetPolyphony(MAX_POLYPHONY);
                break;

            default:
                voiceHandler.setADSR(0.06f, 0.1f, 0.6f, 0.2f);
                SetPolyphony(MAX_POLYPHONY);
                break;
            }
        }

        /* Note on could have 0 velocity? */
        if (m.data[1] == 0)
            return;

        TriggerNote(p.note, p.velocity);
        break;
    }
    case NoteOff:
    {
        if (DEBUG)
        {
            hw.PrintLine("Note OFF:\t%d\t%d\t%d\r\n", m.channel, m.data[0], m.data[1]);
        }
        NoteOffEvent p = m.AsNoteOff();
        voiceHandler.OnNoteOff(p.note, p.velocity);
        break;
    }
    case ControlChange:
    {
        /* TODO: update with pitch bend */
        ControlChangeEvent p = m.AsControlChange();
        // float normal = ((float)p.value / 127.0f);

        switch (p.control_number)
        {
        /* Set ADSR */
        // case 1:
        //     voiceHandler.SetAttack(normal * 5.f + 0.002f);
        //     break;
        // case 2:
        //     voiceHandler.SetDecay(normal * 5.f + 0.05f);
        //     break;
        // case 3:
        //     voiceHandler.SetSustain(normal);
        //     break;
        // case 4:
        //     voiceHandler.SetRelease(normal * 5.f + 0.002f);
        //     break;
        /* Set Waveforms */
        // case 5:
        //     rodSensors[0].SetWaveformIndex(p.value);
        //     break;
        // case 6:
        //     rodSensors[1].SetWaveformIndex(p.value);
        //     break;
        // case 7:
        //     rodSensors[2].SetWaveformIndex(p.value);
        //     break;
        // case 8:
        //     rodSensors[3].SetWaveformIndex(p.value);
        //     break;
        // case 9:
        //     rodSensors[0].SetEncoderVal(p.value);
        //     break;
        // case 10:
        //     rodSensors[1].SetEncoderVal(p.value);
        //     break;
        // case 11:
        //     rodSensors[2].SetEncoderVal(p.value);
        //     break;
        // case 12:
        //     rodSensors[3].SetEncoderVal(p.value);
        //     break;
        default:
            break;
        }
        break;
    }
    default:
        break;
    }
}

/* =============================================================================== */

void InitializeKnobManager()
{
    // Register MIDI mode callbacks (ADSR)
    attackKnobId = knobManager.RegisterKnob([](float value, float delta)
                                            {
        if (midiMode) {
            voiceHandler.SetAttack((value - 0.1f) * 5.f);
        } else {
            // Drone mode - control note 1 frequency
            for (size_t i = 0; i < NUM_RODS; i++) {
                rodOscillators[i].SetFundamentalFreq(potToFreq(value, 0, delta), 0);
            }
        } });

    decayKnobId = knobManager.RegisterKnob([](float value, float delta)
                                           {
        if (midiMode) {
            voiceHandler.SetDecay(value * 5.f);
        } else {
            // Drone mode - control note 2 frequency
            for (size_t i = 0; i < NUM_RODS; i++) {
                rodOscillators[i].SetFundamentalFreq(potToFreq(value, 1, delta), 1);
            }
        } });

    sustainKnobId = knobManager.RegisterKnob([](float value, float delta)
                                             {
        if (midiMode) {
            voiceHandler.SetSustain(value);
        } else {
            // Drone mode - control note 1 amplitude
            for (size_t i = 0; i < NUM_RODS; i++) {
                rodOscillators[i].SetAmp(value, 0);
            }
        } });

    releaseKnobId = knobManager.RegisterKnob([](float value, float delta)
                                             {
        if (midiMode) {
            voiceHandler.SetRelease(value * 5.f);
        } else {
            // Drone mode - control note 2 amplitude
            for (size_t i = 0; i < NUM_RODS; i++) {
                rodOscillators[i].SetAmp(value, 1);
            }
        } });
}

int main(void)
{
    float sample_rate;
    int count = 0;
    int count2 = 0;

    hw.Init();

    hw.SetAudioBlockSize(4);

    /* Serial log */
    if (DEBUG)
    {
        hw.StartLog();
    }

    System::Delay(500);
    if (DEBUG)
    {
        hw.PrintLine("HELLO");
    }

    sample_rate = hw.AudioSampleRate();

    /* FM Synth */
    fm.Init(sample_rate);
    fm.SetRatio(1.f);

    // fmSynth.Init(sample_rate, &hw);

    /* Limiter */
    limiter.Init();

    // overdrive.Init();

    /* Polyphony Voices */
    voiceHandler.Init(sample_rate);

    for (size_t i = 0; i < MAX_POLYPHONY; i++)
    {
        fmSynths[i].Init(sample_rate, &hw);
    }

    /* Distance sensors */
    distanceSensorManager.Init(&hw);

    /* Init Rod Oscillators */
    for (size_t i = 0; i < NUM_RODS; i++)
    {
        rodOscillators[i].Init(sample_rate);
    }

    /* Rod Sensors */
    rodSensors[0].Init(1, hw.GetPin(PIN_BREAKBEAM_IN_1), hw.GetPin(PIN_ENC_1_A), hw.GetPin(PIN_ENC_1_B), hw.GetPin(PIN_ENC_1_BTN));
    rodSensors[1].Init(2, hw.GetPin(PIN_BREAKBEAM_IN_2), hw.GetPin(PIN_ENC_2_A), hw.GetPin(PIN_ENC_2_B), hw.GetPin(PIN_ENC_2_BTN));
    rodSensors[2].Init(3, hw.GetPin(PIN_BREAKBEAM_IN_3), hw.GetPin(PIN_ENC_3_A), hw.GetPin(PIN_ENC_3_B), hw.GetPin(PIN_ENC_3_BTN));
    // rodSensors[3].Init(4, hw.GetPin(PIN_BREAKBEAM_IN_4), hw.GetPin(PIN_ENC_4_A), hw.GetPin(PIN_ENC_4_B), hw.GetPin(PIN_ENC_4_BTN));

    filt.Init(sample_rate);
    filt.SetFreq(15000);

    /* ADC Setup */
    const int numAdcChannels = 6;
    AdcChannelConfig adcConfig[numAdcChannels];

    adcConfig[0].InitSingle(hw.GetPin(PIN_POT_GAIN));

    adcConfig[1].InitSingle(hw.GetPin(PIN_POT_ATTACK));
    adcConfig[2].InitSingle(hw.GetPin(PIN_POT_DECAY));
    adcConfig[3].InitSingle(hw.GetPin(PIN_POT_SUSTAIN));
    adcConfig[4].InitSingle(hw.GetPin(PIN_POT_RELEASE));

    adcConfig[5].InitSingle(hw.GetPin(PIN_MODE_SW));

    hw.adc.Init(adcConfig, numAdcChannels);

    hw.adc.Start();

    System::Delay(500);

    /* Initialize Knob Manager */
    InitializeKnobManager();

    /* MIDI */
    midi.Init(midi_config);

    System::Delay(500);
    /* Start */
    hw.StartAudio(AudioCallback);

    System::Delay(500);
    midi.StartReceive();

    if (!midiMode)
    {
        // start drone mode
        System::Delay(1500);
        TriggerNote(40, 124);
        TriggerNote(57, 124);
    }

    for (;;)
    {
        /* MIDI */
        midi.Listen();
        if (midi.HasEvents())
        {
            HandleMidiMessage(midi.PopEvent());
        }

        // Set the onboard LED
        // hw.SetLed(rodSensors[0].GetPulse());

        /* Distance Sensors are slow */
        if (count > 4000)
        {
            for (size_t i = 0; i < NUM_RODS; i++)
            {
                float rotationSpeed = rodSensors[i].GetRotationSpeed();
                // float rotationSpeed = 0.f;
                // hw.PrintLine("Rotation Speed: %d", int(rotationSpeed * 100.f));
                for (size_t j = 0; j < currentPolyphony; j++)
                {
                    fmSynths[j].HandleRotationSpeedUpdate(i, rotationSpeed);
                }
            }

            distanceSensorManager.UpdateRanges();
            // if (DEBUG)
            // {
            //     for (size_t i = 0; i < 4; i++)
            //     {
            //         float range = distanceSensorManager.GetNormalizedRange(i);
            //         hw.PrintLine("%d", int(range * 100.f));
            //     }
            // }
            count = 0;
        }
        count++;

        if (count2 > 32)
        {
            // if (abs(gain - prevGain) > KNOB_CHANGE_THRESH)
            // {
            /* TODO change to AnalogControl? */
            gain = 1.f - hw.adc.GetFloat(0) - 0.09;
            if (gain < 0.02f)
                gain = 0.0f;
            // }

            /* Mode Selector pot */
            modeRaw = hw.adc.GetFloat(5);
            int newModeInt = modeRawToMode(modeRaw, modeInt);
            if (newModeInt != modeInt)
            {
                if (DEBUG)
                {
                    hw.PrintLine("Setting Mode: %d\n", newModeInt);
                }
                modeInt = newModeInt;
            }

            /* ADSR KNOBS - using KnobManager */
            float knobValues[4] = {
                hw.adc.GetFloat(1), // Attack/Note1 Freq
                hw.adc.GetFloat(2), // Decay/Note2 Freq
                hw.adc.GetFloat(3), // Sustain/Note1 Amp
                hw.adc.GetFloat(4)  // Release/Note2 Amp
            };

            knobManager.UpdateAllKnobs(knobValues, 4);
            count2 = 0;
        }
        count2++;

        // if (abs(k1 - k1Prev) > KNOB_CHANGE_THRESH)
        // {
        //     if (midiMode)
        //     {
        //         voiceHandler.SetAttack((k1 - 0.1f) * 5.f);
        //     }
        //     else
        //     {
        //         int note = int(k1 * 80 + 20);
        //         note = constrain(note, 10, 100);
        //         float freq = mtof(note);
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetFundamentalFreq(freq, 0);
        //         }
        //     }
        //     k1Prev = k1;
        // }

        // if (abs(k2 - k2Prev) > KNOB_CHANGE_THRESH)
        // {
        //     if (midiMode)
        //     {
        //         voiceHandler.SetDecay(k2 * 5.f);
        //     }
        //     else
        //     {
        //         int note = int(k1 * 80 + 20);
        //         note = constrain(note, 10, 100);
        //         float freq = mtof(note);
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetFundamentalFreq(freq, 1);
        //         }
        //     }
        //     k2Prev = k2;
        // }

        // if (abs(k3 - k3Prev) > KNOB_CHANGE_THRESH)
        // {
        //     if (midiMode)
        //     {
        //         voiceHandler.SetSustain(k3);
        //     }
        //     else
        //     {
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetAmp(k3, 0);
        //         }
        //     }
        //     k3Prev = k3;
        // }

        // if (abs(k4 - k4Prev) > KNOB_CHANGE_THRESH)
        // {
        //     if (midiMode)
        //     {
        //         voiceHandler.SetRelease(k4 * 5.f);
        //     }
        //     else
        //     {
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetAmp(k4, 1);
        //         }
        //     }
        //     k4Prev = k4;
        // }

        // if (midiMode)
        // {
        //     float newAttackVal = hw.adc.GetFloat(1);
        //     if (abs(newAttackVal - attackPotVal) > 0.03f)
        //     {
        //         // newAttackVal = sqrt(newAttackVal - .1f);
        //         newAttackVal = newAttackVal - 0.1f;
        //         attackPotVal = newAttackVal;
        //         voiceHandler.SetAttack(newAttackVal * 5.f);
        //     }

        //     float newDecayVal = hw.adc.GetFloat(2);
        //     if (abs(newDecayVal - decayPotVal) > 0.03f)
        //     {
        //         decayPotVal = newDecayVal;
        //         voiceHandler.SetDecay(newDecayVal * 5.f);
        //     }

        //     float newSustainVal = hw.adc.GetFloat(3);
        //     if (abs(newSustainVal - sustainPotVal) > 0.03f)
        //     {
        //         sustainPotVal = newSustainVal;
        //         voiceHandler.SetSustain(newSustainVal);
        //     }

        //     float newReleaseVal = hw.adc.GetFloat(4);
        //     if (abs(newReleaseVal - releasePotVal) > 0.03f)
        //     {
        //         releasePotVal = newReleaseVal;
        //         voiceHandler.SetRelease(newReleaseVal * 5.f);
        //     }
        // }
        // else
        // {
        //     float newAttackVal = hw.adc.GetFloat(1);
        //     if (abs(newAttackVal - attackPotVal) > 0.03f)
        //     {
        //         float freq = mtof(int(newAttackVal * 80 + 20));
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetFundamentalFreq(freq, 0);
        //         }
        //     }
        //     float newDecayVal = hw.adc.GetFloat(2);
        //     if (abs(newDecayVal - sustainPotVal) > 0.03f)
        //     {
        //         float freq = mtof(int(newDecayVal * 80 + 20));
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetFundamentalFreq(freq, 1);
        //         }
        //     }
        //     float newSustainVal = hw.adc.GetFloat(3);
        //     if (abs(newSustainVal - sustainPotVal) > 0.03f)
        //     {
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetAmp(newSustainVal, 0);
        //         }
        //     }
        //     float newReleaseVal = hw.adc.GetFloat(4);
        //     if (abs(newReleaseVal - sustainPotVal) > 0.03f)
        //     {
        //         for (size_t i = 0; i < NUM_RODS; i++)
        //         {
        //             rodOscillators[i].SetAmp(newReleaseVal, 1);
        //         }
        //     }
        // }
    }
}