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

// Include utils.h first since RodOscillators.h needs functions from it
#include "./utils.h"
#include "./RodOscillators.h"
#include "./FMSynth.h"
#include "./FMSynth2.h"
#include "./VoiceManager.h"
#include "./Logger.h"
#include "./MidiManager.h"
#include "./HardwareManager.h"

// #include "./TTS.h" // text to speech for debugging

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

/* Distance Sensors (used elsewhere, not in HardwareManager) */
#define TCA_IDX_1 0
#define TCA_IDX_2 1
#define TCA_IDX_3 4
#define TCA_IDX_4 3

#define KNOB_CHANGE_THRESH 0.03f

// Note: Pin definitions are now in HardwareManager.h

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

/* MIDI and Drone Mode Manager */
MidiManager midiManager;

// SAMTTS tts;

/* Test filter */
// Overdrive overdrive;

/* FM Synth */
// Fm2 fm;
FMSynth fmSynth;

/* polyphonic fm synths */
FMSynth fmSynths[MAX_POLYPHONY];

/* polyphonic fm synths v2 */
// FMSynth2 fmSynths2[MAX_POLYPHONY];

/* Amplitude controls for FM synths in drone mode */
float fmAmp[2] = {1.0f, 1.0f};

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

/* Hardware Manager */
HardwareManager hardwareManager;

/* Gain */
AnalogControl gainPot;
float gain = 1.f;
float prevGain = 1.f;

/* Knob IDs for callbacks */
int gainKnobId, attackKnobId, decayKnobId, sustainKnobId, releaseKnobId;

int adsrMode = 1;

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

    /* FM V2 */
    int modeInt = hardwareManager.GetMode();
    if (modeInt == 2)
    {
        // float sig1 = fm.Process();
        // float sig1 = fmSynth.Process();
        // sig = sig1;
        for (size_t i = 0; i < MAX_POLYPHONY; i++)
        {
            float fmSignal = fmSynths[i].Process() * amps[i];
            // Apply amplitude controls for drone mode
            if (!midiManager.IsMidiMode() && i < 2)
            {
                fmSignal *= fmAmp[i];
            }
            result += fmSignal;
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
    }

    // debugging TTS
    // if (tts.IsSpeaking())
    // {
    //     sig += tts.Process();
    //     // return;
    // }
}

/* =============================================================================== */
/* SENSOR PROCESSING - Runs in main loop, not audio callback */

void ProcessSensors()
{
    // Get current hardware state
    const HardwareState &hwState = hardwareManager.GetState();
    int modeInt = hwState.mode;

    for (size_t i = 0; i < NUM_RODS; i++)
    {
        const RodState &rodState = hwState.rods[i];

        // Encoder value and encoder button state are now handled via callbacks in HardwareManager
        // Only update continuous values here
        rodOscillators[i].SetLfoFreq(rodState.rotationSpeed);

        if (modeInt == 2)
        {
            for (size_t j = 0; j < currentPolyphony; j++)
            {
                fmSynths[j].HandleSensorUpdate(
                    i, rodState.rotationSpeed, rodState.encoderValue,
                    waveforms[rodState.encoderButtonState], rodState.normalizedRange);
            }
        }
        else
        {
            rodOscillators[i].SetRange(rodState.normalizedRange);
            // Long press is now handled via callback in HardwareManager
        }
    }
}

/* =============================================================================== */
/* AUDIO CALLBACK - Keep this lean for performance */

void AudioCallback(AudioHandle::InterleavingInputBuffer in,
                   AudioHandle::InterleavingOutputBuffer out,
                   size_t size)
{
    ProcessSensors();

    float sig;
    sig = 0.0f;
    for (size_t i = 0; i < size; i += 2)
    {
        NextSamples(sig);
        // sig = overdrive.Process(sig);
        // filt.Process(sig);
        // sig = filt.Low();
        out[i] = out[i + 1] = sig * gain * 0.3f;
    }

    // limiter
    // limiter.ProcessBlock(out, size, 0.3f);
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
    // fm.SetFrequency(mtof(note));
    // float fq = mtof(note);
    // fmSynth.SetCarrierFreq(fq);
    // fmSynth.SetModulatorFreq(fq * 2.f);

    /* Trigger ADSR */
    freeVoice->TriggerNote();
}

/* =============================================================================== */
/* MIDI Event Handlers - Called by MidiManager */

void HandleMidiNoteOn(int note, int velocity, int channel)
{
    LOG_F("Note ON: Ch:%d Note:%d Vel:%d", channel - 1, note, velocity);

    /* "Hack" to set ADSR based on MIDI channel */
    // if (adsrMode != channel)
    // {
    //     adsrMode = channel;
    //     switch (adsrMode)
    //     {
    //     case 2:
    //         voiceHandler.setADSR(3.f, 2.f, 0.3f, 3.f);
    //         SetPolyphony(MAX_POLYPHONY);
    //         break;
    //     case 3:
    //         voiceHandler.setADSR(0.005f, 9.f, 0.1f, 2.f);
    //         SetPolyphony(MAX_POLYPHONY);
    //         break;
    //     case 4:
    //         voiceHandler.setADSR(0.001f, 0.1f, 0.4f, 0.4f);
    //         SetPolyphony(1);
    //         break;
    //     case 5:
    //         voiceHandler.setADSR(0.003f, 0.3f, 0.1f, 0.5f);
    //         SetPolyphony(MAX_POLYPHONY);
    //         break;

    //     default:
    //         voiceHandler.setADSR(0.06f, 0.1f, 0.6f, 0.2f);
    //         SetPolyphony(MAX_POLYPHONY);
    //         break;
    //     }
    // }

    TriggerNote(note, velocity);
}

void HandleMidiNoteOff(int note, int velocity)
{
    LOG_F("Note OFF: Note:%d Vel:%d", note, velocity);
    voiceHandler.OnNoteOff(note, velocity);
}

void HandleMidiPitchBend(float multiplier)
{
    for (size_t j = 0; j < NUM_RODS; j++)
    {
        rodOscillators[j].SetPitchBend(multiplier);
    }
}

void HandleMidiControlChange(int control_number, int value)
{
    /* TODO: update with pitch bend */
    // float normal = ((float)value / 127.0f);

    switch (control_number)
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
    //     rodSensors[0].SetWaveformIndex(value);
    //     break;
    // case 6:
    //     rodSensors[1].SetWaveformIndex(value);
    //     break;
    // case 7:
    //     rodSensors[2].SetWaveformIndex(value);
    //     break;
    // case 8:
    //     rodSensors[3].SetWaveformIndex(value);
    //     break;
    // case 9:
    //     rodSensors[0].SetEncoderVal(value);
    //     break;
    // case 10:
    //     rodSensors[1].SetEncoderVal(value);
    //     break;
    // case 11:
    //     rodSensors[2].SetEncoderVal(value);
    //     break;
    // case 12:
    //     rodSensors[3].SetEncoderVal(value);
    //     break;
    default:
        break;
    }
}

void HandleModeChange(bool isMidiMode)
{
    if (isMidiMode)
    {
        /* Cancels drone when midi key is pressed */
        voiceHandler.FreeAllVoices();
        for (size_t i = 0; i < NUM_RODS; i++)
        {
            rodOscillators[i].SetAmp(1);
        }
        // Reset knob values when switching to MIDI mode
        hardwareManager.GetKnobManager()->ResetAllValues();
    }
}

/* =============================================================================== */

void InitializeKnobManager()
{
    // Register gain knob (always active)
    gainKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                              {
        // Invert the knob and apply offset like the original code
        float newGain = 1.f - value - 0.09f;
        if (newGain < 0.02f)
            newGain = 0.0f;
        gain = newGain;
        LOG_F("Gain: %.2f", gain); });

    // Register MIDI mode callbacks (ADSR)
    attackKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                                {
        int modeInt = hardwareManager.GetMode();
        if (midiManager.IsMidiMode()) {
            voiceHandler.SetAttack((value - 0.1f) * 5.f);
        } else if (modeInt == 2) {
            // FM V2 mode - control carrier frequency for voice 0
            float freq = potToFreq(value, 0, delta);
            fmSynths[0].SetCarrierFreq(freq);
        } else {
            // Drone mode - control note 1 frequency
            for (size_t i = 0; i < NUM_RODS; i++) {
                rodOscillators[i].SetFundamentalFreq(potToFreq(value, 0, delta), 0);
            }
        } });

    decayKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                               {
        int modeInt = hardwareManager.GetMode();
        if (midiManager.IsMidiMode()) {
            voiceHandler.SetDecay(value * 5.f);
        } else if (modeInt == 2) {
            // FM V2 mode - control carrier frequency for voice 1
            float freq = potToFreq(value, 1, delta);
            if (currentPolyphony > 1) {
                fmSynths[1].SetCarrierFreq(freq);
            }
        } else {
            // Drone mode - control note 2 frequency
            for (size_t i = 0; i < NUM_RODS; i++) {
                rodOscillators[i].SetFundamentalFreq(potToFreq(value, 1, delta), 1);
            }
        } });

    sustainKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                                 {
        int modeInt = hardwareManager.GetMode();
        if (midiManager.IsMidiMode()) {
            voiceHandler.SetSustain(value);
        } else if (modeInt == 2) {
            // FM V2 mode - control amplitude for voice 0
            fmAmp[0] = value;
        } else {
            // Drone mode - control note 1 amplitude
            for (size_t i = 0; i < NUM_RODS; i++) {
                rodOscillators[i].SetAmp(value, 0);
            }
        } });

    releaseKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                                 {
        int modeInt = hardwareManager.GetMode();
        if (midiManager.IsMidiMode()) {
            voiceHandler.SetRelease(value * 5.f);
        } else if (modeInt == 2) {
            // FM V2 mode - control amplitude for voice 1
            fmAmp[1] = value;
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

    hw.Init();

    hw.SetAudioBlockSize(128);

    /* Serial log */
    if (DEBUG)
    {
        hw.StartLog();
        System::Delay(500);

        // Initialize Logger
        AbcsLogger::Init(&hw, DEBUG);
        LOG("HELLO - System Starting");
    }

    sample_rate = hw.AudioSampleRate();

    /* Initialize Hardware Manager (handles all hardware: rods, sensors, knobs, mode switch) */
    hardwareManager.Init(&hw);

    /* Limiter */
    limiter.Init();

    /* Polyphony Voices */
    voiceHandler.Init(sample_rate);

    LOG("Initializing FM Synths");
    for (size_t i = 0; i < MAX_POLYPHONY; i++)
    {
        LOG_F("Initializing FM Synth %d", i);
        fmSynths[i].Init(sample_rate, &hw);
        // fmSynths2[i].Init(sample_rate, &hw);
    }

    /* Init Rod Oscillators */
    for (size_t i = 0; i < NUM_RODS; i++)
    {
        rodOscillators[i].Init(sample_rate);
    }

    filt.Init(sample_rate);
    filt.SetFreq(11000);

    System::Delay(500);

    /* Initialize Knob Manager callbacks */
    InitializeKnobManager();

    /* Set up hardware event callbacks */
    hardwareManager.SetEncoderButtonReleaseCallback([](size_t rodIndex, bool heldEncoderValueChanged)
                                                    {
                                                        // Button release callback - no detune reset here anymore
                                                        // Detune is reset when normal encoder value changes instead
                                                    });

    hardwareManager.SetLongPressCallback([](size_t rodIndex)
                                         {
        // Long press fired - only handle long press in additive mode (not FM mode)
        int modeInt = hardwareManager.GetMode();
        if (modeInt != 2)
        {
            rodOscillators[rodIndex].IncrementLfoTarget();
        } });

    hardwareManager.SetEncoderValueChangeCallback([](size_t rodIndex, int encoderValue)
                                                  {
        // Reset detune when normal encoder value changes
        rodOscillators[rodIndex].SetDetune(0.0f);
        
        // Map encoder value to harmonic for audio processing
        rodOscillators[rodIndex].SetHarmonic(encoderValue);
        
        // Also update FM synths if in FM mode
        int modeInt = hardwareManager.GetMode();
        if (modeInt == 2)
        {
            for (size_t j = 0; j < currentPolyphony; j++)
            {
                const HardwareState &hwState = hardwareManager.GetState();
                const RodState &rodState = hwState.rods[rodIndex];
                fmSynths[j].HandleSensorUpdate(
                    rodIndex, rodState.rotationSpeed, encoderValue,
                    waveforms[rodState.encoderButtonState], rodState.normalizedRange);
            }
        } });

    hardwareManager.SetHeldEncoderValueChangeCallback([](size_t rodIndex, int heldEncoderValue)
                                                      {
        // Map held encoder value to detune parameter (in cents)
        // Each encoder step = 1 cent of detune
        // Clamp to range: -100 to +100 cents (equivalent to -1 to +1 semitone)
        const int DETUNE_MIN_CENTS = -100;
        const int DETUNE_MAX_CENTS = 100;
        int clampedValue = heldEncoderValue;
        if (clampedValue < DETUNE_MIN_CENTS) clampedValue = DETUNE_MIN_CENTS;
        if (clampedValue > DETUNE_MAX_CENTS) clampedValue = DETUNE_MAX_CENTS;
        float detuneCents = static_cast<float>(clampedValue);
        rodOscillators[rodIndex].SetDetune(detuneCents); });

    hardwareManager.SetEncoderButtonChangeCallback([](size_t rodIndex, int encoderButtonState)
                                                   {
        // Map encoder button state to waveform for audio processing
        if (encoderButtonState > 3)
        {
            rodOscillators[rodIndex].SetNoise(true);
        }
        else
        {
            rodOscillators[rodIndex].SetOscWaveform(waveforms[encoderButtonState]);
        }
        
        // Also update FM synths if in FM mode
        int modeInt = hardwareManager.GetMode();
        if (modeInt == 2)
        {
            for (size_t j = 0; j < currentPolyphony; j++)
            {
                const HardwareState &hwState = hardwareManager.GetState();
                const RodState &rodState = hwState.rods[rodIndex];
                fmSynths[j].HandleSensorUpdate(
                    rodIndex, rodState.rotationSpeed, rodState.encoderValue,
                    waveforms[encoderButtonState], rodState.normalizedRange);
            }
        } });

    /* Initialize MIDI and Drone Manager */
    midiManager.Init(&midi, midi_config);
    midiManager.SetTriggerNoteCallback(TriggerNote);
    midiManager.SetNoteOnCallback(HandleMidiNoteOn);
    midiManager.SetNoteOffCallback(HandleMidiNoteOff);
    midiManager.SetPitchBendCallback(HandleMidiPitchBend);
    midiManager.SetControlChangeCallback(HandleMidiControlChange);
    midiManager.SetModeChangeCallback(HandleModeChange);

    System::Delay(500);
    /* Start */
    hw.StartAudio(AudioCallback);

    System::Delay(500);
    midiManager.StartReceive();

    // Start drone mode (will be active until first MIDI note on)
    System::Delay(1500);
    midiManager.StartDroneMode();

    // tts.Speak("hello");

    for (;;)
    {
        /* MIDI */
        midiManager.ProcessMidi();

        /* Process hardware (updates sensors, knobs, mode switch) */
        hardwareManager.Process();

        /* Update FM synths with rotation speed (periodic, not every loop) */
        if (count > 2000)
        {
            const HardwareState &hwState = hardwareManager.GetState();
            for (size_t i = 0; i < NUM_RODS; i++)
            {
                float rotationSpeed = hwState.rods[i].rotationSpeed;
                for (size_t j = 0; j < currentPolyphony; j++)
                {
                    fmSynths[j].HandleRotationSpeedUpdate(i, rotationSpeed);
                }
            }
            count = 0;
        }
        count++;
    }
}