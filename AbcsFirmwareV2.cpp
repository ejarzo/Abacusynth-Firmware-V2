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
#define MODE_ADDITIVE_DEFAULT 0
#define MODE_SUPERSAW 1
#define MODE_OCTAVE_ORGAN 2
#define MODE_FIFTHS_DRONE 3
#define MODE_DIRTY_UNISON 4
#define MODE_BELL_PARTIAL 5
#define MODE_NOISE_TOPPER 6
#define MODE_SINE_RODS 8

// Include utils.h first since RodOscillators.h needs functions from it
#include "./utils.h"
#include "./RodOscillators.h"
#include "./FMSynth.h"
#include "./FMSynth2.h"
#include "./VoiceManager.h"
#include "./Logger.h"
#include "./MidiManager.h"
#include "./HardwareManager.h"
#include "./AudioPreset.h"
#include "./AdditivePreset.h"
#include "./FMPreset.h"

// #include "./TTS.h" // text to speech for debugging

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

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

/* waveforms[] is now defined in utils.h */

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

/* polyphonic fm synths v2 */
// FMSynth2 fmSynths2[MAX_POLYPHONY];

/* Limiter */
Limiter limiter;

/* Filter */
Svf filt;

/* Polyphony voices */
static VoiceManager<MAX_POLYPHONY> voiceHandler;
Voice *voices = voiceHandler.GetVoices();

/* ADSR amplitude envelopes for each voice */
float amps[MAX_POLYPHONY];

/* Hardware Manager */
HardwareManager hardwareManager;

/* Audio Presets */
AdditivePreset additivePreset;
FMPreset fmPreset;
SineRodPreset sineRodPreset;
AudioPreset *currentPreset = &additivePreset;

/* Gain */
AnalogControl gainPot;
Line masterGainLine;
float gain = 1.f;
float gainTarget = 1.f;
float prevGain = 1.f;
uint8_t masterGainLineFinished = 1;

/* Knob IDs for callbacks */
int gainKnobId, attackKnobId, decayKnobId, sustainKnobId, releaseKnobId;

int adsrMode = 1;

size_t currentPolyphony = MAX_POLYPHONY;

/* ============================================================================ */
bool IsMidiModeSwitchOn()
{
    return hardwareManager.IsMidiModeSwitchOn();
}

void ApplySynthMode(int mode)
{
    if (mode == MODE_SINE_RODS)
    {
        additivePreset.SetConfig(AdditivePreset::DefaultConfig());
        currentPreset = &sineRodPreset;
        return;
    }

    currentPreset = &additivePreset;
    if (mode == MODE_SUPERSAW)
    {
        additivePreset.SetConfig(AdditivePreset::SuperSawConfig());
        return;
    }
    if (mode == MODE_OCTAVE_ORGAN)
    {
        additivePreset.SetConfig(AdditivePreset::HollowPwmConfig());
        return;
    }
    if (mode == MODE_FIFTHS_DRONE)
    {
        additivePreset.SetConfig(AdditivePreset::FifthsDroneConfig());
        return;
    }
    if (mode == MODE_DIRTY_UNISON)
    {
        additivePreset.SetConfig(AdditivePreset::DirtyUnisonConfig());
        return;
    }
    if (mode == MODE_BELL_PARTIAL)
    {
        additivePreset.SetConfig(AdditivePreset::BellPartialConfig());
        return;
    }
    if (mode == MODE_NOISE_TOPPER)
    {
        additivePreset.SetConfig(AdditivePreset::NoiseTopperConfig());
        return;
    }

    additivePreset.SetConfig(AdditivePreset::DefaultConfig());
}

void SetPolyphony(size_t newPolyphony)
{
    if (currentPolyphony == newPolyphony)
        return;

    currentPolyphony = newPolyphony;
    voiceHandler.SetCurrentPolyphony(newPolyphony);
    additivePreset.SetPolyphony(newPolyphony);
    fmPreset.SetPolyphony(newPolyphony);
    sineRodPreset.SetPolyphony(newPolyphony);
}

void NextSamples(float &sig)
{
    /* Get amplitude envelopes from voices */
    for (size_t i = 0; i < currentPolyphony; i++)
    {
        Voice *v = &voices[i];
        amps[i] = v->Process();
    }

    sig = currentPreset->NextSample(amps, currentPolyphony, midiManager.IsMidiMode());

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
    const HardwareState &hwState = hardwareManager.GetState();
    currentPreset->ProcessSensors(hwState, currentPolyphony);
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
        if (!masterGainLineFinished)
        {
            gain = masterGainLine.Process(&masterGainLineFinished);
        }

        NextSamples(sig);
        // sig = overdrive.Process(sig);
        // filt.Process(sig);
        // sig = filt.Low();
        out[i] = out[i + 1] = sig * gain * 0.3f;
    }

    // limiter
    // limiter.ProcessBlock(out, size, 0.9f);
}

void TriggerNote(int note, int velocity)
{
    Voice *freeVoice = voiceHandler.FindFreeVoice(note);
    if (freeVoice == NULL)
        return;

    freeVoice->OnNoteOn(note, velocity);

    for (size_t i = 0; i < currentPolyphony; i++)
    {
        Voice *v = &voices[i];
        float noteFreq = mtof(v->GetNote());
        currentPreset->OnNoteOn(i, noteFreq, currentPolyphony);
    }

    // Find the voice index and trigger preset-specific per-voice envelopes
    for (size_t i = 0; i < currentPolyphony; i++)
    {
        if (&voices[i] == freeVoice)
        {
            currentPreset->OnVoiceTrigger(i);
            break;
        }
    }

    freeVoice->TriggerNote();
}

void UpdateDroneVoice(int droneIndex, int note, int velocity)
{
    if (droneIndex < 0 || droneIndex >= int(currentPolyphony))
        return;

    Voice *voice = &voices[droneIndex];
    bool wasActive = voice->IsActive();
    voice->OnNoteOn(note, velocity);

    currentPreset->OnNoteOn(droneIndex, mtof(note), currentPolyphony);

    if (!wasActive)
    {
        currentPreset->OnVoiceTrigger(droneIndex);
        voice->TriggerNote();
    }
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
    currentPreset->OnNoteOff(note, velocity);
    voiceHandler.OnNoteOff(note, velocity);
}

void HandleMidiPitchBend(float multiplier)
{
    currentPreset->OnPitchBend(multiplier);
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
    voiceHandler.FreeAllVoices();
    if (isMidiMode)
    {
        // Reset knob values when switching to MIDI mode
        hardwareManager.GetKnobManager()->ResetAllValues();
    }
    currentPreset->OnMidiModeChange(isMidiMode);
}

/* =============================================================================== */

void InitializeKnobManager()
{
    // Gain knob (always active, not preset-dependent)
    gainKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                              {
        float newGain = 1.f - value - 0.09f;
        if (newGain < 0.02f)
            newGain = 0.0f;
        if (fabsf(newGain - gainTarget) > 0.001f)
        {
            gainTarget = newGain;
            masterGainLine.Start(gain, gainTarget, 0.03f);
            masterGainLineFinished = 0;
        }
        LOG_F("Gain: %.2f", gainTarget); });

    // Remaining 4 knobs delegate to the active preset
    attackKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                                { currentPreset->OnKnobChange(0, value, delta, midiManager.IsMidiMode()); });

    decayKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                               { currentPreset->OnKnobChange(1, value, delta, midiManager.IsMidiMode()); });

    sustainKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                                 { currentPreset->OnKnobChange(2, value, delta, midiManager.IsMidiMode()); });

    releaseKnobId = hardwareManager.RegisterKnob([](float value, float delta)
                                                 { currentPreset->OnKnobChange(3, value, delta, midiManager.IsMidiMode()); });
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

    /* Initialize audio presets */
    additivePreset.SetVoiceManager(&voiceHandler);
    additivePreset.Init(sample_rate, &hw);

    fmPreset.SetVoiceManager(&voiceHandler);
    fmPreset.SetHardwareManager(&hardwareManager);
    fmPreset.Init(sample_rate, &hw);

    sineRodPreset.SetVoiceManager(&voiceHandler);
    sineRodPreset.Init(sample_rate, &hw);
    // fmSynths2[i].Init(sample_rate, &hw);
    ApplySynthMode(hardwareManager.GetMode());

    filt.Init(sample_rate);
    filt.SetFreq(11000);
    masterGainLine.Init(sample_rate);

    System::Delay(500);

    /* Initialize Knob Manager callbacks */
    InitializeKnobManager();

    /* Set up hardware event callbacks - all delegate to active preset */
    hardwareManager.SetEncoderButtonReleaseCallback([](size_t rodIndex, bool heldEncoderValueChanged)
                                                    { currentPreset->OnEncoderButtonRelease(rodIndex, heldEncoderValueChanged); });

    hardwareManager.SetLongPressCallback([](size_t rodIndex)
                                         {
        hardwareManager.InverseBlinkStatusLed();
        currentPreset->OnLongPress(rodIndex); });

    hardwareManager.SetEncoderValueChangeCallback([](size_t rodIndex, int encoderValue)
                                                  {
        const HardwareState &state = hardwareManager.GetState();
        currentPreset->OnEncoderValueChange(rodIndex, encoderValue, state);
        hardwareManager.PreviewStatusLedBrightness(
            currentPreset->GetEncoderPreviewValue(rodIndex, encoderValue, state)); });

    hardwareManager.SetHeldEncoderValueChangeCallback([](size_t rodIndex, int heldEncoderValue)
                                                      {
        int previewValue = heldEncoderValue;
        if (previewValue < -100)
            previewValue = -100;
        if (previewValue > 100)
            previewValue = 100;
        hardwareManager.PreviewStatusLedBrightness(static_cast<float>(previewValue + 100) / 200.0f);
        currentPreset->OnHeldEncoderValueChange(rodIndex, heldEncoderValue); });

    hardwareManager.SetEncoderButtonChangeCallback([](size_t rodIndex, int encoderButtonState)
                                                   {
        if (IsRodEffectState(rodIndex, encoderButtonState))
        {
            hardwareManager.InverseBlinkStatusLed(2);
        }
        currentPreset->OnEncoderButtonChange(rodIndex, encoderButtonState, hardwareManager.GetState()); });

    /* Initialize MIDI and Drone Manager */
    midiManager.Init(&midi, midi_config);
    midiManager.SetTriggerNoteCallback(TriggerNote);
    midiManager.SetDroneNoteChangeCallback(UpdateDroneVoice);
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

    // Start from the physical mode switch: low = drone, high = MIDI.
    System::Delay(1500);
    bool prevSwitchMidiMode = IsMidiModeSwitchOn();
    midiManager.SetMidiMode(prevSwitchMidiMode);

    // tts.Speak("hello");

    int prevMode = hardwareManager.GetMode();

    for (;;)
    {
        /* MIDI */
        midiManager.ProcessMidi();

        /* Process hardware (updates sensors, knobs, mode switch) */
        hardwareManager.Process();

        bool switchMidiMode = IsMidiModeSwitchOn();
        if (switchMidiMode != prevSwitchMidiMode)
        {
            midiManager.SetMidiMode(switchMidiMode);
            prevSwitchMidiMode = switchMidiMode;
        }

        /* Check for preset switch via mode selector */
        int newMode = hardwareManager.GetMode();
        if (newMode != prevMode)
        {
            ApplySynthMode(newMode);
            prevMode = newMode;
        }

        /* Periodic preset update (for expensive operations like rotation speed) */
        if (count > 1000)
        {
            const HardwareState &hwState = hardwareManager.GetState();
            currentPreset->PeriodicUpdate(hwState, currentPolyphony);
            count = 0;
        }
        count++;
    }
}