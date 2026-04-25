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

#include <cstddef>

namespace daisy
{
    class DaisySeed;
}

struct HardwareState;

class AudioPreset
{
public:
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

    /** Pitch bend received */
    virtual void OnPitchBend(float multiplier) {}

    /** MIDI/drone mode changed */
    virtual void OnMidiModeChange(bool isMidiMode) {}

    /** Lower-frequency periodic update for expensive operations */
    virtual void PeriodicUpdate(const HardwareState &state, size_t polyphony) {}

    /** Polyphony count changed */
    virtual void SetPolyphony(size_t polyphony) {}
};
