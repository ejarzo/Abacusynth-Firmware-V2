/*
 * MidiManager - Handles MIDI input and drone mode logic
 *
 * This module manages:
 * - MIDI input processing
 * - Drone mode (active by default, plays two sustained notes indefinitely)
 * - Switching to MIDI mode when any MIDI note on message is received
 * - Deactivating drone mode when MIDI input is received
 */

#pragma once

#include "daisy_seed.h"
#include "daisysp.h"
#include <functional>

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

class MidiManager
{
public:
    // Callback types for handling MIDI events
    using NoteOnCallback = std::function<void(int note, int velocity, int channel)>;
    using NoteOffCallback = std::function<void(int note, int velocity)>;
    using PitchBendCallback = std::function<void(float multiplier)>;
    using ControlChangeCallback = std::function<void(int control_number, int value)>;
    using ModeChangeCallback = std::function<void(bool isMidiMode)>;

    // Configuration for drone mode
    struct DroneConfig
    {
        int note1 = 40;               // First drone note
        int note2 = 57;               // Second drone note
        int velocity = 124;           // Velocity for drone notes
        uint32_t startDelayMs = 1500; // Delay before starting drone mode
    };

private:
    MidiUartHandler *midiHandler_;
    bool midiMode_;
    bool droneActive_;
    DroneConfig droneConfig_;

    // Callbacks
    NoteOnCallback noteOnCallback_;
    NoteOffCallback noteOffCallback_;
    PitchBendCallback pitchBendCallback_;
    ControlChangeCallback controlChangeCallback_;
    ModeChangeCallback modeChangeCallback_;
    std::function<void(int note, int velocity)> triggerNoteCallback_;

public:
    MidiManager()
        : midiHandler_(nullptr), midiMode_(false), droneActive_(false)
    {
    }

    ~MidiManager() {}

    // Initialize the MIDI handler
    void Init(MidiUartHandler *midi, MidiUartHandler::Config config)
    {
        midiHandler_ = midi;
        midiHandler_->Init(config);
        midiMode_ = false;
        droneActive_ = false;
    }

    // Start receiving MIDI messages
    void StartReceive()
    {
        if (midiHandler_)
        {
            midiHandler_->StartReceive();
        }
    }

    // Set callbacks for MIDI events
    void SetNoteOnCallback(NoteOnCallback callback) { noteOnCallback_ = callback; }
    void SetNoteOffCallback(NoteOffCallback callback) { noteOffCallback_ = callback; }
    void SetPitchBendCallback(PitchBendCallback callback) { pitchBendCallback_ = callback; }
    void SetControlChangeCallback(ControlChangeCallback callback) { controlChangeCallback_ = callback; }
    void SetModeChangeCallback(ModeChangeCallback callback) { modeChangeCallback_ = callback; }
    void SetTriggerNoteCallback(std::function<void(int note, int velocity)> callback) { triggerNoteCallback_ = callback; }

    // Configure drone mode settings
    void SetDroneConfig(const DroneConfig &config) { droneConfig_ = config; }

    // Start drone mode (call this after initialization and delays)
    void StartDroneMode()
    {
        if (!midiMode_ && !droneActive_ && triggerNoteCallback_)
        {
            droneActive_ = true;
            triggerNoteCallback_(droneConfig_.note1, droneConfig_.velocity);
            triggerNoteCallback_(droneConfig_.note2, droneConfig_.velocity);
        }
    }

    // Process MIDI input (call this in main loop)
    void ProcessMidi()
    {
        if (!midiHandler_)
            return;

        midiHandler_->Listen();
        if (midiHandler_->HasEvents())
        {
            HandleMidiMessage(midiHandler_->PopEvent());
        }
    }

    // Check if MIDI mode is active
    inline bool IsMidiMode() const { return midiMode_; }

    // Check if drone mode is active
    inline bool IsDroneActive() const { return droneActive_; }

    // Get drone configuration
    inline const DroneConfig &GetDroneConfig() const { return droneConfig_; }

private:
    void HandleMidiMessage(MidiEvent m)
    {
        switch (m.type)
        {
        case PitchBend:
        {
            if (pitchBendCallback_)
            {
                PitchBendEvent p = m.AsPitchBend();
                float divider = p.value > 0 ? 8191.f : 8192.f;
                float semiTones = 1.f;
                float fqPerSemiTone = semiTones / 12.f;
                float percent = p.value / divider;
                float fqMultiplier = pow(2.f, percent * fqPerSemiTone);
                pitchBendCallback_(fqMultiplier);
            }
            break;
        }
        case NoteOn:
        {
            // Switch to MIDI mode on first note on
            if (!midiMode_)
            {
                midiMode_ = true;
                droneActive_ = false;
                if (modeChangeCallback_)
                {
                    modeChangeCallback_(true);
                }
            }

            NoteOnEvent p = m.AsNoteOn();

            // Skip note on with zero velocity (treated as note off)
            if (m.data[1] == 0)
                return;

            if (noteOnCallback_)
            {
                int channel = p.channel + 1; // zero indexed
                noteOnCallback_(p.note, p.velocity, channel);
            }
            break;
        }
        case NoteOff:
        {
            NoteOffEvent p = m.AsNoteOff();
            if (noteOffCallback_)
            {
                noteOffCallback_(p.note, p.velocity);
            }
            break;
        }
        case ControlChange:
        {
            if (controlChangeCallback_)
            {
                ControlChangeEvent p = m.AsControlChange();
                controlChangeCallback_(p.control_number, p.value);
            }
            break;
        }
        default:
            break;
        }
    }
};
