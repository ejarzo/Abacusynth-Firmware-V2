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
    // 0 = accept all channels; 1-16 = accept only that MIDI channel
    static constexpr int MIDI_CHANNEL_OMNI = 0;

    // Callback types for handling MIDI events
    using NoteOnCallback = std::function<void(int note, int velocity, int channel)>;
    using NoteOffCallback = std::function<void(int note, int velocity)>;
    using PitchBendCallback = std::function<void(float multiplier)>;
    using ControlChangeCallback = std::function<void(int control_number, int value)>;
    using ModeChangeCallback = std::function<void(bool isMidiMode)>;
    using DroneNoteChangeCallback = std::function<void(int droneIndex, int note, int velocity)>;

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
    bool externalModeControl_;
    DroneConfig droneConfig_;
    int acceptChannel_;
    int currentDroneNotes_[2];

    // Callbacks
    NoteOnCallback noteOnCallback_;
    NoteOffCallback noteOffCallback_;
    PitchBendCallback pitchBendCallback_;
    ControlChangeCallback controlChangeCallback_;
    ModeChangeCallback modeChangeCallback_;
    DroneNoteChangeCallback droneNoteChangeCallback_;
    std::function<void(int note, int velocity)> triggerNoteCallback_;

public:
    MidiManager()
        : midiHandler_(nullptr), midiMode_(false), droneActive_(false), externalModeControl_(false), acceptChannel_(2)
    {
        currentDroneNotes_[0] = droneConfig_.note1;
        currentDroneNotes_[1] = droneConfig_.note2;
    }

    ~MidiManager() {}

    // Initialize the MIDI handler
    void Init(MidiUartHandler *midi, MidiUartHandler::Config config)
    {
        midiHandler_ = midi;
        midiHandler_->Init(config);
        midiMode_ = false;
        droneActive_ = false;
        externalModeControl_ = false;
        currentDroneNotes_[0] = droneConfig_.note1;
        currentDroneNotes_[1] = droneConfig_.note2;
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
    void SetDroneNoteChangeCallback(DroneNoteChangeCallback callback) { droneNoteChangeCallback_ = callback; }
    void SetTriggerNoteCallback(std::function<void(int note, int velocity)> callback) { triggerNoteCallback_ = callback; }

    // Configure drone mode settings
    void SetDroneConfig(const DroneConfig &config)
    {
        droneConfig_ = config;
        currentDroneNotes_[0] = droneConfig_.note1;
        currentDroneNotes_[1] = droneConfig_.note2;
    }

    // 0 = all channels; 1-16 = single channel only
    void SetAcceptChannel(int channel) { acceptChannel_ = channel; }
    inline int GetAcceptChannel() const { return acceptChannel_; }

    // Start drone mode (call this after initialization and delays)
    void StartDroneMode()
    {
        if (!midiMode_ && !droneActive_ && triggerNoteCallback_)
        {
            droneActive_ = true;
            currentDroneNotes_[0] = droneConfig_.note1;
            currentDroneNotes_[1] = droneConfig_.note2;
            triggerNoteCallback_(currentDroneNotes_[0], droneConfig_.velocity);
            triggerNoteCallback_(currentDroneNotes_[1], droneConfig_.velocity);
        }
    }

    void SetMidiMode(bool isMidiMode)
    {
        externalModeControl_ = true;
        if (midiMode_ == isMidiMode)
        {
            if (!midiMode_ && !droneActive_)
            {
                StartDroneMode();
            }
            return;
        }

        midiMode_ = isMidiMode;
        droneActive_ = false;
        if (modeChangeCallback_)
        {
            modeChangeCallback_(midiMode_);
        }

        if (!midiMode_)
        {
            StartDroneMode();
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
    bool IsChannelAccepted(int channelZeroIndexed) const
    {
        return acceptChannel_ == MIDI_CHANNEL_OMNI || (channelZeroIndexed + 1) == acceptChannel_;
    }

    void HandleMidiMessage(MidiEvent m)
    {
        switch (m.type)
        {
        case PitchBend:
        {
            PitchBendEvent p = m.AsPitchBend();
            if (!IsChannelAccepted(p.channel))
                break;

            if (pitchBendCallback_)
            {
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
            NoteOnEvent p = m.AsNoteOn();
            if (!IsChannelAccepted(p.channel))
                break;

            // Skip note on with zero velocity (treated as note off)
            if (m.data[1] == 0)
                return;

            if (externalModeControl_ && !midiMode_)
            {
                HandleDroneNoteInput(p.note, p.velocity);
                return;
            }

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
            if (!IsChannelAccepted(p.channel))
                break;

            if (externalModeControl_ && !midiMode_)
            {
                return;
            }
            if (noteOffCallback_)
            {
                noteOffCallback_(p.note, p.velocity);
            }
            break;
        }
        case ControlChange:
        {
            ControlChangeEvent p = m.AsControlChange();
            if (!IsChannelAccepted(p.channel))
                break;

            if (controlChangeCallback_)
            {
                controlChangeCallback_(p.control_number, p.value);
            }
            break;
        }
        default:
            break;
        }
    }

    void HandleDroneNoteInput(int note, int velocity)
    {
        if (!droneActive_)
        {
            StartDroneMode();
        }

        int distance0 = note - currentDroneNotes_[0];
        if (distance0 < 0)
            distance0 = -distance0;

        int distance1 = note - currentDroneNotes_[1];
        if (distance1 < 0)
            distance1 = -distance1;

        int droneIndex = distance0 <= distance1 ? 0 : 1;
        currentDroneNotes_[droneIndex] = note;

        if (droneNoteChangeCallback_)
        {
            droneNoteChangeCallback_(droneIndex, note, velocity);
        }
    }
};
