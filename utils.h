#pragma once

#include "daisy_pod.h"
#include "daisysp.h"
#include <math.h>
#include <cstdlib>

using namespace daisy;
using namespace daisysp;

// uint8_t rootNote = 50;
#define NUM_NOTES 28

int noteIndex1 = 10;
int noteIndex2 = 15;

uint8_t scale[NUM_NOTES] = {
    26, 28, 30, 31, 33, 35, 36,
    38, 40, 42, 43, 45, 47, 48,
    50, 52, 54, 55, 57, 59, 61,
    62, 64, 66, 67, 69, 71, 73};

int modeRawToMode(float raw, int currMode)
{
    int modeInt = raw * 1000;
    if (modeInt < 110)
    {
        return 0;
    }
    else if (modeInt < 175)
    {
        return 2;
    }
    else if (modeInt < 240)
    {
        return 1;
    }
    else if (modeInt < 320)
    {
        return 3;
    }
    else if (modeInt < 345)
    {
        return 4;
    }
    else if (modeInt < 390)
    {
        return 5;
    }
    else if (modeInt < 425)
    {
        return 6;
    }
    else if (modeInt < 465)
    {
        return 7;
    }
    else if (modeInt < 500)
    {
        return 8;
    }
    else
    {
        return currMode;
    }
}

int getNoteInScale1(float val, bool goUp)
{
    // int idx = floor(val * NUM_NOTES);
    // int idx = floor(rand() % NUM_NOTES);
    if (goUp)
    {
        noteIndex1 = noteIndex1 + ceil(rand() % 3);
    }
    else
    {
        noteIndex1 = noteIndex1 - ceil(rand() % 3);
    }
    if (noteIndex1 > NUM_NOTES - 1)
    {
        noteIndex1 = NUM_NOTES - 1;
    }
    if (noteIndex1 < 0)
    {
        noteIndex1 = 0;
    }
    return scale[noteIndex1];
}
int getNoteInScale2(float val, bool goUp)
{
    // int idx = floor(val * NUM_NOTES);
    // int idx = floor(rand() % NUM_NOTES);
    if (goUp)
    {
        noteIndex2 = noteIndex2 + ceil(rand() % 3);
    }
    else
    {
        noteIndex2 = noteIndex2 - ceil(rand() % 3);
    }
    if (noteIndex2 > NUM_NOTES - 1) // Fixed: consistent with getNoteInScale1
    {
        noteIndex2 = NUM_NOTES - 1;
    }
    if (noteIndex2 < 0)
    {
        noteIndex2 = 0;
    }
    return scale[noteIndex2];
    // return scale[idx];
}

inline float constrain(float in, int outMin, int outMax)
{
    if (in < outMin)
        return outMin;
    if (in > outMax)
        return outMax;
    return in;
}

inline float potToFreq(float val, int potIndex, float diff)
{
    // int note = int(val * 80 + 20);
    int note;
    if (potIndex == 0)
    {
        note = getNoteInScale1(val, diff > 0);
    }
    if (potIndex == 1)
    {
        note = getNoteInScale2(val, diff > 0);
    }
    note = constrain(note, 10, 73);
    return mtof(note);
}

inline float rangeToFilterFreq(int range)
{
    float exp = range * 11 / 128.0 + 5;
    exp = constrain(exp, 5, 14);
    return pow(2, exp);
}

inline bool isSaw(int wf)
{
    return wf == Oscillator::WAVE_POLYBLEP_SAW;
}

inline bool isSquare(int wf)
{
    return wf == Oscillator::WAVE_POLYBLEP_SQUARE;
}

inline long map(long x, long in_min, long in_max, long out_min, long out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

inline float mapf(float x, float in_min, float in_max, float out_min, float out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

#ifndef NUM_WAVEFORMS
#define NUM_WAVEFORMS 5
#endif

#ifndef NUM_RODS
#define NUM_RODS 3
#endif

static constexpr int ROW_EFFECT_SATURATION_ROD = 1;
static constexpr int ROW_EFFECT_DELAY_STATE = NUM_WAVEFORMS;
static constexpr int ROW_EFFECT_SATURATION_STATE = NUM_WAVEFORMS;
static constexpr int FINAL_ROD_STATE_COUNT = NUM_WAVEFORMS + 1;

inline bool IsLastRod(size_t rodIndex)
{
    return rodIndex == NUM_RODS - 1;
}

inline bool IsLastRodEffectState(size_t rodIndex, int buttonState)
{
    return IsLastRod(rodIndex) && buttonState >= NUM_WAVEFORMS;
}

inline bool IsDelayEffectState(size_t rodIndex, int buttonState)
{
    return IsLastRod(rodIndex) && buttonState == ROW_EFFECT_DELAY_STATE;
}

inline bool IsSaturationEffectState(size_t rodIndex, int buttonState)
{
    return rodIndex == ROW_EFFECT_SATURATION_ROD && buttonState == ROW_EFFECT_SATURATION_STATE;
}

inline bool IsRodEffectState(size_t rodIndex, int buttonState)
{
    return IsDelayEffectState(rodIndex, buttonState) || IsSaturationEffectState(rodIndex, buttonState);
}

inline int ClampWaveformState(int buttonState)
{
    if (buttonState < 0)
        return 0;
    if (buttonState >= NUM_WAVEFORMS)
        return NUM_WAVEFORMS - 1;
    return buttonState;
}

inline float Clamp01(float value)
{
    if (value < 0.0f)
        return 0.0f;
    if (value > 1.0f)
        return 1.0f;
    return value;
}

static constexpr float ENV_MIN_ATTACK = 0.001f;
static constexpr float ENV_MIN_DECAY = 0.001f;
static constexpr float ENV_MIN_RELEASE = 0.002f;
static constexpr float ENV_MAX_TIME = 5.0f;
static constexpr float ENV_TIME_KNOB_CURVE = 2.0f;

inline float envelopeKnobToTime(float value, float minTime, float maxTime = ENV_MAX_TIME)
{
    float normal = Clamp01(value);
    float curved = powf(normal, ENV_TIME_KNOB_CURVE);
    return minTime * powf(maxTime / minTime, curved);
}

inline float knobToAttackTime(float value)
{
    return envelopeKnobToTime(value, ENV_MIN_ATTACK);
}

inline float knobToDecayTime(float value)
{
    return envelopeKnobToTime(value, ENV_MIN_DECAY);
}

inline float knobToReleaseTime(float value)
{
    return envelopeKnobToTime(value, ENV_MIN_RELEASE);
}

uint8_t waveforms[NUM_WAVEFORMS] = {
    Oscillator::WAVE_SIN,
    Oscillator::WAVE_POLYBLEP_TRI,
    Oscillator::WAVE_POLYBLEP_SAW,
    Oscillator::WAVE_POLYBLEP_SQUARE,
    4 // Noise
};