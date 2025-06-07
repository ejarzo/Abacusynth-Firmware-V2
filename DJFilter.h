#pragma once
#include "daisysp.h"

using namespace daisysp;

class DJFilter
{
private:
    Svf lowpassFilter_;  // Controls high frequency cutoff
    Svf highpassFilter_; // Controls low frequency cutoff

    float sample_rate_;
    float filter_value_; // 0-1 range: 0=only lows, 0.5=full range, 1=only highs
    float resonance_;    // 0-1 range

    // Frequency ranges for the sweep
    static constexpr float min_freq_ = 80.0f;   // Lowest frequency
    static constexpr float max_freq_ = 9000.0f; // Highest frequency
    static constexpr float mid_freq_ = 3000.0f; // Center frequency at 0.5

public:
    DJFilter() : filter_value_(0.5f), resonance_(0.1f) {}
    ~DJFilter() {}

    /** Initialize the DJ filter
     * @param sample_rate Sample rate of the audio system
     */
    void Init(float sample_rate)
    {
        sample_rate_ = sample_rate;
        lowpassFilter_.Init(sample_rate);
        highpassFilter_.Init(sample_rate);

        // Start with full range (no filtering)
        lowpassFilter_.SetFreq(max_freq_);
        highpassFilter_.SetFreq(min_freq_);

        lowpassFilter_.SetRes(resonance_);
        highpassFilter_.SetRes(resonance_);

        lowpassFilter_.SetDrive(0.4f);
        highpassFilter_.SetDrive(0.4f);
    }

    /** Process audio through the DJ filter
     * @param in Input audio sample
     * @return Filtered audio sample
     */
    float Process(float in)
    {
        // // First apply highpass (removes lows)
        highpassFilter_.Process(in);
        float signal = highpassFilter_.High();

        // Then apply lowpass (removes highs)
        lowpassFilter_.Process(signal);
        return lowpassFilter_.Low();
        // return in;
    }

    /** Set the filter position
     * @param value 0.0 = only lows, 0.5 = full range, 1.0 = only highs
     */
    void SetFilter(float value)
    {
        filter_value_ = fclamp(value, 0.0f, 1.0f);

        if (filter_value_ <= 0.5f)
        {
            // 0 to 0.5: Control high cut (lowpass frequency)
            // At 0: very low cutoff (only bass)
            // At 0.5: high cutoff (full range)
            float t = filter_value_ * 2.0f;                                // Map 0-0.5 to 0-1
            float highCut = min_freq_ + (max_freq_ - min_freq_) * (t * t); // Exponential curve for better feel

            lowpassFilter_.SetFreq(highCut);
            highpassFilter_.SetFreq(min_freq_); // Keep low cut at minimum
        }
        else
        {
            // 0.5 to 1.0: Control low cut (highpass frequency)
            // At 0.5: low cutoff (full range)
            // At 1.0: high cutoff (only treble)
            float t = (filter_value_ - 0.5f) * 2.0f;                      // Map 0.5-1 to 0-1
            float lowCut = min_freq_ + (max_freq_ - min_freq_) * (t * t); // Exponential curve

            highpassFilter_.SetFreq(lowCut);
            lowpassFilter_.SetFreq(max_freq_); // Keep high cut at maximum
        }
    }

    /** Set the resonance amount
     * @param res 0.0 = no resonance, 1.0 = maximum resonance
     */
    void SetResonance(float res)
    {
        resonance_ = fclamp(res, 0.0f, 0.9f); // Cap at 0.9 for stability
        lowpassFilter_.SetRes(resonance_);
        highpassFilter_.SetRes(resonance_);
    }

    /** Get current filter position */
    float GetFilter() const { return filter_value_; }

    /** Get current resonance */
    float GetResonance() const { return resonance_; }

    /** Set drive amount for additional character
     * @param drive 0.0 = clean, higher values = more saturation
     */
    void SetDrive(float drive)
    {
        float clampedDrive = fclamp(drive, 0.0f, 1.0f);
        lowpassFilter_.SetDrive(clampedDrive);
        highpassFilter_.SetDrive(clampedDrive);
    }
};