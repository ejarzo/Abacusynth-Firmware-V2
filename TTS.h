#include "daisy_seed.h"
#include "daisysp.h"
#include <string.h>
#include <ctype.h>
#include <math.h>

using namespace daisy;
using namespace daisysp;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// SAM TTS Implementation for Daisy DSP
class SAMTTS
{
private:
    static const int SAMPLE_RATE = 48000;
    static const int PHONEME_COUNT = 80;
    static const int MAX_PHONEMES = 256;

    // Phoneme data structure
    struct Phoneme
    {
        uint8_t freq1, freq2, freq3; // Formant frequencies (scaled)
        uint8_t amp1, amp2, amp3;    // Formant amplitudes
        uint8_t length;              // Duration in frames
        uint8_t flags;               // Voice/unvoiced, etc.
    };

    // Basic phoneme table (simplified SAM data)
    static const Phoneme phoneme_table[PHONEME_COUNT];

    // Text to phoneme mapping
    struct PhonemeRule
    {
        const char *text;
        uint8_t phoneme_id;
    };

    static const PhonemeRule rules[];
    static const int rule_count;

    // Synthesis state
    uint8_t phoneme_buffer[MAX_PHONEMES];
    int phoneme_count;
    int current_phoneme;
    int phoneme_pos;

    // Audio synthesis variables
    float phase1, phase2, phase3;
    float noise_state;

    // Simple formant filter implementation
    struct FormantFilter
    {
        float freq;
        float bandwidth;
        float a1, a2, b0, b1, b2;
        float x1, x2, y1, y2;

        void SetParams(float f, float bw)
        {
            freq = f;
            bandwidth = bw;
            float r = expf(-M_PI * bw / SAMPLE_RATE);
            float theta = 2.0f * M_PI * f / SAMPLE_RATE;
            float cos_theta = cosf(theta);

            a1 = -2.0f * r * cos_theta;
            a2 = r * r;
            b0 = 1.0f - r * r;
            b1 = 0.0f;
            b2 = 0.0f;
        }

        float Process(float input)
        {
            float output = b0 * input + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1;
            x1 = input;
            y2 = y1;
            y1 = output;
            return output;
        }
    };

    FormantFilter formant1, formant2, formant3;

    // Simple white noise generator
    float GenerateNoise()
    {
        noise_state = noise_state * 1103515245 + 12345;
        return (noise_state / 2147483648.0f) - 1.0f;
    }

    // Convert text to phonemes (very simplified)
    void TextToPhonemes(const char *text)
    {
        phoneme_count = 0;
        int len = strlen(text);
        bool last_was_space = true; // Start as if we just had a space

        for (int i = 0; i < len && phoneme_count < MAX_PHONEMES - 1; i++)
        {
            char c = tolower(text[i]);

            if (c == ' ' || c == '\t' || c == '\n')
            {
                // Only add silence if we haven't just added one
                if (!last_was_space && phoneme_count > 0)
                {
                    phoneme_buffer[phoneme_count++] = 0; // Silence between words
                }
                last_was_space = true;
            }
            else
            {
                last_was_space = false;

                // Very basic letter to phoneme mapping
                switch (c)
                {
                case 'a':
                    phoneme_buffer[phoneme_count++] = 13;
                    break; // AE
                case 'e':
                    phoneme_buffer[phoneme_count++] = 7;
                    break; // EH
                case 'i':
                    phoneme_buffer[phoneme_count++] = 6;
                    break; // IH
                case 'o':
                    phoneme_buffer[phoneme_count++] = 11;
                    break; // AO
                case 'u':
                    phoneme_buffer[phoneme_count++] = 16;
                    break; // UH
                case 'b':
                    phoneme_buffer[phoneme_count++] = 25;
                    break; // B
                case 'c':
                case 'k':
                    phoneme_buffer[phoneme_count++] = 32;
                    break; // K
                case 'd':
                    phoneme_buffer[phoneme_count++] = 27;
                    break; // D
                case 'f':
                    phoneme_buffer[phoneme_count++] = 35;
                    break; // F
                case 'g':
                    phoneme_buffer[phoneme_count++] = 30;
                    break; // G
                case 'h':
                    phoneme_buffer[phoneme_count++] = 36;
                    break; // HH
                case 'j':
                    phoneme_buffer[phoneme_count++] = 45;
                    break; // JH
                case 'l':
                    phoneme_buffer[phoneme_count++] = 47;
                    break; // L
                case 'm':
                    phoneme_buffer[phoneme_count++] = 49;
                    break; // M
                case 'n':
                    phoneme_buffer[phoneme_count++] = 50;
                    break; // N
                case 'p':
                    phoneme_buffer[phoneme_count++] = 24;
                    break; // P
                case 'r':
                    phoneme_buffer[phoneme_count++] = 53;
                    break; // R
                case 's':
                    phoneme_buffer[phoneme_count++] = 55;
                    break; // S
                case 't':
                    phoneme_buffer[phoneme_count++] = 26;
                    break; // T
                case 'v':
                    phoneme_buffer[phoneme_count++] = 57;
                    break; // V
                case 'w':
                    phoneme_buffer[phoneme_count++] = 58;
                    break; // W
                case 'y':
                    phoneme_buffer[phoneme_count++] = 59;
                    break; // Y
                case 'z':
                    phoneme_buffer[phoneme_count++] = 60;
                    break; // Z
                default:
                    break; // Skip unknown characters
                }
            }
        }
    }

public:
    SAMTTS()
    {
        phoneme_count = 0;
        current_phoneme = 0;
        phoneme_pos = 0;
        phase1 = phase2 = phase3 = 0.0f;
        noise_state = 1;

        // Initialize formant filters with default values
        formant1.SetParams(500.0f, 50.0f);
        formant2.SetParams(1500.0f, 100.0f);
        formant3.SetParams(2500.0f, 150.0f);
    }

    void Speak(const char *text)
    {
        TextToPhonemes(text);
        current_phoneme = 0;
        phoneme_pos = 0;
    }

    float Process()
    {
        if (current_phoneme >= phoneme_count)
        {
            return 0.0f; // Finished speaking
        }

        const Phoneme &ph = phoneme_table[phoneme_buffer[current_phoneme]];

        // Update formant filters based on current phoneme
        if (phoneme_pos == 0)
        {
            formant1.SetParams(ph.freq1 * 10.0f + 200.0f, 80.0f);
            formant2.SetParams(ph.freq2 * 20.0f + 800.0f, 120.0f);
            formant3.SetParams(ph.freq3 * 30.0f + 2000.0f, 200.0f);
        }

        float output = 0.0f;

        if (ph.flags & 1)
        { // Voiced phoneme
            // Generate buzz for voiced sounds
            float pitch_freq = 120.0f; // Fixed pitch for simplicity
            phase1 += 2.0f * M_PI * pitch_freq / SAMPLE_RATE;
            if (phase1 > 2.0f * M_PI)
                phase1 -= 2.0f * M_PI;

            float buzz = 0.0f;
            // Generate harmonic buzz
            for (int h = 1; h <= 5; h++)
            {
                buzz += sinf(phase1 * h) / h;
            }
            output = buzz * 0.3f;
        }
        else
        { // Unvoiced phoneme
            output = GenerateNoise() * 0.1f;
        }

        // Apply formant filtering
        output = formant1.Process(output) * (ph.amp1 / 255.0f);
        output += formant2.Process(output) * (ph.amp2 / 255.0f);
        output += formant3.Process(output) * (ph.amp3 / 255.0f);

        // Advance phoneme position
        phoneme_pos++;
        if (phoneme_pos >= ph.length * 100)
        { // Scale length
            phoneme_pos = 0;
            current_phoneme++;
        }

        return output * 0.3f; // Scale output
    }

    bool IsSpeaking()
    {
        return current_phoneme < phoneme_count;
    }
};

// Simplified phoneme table (subset of SAM data)
const SAMTTS::Phoneme SAMTTS::phoneme_table[PHONEME_COUNT] = {
    // Silence (longer pause for word separation)
    {0, 0, 0, 0, 0, 0, 120, 0},

    // Vowels (voiced)
    {12, 25, 40, 255, 200, 100, 80, 1}, // IY (beat)
    {15, 30, 45, 255, 180, 90, 70, 1},  // IH (bit)
    {20, 35, 50, 255, 220, 110, 75, 1}, // EH (bet)
    {25, 40, 55, 255, 240, 120, 80, 1}, // AE (bat)
    {30, 45, 60, 255, 200, 100, 85, 1}, // AA (bot)
    {35, 50, 65, 255, 180, 90, 90, 1},  // AO (bought)
    {20, 25, 35, 255, 160, 80, 70, 1},  // UH (but)
    {15, 20, 30, 255, 140, 70, 75, 1},  // UW (boot)

    // More vowels and consonants...
    {8, 15, 25, 255, 120, 60, 60, 1},   // EY (bay)
    {12, 20, 30, 255, 140, 70, 65, 1},  // AY (buy)
    {18, 25, 35, 255, 160, 80, 70, 1},  // OY (boy)
    {25, 35, 45, 255, 180, 90, 75, 1},  // AW (how)
    {15, 25, 40, 255, 200, 100, 80, 1}, // OW (go)
    {22, 30, 50, 255, 220, 110, 85, 1}, // AE (cat)

    // Add more phonemes as needed...
    // Consonants (many unvoiced)
    {0, 0, 0, 0, 0, 0, 30, 0},        // P
    {8, 12, 20, 120, 60, 30, 40, 1},  // B
    {0, 0, 0, 0, 0, 0, 35, 0},        // T
    {10, 15, 25, 140, 70, 35, 45, 1}, // D
    {0, 0, 0, 0, 0, 0, 40, 0},        // K
    {12, 18, 30, 160, 80, 40, 50, 1}, // G

    // Continue with more consonants...
    {5, 8, 15, 80, 40, 20, 25, 0},   // F
    {8, 12, 20, 120, 60, 30, 30, 1}, // V
    {3, 5, 10, 60, 30, 15, 20, 0},   // TH (thin)
    {6, 10, 18, 100, 50, 25, 25, 1}, // DH (this)
    {2, 4, 8, 40, 20, 10, 15, 0},    // S
    {5, 8, 15, 80, 40, 20, 20, 1},   // Z
    {4, 7, 12, 70, 35, 18, 18, 0},   // SH
    {7, 12, 20, 110, 55, 28, 25, 1}, // ZH
    {6, 10, 16, 90, 45, 23, 22, 0},  // HH

    // Nasals and liquids
    {15, 25, 40, 200, 100, 50, 60, 1}, // M
    {18, 30, 45, 220, 110, 55, 65, 1}, // N
    {20, 35, 50, 240, 120, 60, 70, 1}, // NG
    {25, 40, 60, 200, 100, 50, 75, 1}, // L
    {22, 35, 55, 180, 90, 45, 80, 1},  // R

    // Glides
    {12, 20, 35, 160, 80, 40, 50, 1}, // W
    {10, 18, 30, 140, 70, 35, 45, 1}, // Y

    // Affricates
    {4, 8, 15, 70, 35, 18, 30, 0},   // CH
    {8, 15, 25, 120, 60, 30, 35, 1}, // JH

    // Fill remaining slots with silence or variations
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0},
    {0, 0, 0, 0, 0, 0, 20, 0}};
