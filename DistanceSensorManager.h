#include "daisy_seed.h"
#include "daisysp.h"

#include "./vl6180x/VL6180X_Sensor.h"

using namespace daisy;
using namespace daisy::seed;
using namespace daisysp;

#define TCAADDR 0x70

#define NUM_SENSORS 3

I2CHandle _i2c;

static constexpr I2CHandle::Config _i2c_config = {
    I2CHandle::Config::Peripheral::I2C_1,
    {
        {DSY_GPIOB, 8}, // SCL
        {DSY_GPIOB, 9}  // SDA
    },
    I2CHandle::Config::Speed::I2C_1MHZ};

class DistanceSensorManager
{
private:
    VL6180X_Sensor vl[NUM_SENSORS];
    DaisySeed *hw;
    bool isActive = false;
    uint8_t range = 0;
    int activeIndex = 0;

    // Per-sensor calibration. If a rod cannot reach full normalized range,
    // lower that sensor's max until its physical max maps to 1.0.
    float rangeMin_[NUM_SENSORS] = {MIN_RANGE, MIN_RANGE, MIN_RANGE};
    float rangeMax_[NUM_SENSORS] = {105.0f, MAX_RANGE, MAX_RANGE};

    void tcaselect(uint8_t i)
    {
        if (i > 7)
            return;

        uint8_t data = 1 << i;
        _i2c.TransmitBlocking(TCAADDR, &data, 1, 500);
    }

    void PrintAddresses()
    {
        hw->PrintLine("Scanning...");
        for (size_t i = 0; i < 8; i++)
        {
            tcaselect(i);
            int nDevices = 0;
            for (unsigned char address = 1; address < 127; address++)
            {
                if (address == TCAADDR)
                    continue;
                uint8_t testData = 0;
                I2CHandle::Result i2cResult = _i2c.TransmitBlocking(address, &testData, 1, 500);

                if (i2cResult == I2CHandle::Result::OK)
                {
                    int prAddress = (address < 16) ? 0 : address;
                    hw->PrintLine("I2C device found at address %x", prAddress);
                    nDevices++;
                }
            }
            // if (nDevices == 0)
            //     hw->PrintLine("No I2C devices found");
            // else
            //     hw->PrintLine("done");
        }
    }

public:
    DistanceSensorManager(){};
    ~DistanceSensorManager(){};
    void Init(DaisySeed *_hw)
    {
        hw = _hw;
        _i2c.Init(_i2c_config);
        if (DEBUG)
        {
            PrintAddresses();
        }

        for (size_t i = 0; i < NUM_SENSORS; i++)
        {
            tcaselect(i);
            // hw->PrintLine("Init sensor %d", i);
            vl[i].Init(_hw, &_i2c);
            vl[i].Begin();
            // if (!res)
            // {
            //     hw->PrintLine("Error setting up");
            // }
        }
    };
    uint8_t GetRange(int idx)
    {
        return vl[idx].GetRange();
    }
    float GetNormalizedRange(int idx)
    {
        if (idx < 0 || idx >= NUM_SENSORS)
            return 0.0f;

        float rawRange = vl[idx].GetAverageRange();
        float clampedRange = constrain(rawRange, rangeMin_[idx], rangeMax_[idx]);
        return mapf(clampedRange, rangeMin_[idx], rangeMax_[idx], 0.f, 1.f);
    }
    void SetCalibration(int idx, float minRange, float maxRange)
    {
        if (idx < 0 || idx >= NUM_SENSORS || maxRange <= minRange)
            return;

        rangeMin_[idx] = minRange;
        rangeMax_[idx] = maxRange;
    }
    void UpdateRanges()
    {
        tcaselect(activeIndex);
        vl[activeIndex].UpdateRange();
        activeIndex++;
        activeIndex = activeIndex % NUM_SENSORS;
    }
};
