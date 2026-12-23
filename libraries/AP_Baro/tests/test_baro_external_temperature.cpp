#include <AP_gtest.h>

#include <AP_Baro/AP_Baro.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// a DroneCAN barometer sends its (often warm) temperature many times a second.
// It must not replace the temperature a script reads from an outside air probe
TEST(AP_Baro, script_temperature_wins_over_dronecan)
{
    AP_Baro baro;
    float temperature = 0;

    EXPECT_FALSE(baro.get_measured_air_temperature(temperature));

    hal.scheduler->delay(10);
    baro.set_dronecan_temperature(24);
    EXPECT_TRUE(baro.get_measured_air_temperature(temperature));
    EXPECT_FLOAT_EQ(temperature, 24);

    baro.set_external_temperature(10);
    baro.set_dronecan_temperature(24);
    EXPECT_TRUE(baro.get_measured_air_temperature(temperature));
    EXPECT_FLOAT_EQ(temperature, 10);
    EXPECT_FLOAT_EQ(baro.get_external_temperature(0), 10);
}

AP_GTEST_MAIN()
