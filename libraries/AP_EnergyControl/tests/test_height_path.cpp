#include <AP_gtest.h>

// only Plane builds this library, so it isn't in the common libraries that
// tests link to
#include <AP_EnergyControl/AP_HeightPath.cpp>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_ENERGYCONTROL_ENABLED

static const uint8_t N = AP_HeightPath::max_points;
static const float SPACING = 75.0f;
static const AP_HeightPath::Limits LIMITS {
    25.0f,      // ground speed
    3.0f,       // climb rate
    2.5f,       // sink rate
    1.0f,       // vertical acceleration
    300.0f,     // smoothing
    3.0f,       // margin
    400.0f,     // smoothing for the throttle
    4.0f,       // band for the throttle
};

/*
  What must be true of every plan, away from the ends. The curve through the
  points passes a little below a crest, by accel * (time between points)^2 / 8,
  and the last smoothing can take the throttle's path that far outside its
  band, and more where the path never stops curving
 */
static void check(const AP_HeightPath &path, const float *wanted)
{
    const float dip = LIMITS.accel * sq(SPACING / LIMITS.ground_speed) / 8;
    for (float x = 6 * SPACING; x < (N - 7) * SPACING; x += 10.0f) {
        const auto p = path.at(x, LIMITS.ground_speed);
        const uint8_t i = x / SPACING;
        const float ground = wanted[i] + (wanted[i + 1] - wanted[i]) * (x / SPACING - i);
        EXPECT_GT(p.height, ground - LIMITS.margin - dip - 0.05f);
        EXPECT_LT(p.climb_rate, LIMITS.climb_rate + 0.05f);
        EXPECT_GT(p.climb_rate, -LIMITS.sink_rate - 0.05f);
        EXPECT_LT(fabsf(p.accel), 1.3f * LIMITS.accel);
        EXPECT_LT(fabsf(p.energy_height - p.height), LIMITS.energy_band + 4 * dip);
    }
}

TEST(HeightPath, Level)
{
    float wanted[N];
    for (auto &w : wanted) {
        w = 100.0f;
    }
    AP_HeightPath path;
    path.plan(wanted, N, SPACING, LIMITS);
    ASSERT_TRUE(path.valid());
    check(path, wanted);
    const auto p = path.at(2000.0f, LIMITS.ground_speed);
    EXPECT_NEAR(p.height, 100.0f, 0.01f);
    EXPECT_NEAR(p.climb_rate, 0.0f, 0.01f);
    EXPECT_NEAR(p.energy_height, 100.0f, 0.01f);
}

// a slope that can be flown is followed at its climb rate and never late. The
// allowance for rounding crests puts the path a second or so early
TEST(HeightPath, Slope)
{
    float wanted[N];
    for (uint8_t i = 0; i < N; i++) {
        wanted[i] = 0.08f * i * SPACING;
    }
    AP_HeightPath path;
    path.plan(wanted, N, SPACING, LIMITS);
    check(path, wanted);
    for (float x = 1000.0f; x < 4000.0f; x += 100.0f) {
        const auto p = path.at(x, LIMITS.ground_speed);
        const float climb = 0.08f * LIMITS.ground_speed;
        EXPECT_GT(p.height, 0.08f * x - 0.1f);
        EXPECT_LT(p.height, 0.08f * x + sq(climb) / (2 * LIMITS.accel) + 0.1f);
        EXPECT_NEAR(p.climb_rate, climb, 0.02f);
    }
}

// a cliff too steep to climb: the climb starts early and clears the top
TEST(HeightPath, Cliff)
{
    float wanted[N];
    for (uint8_t i = 0; i < N; i++) {
        wanted[i] = i < 40 ? 0.0f : 200.0f;
    }
    AP_HeightPath path;
    path.plan(wanted, N, SPACING, LIMITS);
    check(path, wanted);
    // 200 m at 3 m/s takes 1670 m at 25 m/s
    EXPECT_GT(path.at(40 * SPACING, LIMITS.ground_speed).height, 196.0f);
    EXPECT_NEAR(path.at(40 * SPACING - 900.0f, LIMITS.ground_speed).climb_rate, LIMITS.climb_rate, 0.05f);
    EXPECT_NEAR(path.at(40 * SPACING - 2400.0f, LIMITS.ground_speed).height, 0.0f, 1.0f);
}

// map noise is averaged out, by no more than the margin
TEST(HeightPath, Noise)
{
    float wanted[N];
    for (uint8_t i = 0; i < N; i++) {
        wanted[i] = 50.0f + (i % 2 ? 1.5f : -1.5f);
    }
    AP_HeightPath path;
    path.plan(wanted, N, SPACING, LIMITS);
    check(path, wanted);
    for (float x = 1000.0f; x < 4000.0f; x += 50.0f) {
        const auto p = path.at(x, LIMITS.ground_speed);
        EXPECT_NEAR(p.height, 50.0f, 1.0f);
        EXPECT_NEAR(p.climb_rate, 0.0f, 0.2f);
        EXPECT_NEAR(p.energy_rate, 0.0f, 0.1f);
    }
}

// hills in and beyond what can be flown keep every limit
TEST(HeightPath, Hills)
{
    for (float size = 5.0f; size < 200.0f; size *= 2.0f) {
        for (float length = 700.0f; length < 6000.0f; length *= 1.7f) {
            float wanted[N];
            for (uint8_t i = 0; i < N; i++) {
                wanted[i] = size * sinf(2.0f * M_PI * i * SPACING / length) + 0.3f * size * sinf(5.1f * M_PI * i * SPACING / length);
            }
            AP_HeightPath path;
            path.plan(wanted, N, SPACING, LIMITS);
            check(path, wanted);
        }
    }
}

// too few points is no plan
TEST(HeightPath, TooShort)
{
    const float wanted[3] {};
    AP_HeightPath path;
    path.plan(wanted, 3, SPACING, LIMITS);
    EXPECT_FALSE(path.valid());
    EXPECT_FLOAT_EQ(path.at(10.0f, 25.0f).height, 0.0f);
}

#endif  // AP_ENERGYCONTROL_ENABLED

AP_GTEST_MAIN()
