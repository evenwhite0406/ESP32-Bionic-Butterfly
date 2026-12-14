#include "battery_guard.h"

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

static void qualify(battery_guard_t *guard, uint32_t first_ms)
{
    battery_guard_init(guard);
    battery_guard_add_sample(guard, first_ms, true, 8000);
    battery_guard_add_sample(guard, first_ms + 100U, true, 8000);
    battery_guard_add_sample(guard, first_ms + 200U, true, 8000);
}

int test_startup_and_inclusive_voltage_limits(void)
{
    battery_guard_t guard;
    battery_guard_init(&guard);
    CHECK(!battery_guard_is_ready(&guard, 0));
    battery_guard_add_sample(&guard, 0, true, 7000);
    CHECK(!battery_guard_is_ready(&guard, 0));
    battery_guard_add_sample(&guard, 100, true, 8600);
    CHECK(!battery_guard_is_ready(&guard, 100));
    battery_guard_add_sample(&guard, 200, true, 8000);
    CHECK(battery_guard_is_ready(&guard, 200));
    return 0;
}

int test_invalid_sample_interrupts_startup(void)
{
    const int voltages[] = {6999, 8601, 8000};
    for (unsigned i = 0; i < 3; i++) {
        battery_guard_t guard;
        battery_guard_init(&guard);
        battery_guard_add_sample(&guard, 0, true, 8000);
        battery_guard_add_sample(&guard, 100, true, 8000);
        battery_guard_add_sample(&guard, 200, i != 2, voltages[i]);
        CHECK(!battery_guard_is_ready(&guard, 200));
        battery_guard_add_sample(&guard, 300, true, 8000);
        battery_guard_add_sample(&guard, 400, true, 8000);
        CHECK(!battery_guard_is_ready(&guard, 400));
        battery_guard_add_sample(&guard, 500, true, 8000);
        CHECK(battery_guard_is_ready(&guard, 500));
    }
    return 0;
}

int test_one_or_two_anomalies_and_normal_reset(void)
{
    const int voltages[] = {6999, 8601, 8000};
    for (unsigned i = 0; i < 3; i++) {
        battery_guard_t guard;
        qualify(&guard, 0);
        CHECK(battery_guard_is_ready(&guard, 200));
        battery_guard_add_sample(&guard, 300, i != 2, voltages[i]);
        CHECK(battery_guard_is_ready(&guard, 300));
        battery_guard_add_sample(&guard, 400, true, 8000);
        CHECK(battery_guard_is_ready(&guard, 400));
        battery_guard_add_sample(&guard, 500, i != 2, voltages[i]);
        battery_guard_add_sample(&guard, 600, i != 2, voltages[i]);
        CHECK(battery_guard_is_ready(&guard, 600));
        battery_guard_add_sample(&guard, 700, true, 8000);
        battery_guard_add_sample(&guard, 800, i != 2, voltages[i]);
        battery_guard_add_sample(&guard, 900, i != 2, voltages[i]);
        CHECK(battery_guard_is_ready(&guard, 900));
        battery_guard_add_sample(&guard, 1000, i != 2, voltages[i]);
        CHECK(!battery_guard_is_ready(&guard, 1000));
    }
    return 0;
}

int test_mixed_anomalies_and_interrupted_recovery(void)
{
    battery_guard_t guard;
    qualify(&guard, 0);
    battery_guard_add_sample(&guard, 300, true, 6999);
    CHECK(battery_guard_is_ready(&guard, 300));
    battery_guard_add_sample(&guard, 400, true, 8601);
    CHECK(battery_guard_is_ready(&guard, 400));
    battery_guard_add_sample(&guard, 500, false, 8000);
    CHECK(!battery_guard_is_ready(&guard, 500));
    battery_guard_add_sample(&guard, 600, true, 8000);
    battery_guard_add_sample(&guard, 700, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 700));
    battery_guard_add_sample(&guard, 800, false, 8000);
    battery_guard_add_sample(&guard, 900, true, 8000);
    battery_guard_add_sample(&guard, 1000, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 1000));
    battery_guard_add_sample(&guard, 1100, true, 8000);
    CHECK(battery_guard_is_ready(&guard, 1100));
    return 0;
}

int test_sample_age_boundary_and_reconfirmation(void)
{
    battery_guard_t guard;
    qualify(&guard, 0);
    CHECK(battery_guard_is_ready(&guard, 700));
    CHECK(!battery_guard_is_ready(&guard, 701));
    battery_guard_add_sample(&guard, 702, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 702));
    battery_guard_add_sample(&guard, 802, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 802));
    battery_guard_add_sample(&guard, 902, true, 8000);
    CHECK(battery_guard_is_ready(&guard, 902));
    return 0;
}

int test_stale_startup_samples_are_discarded(void)
{
    battery_guard_t guard;
    battery_guard_init(&guard);
    battery_guard_add_sample(&guard, 0, true, 8000);
    battery_guard_add_sample(&guard, 100, true, 8000);
    battery_guard_add_sample(&guard, 601, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 601));
    battery_guard_add_sample(&guard, 701, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 701));
    battery_guard_add_sample(&guard, 801, true, 8000);
    CHECK(battery_guard_is_ready(&guard, 801));
    return 0;
}

int test_uint32_clock_wrap(void)
{
    battery_guard_t guard;
    qualify(&guard, UINT32_MAX - 150U);
    CHECK(battery_guard_is_ready(&guard, 49));
    CHECK(battery_guard_is_ready(&guard, 549));
    CHECK(!battery_guard_is_ready(&guard, 550));
    battery_guard_add_sample(&guard, 551, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 551));
    battery_guard_add_sample(&guard, 651, true, 8000);
    CHECK(!battery_guard_is_ready(&guard, 651));
    battery_guard_add_sample(&guard, 751, true, 8000);
    CHECK(battery_guard_is_ready(&guard, 751));

    qualify(&guard, UINT32_MAX - 450U);
    battery_guard_add_sample(&guard, UINT32_MAX - 100U, false, 8000);
    CHECK(battery_guard_is_ready(&guard, UINT32_MAX - 100U));
    battery_guard_add_sample(&guard, 0, true, 6999);
    CHECK(battery_guard_is_ready(&guard, 0));
    battery_guard_add_sample(&guard, 100, true, 8601);
    CHECK(!battery_guard_is_ready(&guard, 100));
    return 0;
}
