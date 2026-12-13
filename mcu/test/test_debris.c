/* test_debris.c -- self-checking test for debris_detector.c
 *
 * Same shape as fpga/tb/tb_debris.v: quiet noise background, one
 * injected impact transient, check the detector triggers on it and
 * doesn't false-trigger on the noise.
 */
#include "../src/common/debris_detector.h"
#include <stdio.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* small deterministic PRNG -- repeatability matters more than
 * statistical quality for this test */
static uint32_t rng_state = 12345;
static int32_t rng_uniform(int32_t lo, int32_t hi)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    uint32_t r = rng_state >> 8;
    return lo + (int32_t)(r % (uint32_t)(hi - lo + 1));
}

/* one sample of quiet background, plus the impact transient when
 * `since_spike` is in 0..3999 (same shape as the main test's spike) */
static int16_t lifecycle_sample(int since_spike)
{
    double v = 1000.0 + (double)rng_uniform(-100, 100);
    if (since_spike >= 0 && since_spike < 4000) {
        double t = (double)since_spike / 50000.0;
        v += 2000.0 * exp(-t * 50000.0 / 200.0) * sin(2.0 * M_PI * 1500.0 * t);
    }
    return (int16_t)v;
}

/* feed samples until event_ready, injecting a spike after `quiet`
 * samples; returns the number of samples fed, or -1 if no event */
static int lifecycle_until_event(debris_detector_t *d, int quiet)
{
    for (int i = 0; i < quiet + 4000; i++) {
        debris_detector_step(d, lifecycle_sample(i - quiet));
        if (d->event_ready)
            return i + 1;
    }
    return -1;
}

/* What happens after a capture: the frozen buffer must hold still,
 * an unclaimed event must be released after DEBRIS_READY_TIMEOUT
 * samples and counted as dropped (never freeze forever), and an ack
 * must re-arm so a second impact is captured. */
static int test_event_lifecycle(void)
{
    static debris_detector_t d;   /* ~3 kB buffer: keep it off the stack */
    debris_detector_init(&d);
    int errors = 0;

    if (lifecycle_until_event(&d, 8000) < 0) {
        printf("FAIL: lifecycle: first impact not captured\n");
        return 1;
    }

    /* frozen: new samples must not overwrite the capture */
    int16_t trig_before = debris_detector_read_buf(&d, DEBRIS_PRE_LEN);
    for (int i = 0; i < 2000; i++)
        debris_detector_step(&d, -5000);
    if (debris_detector_read_buf(&d, DEBRIS_PRE_LEN) != trig_before) {
        printf("FAIL: lifecycle: frozen capture changed while READY\n");
        errors++;
    }

    /* nobody acks: released by the ready timeout, counted as dropped */
    for (uint32_t i = 0; i < DEBRIS_READY_TIMEOUT && d.event_ready; i++)
        debris_detector_step(&d, lifecycle_sample(-1));
    if (d.event_ready || d.state != DEBRIS_S_ARMED || d.events_dropped != 1) {
        printf("FAIL: lifecycle: unclaimed event not auto-released "
               "(ready=%d state=%d dropped=%u)\n",
               d.event_ready, (int)d.state, d.events_dropped);
        errors++;
    }

    /* re-armed: a second impact is captured, and ack releases it */
    if (lifecycle_until_event(&d, 2000) < 0) {
        printf("FAIL: lifecycle: second impact not captured after auto-release\n");
        return errors + 1;
    }
    debris_detector_ack(&d);
    if (d.event_ready || d.state != DEBRIS_S_ARMED ||
        d.event_count != 2 || d.events_dropped != 1) {
        printf("FAIL: lifecycle: ack did not re-arm cleanly "
               "(ready=%d state=%d count=%u dropped=%u)\n",
               d.event_ready, (int)d.state, d.event_count, d.events_dropped);
        errors++;
    }

    /* ack while armed is a no-op */
    debris_detector_ack(&d);
    if (d.state != DEBRIS_S_ARMED || d.event_count != 2) {
        printf("FAIL: lifecycle: ack while armed changed state\n");
        errors++;
    }
    return errors;
}

int main(void)
{
    debris_detector_t d;
    debris_detector_init(&d);

    int errors = 0;
    const int32_t baseline = 1000;
    const int32_t SPIKE_AT = 20000;
    const double  SPIKE_AMP = 2000.0;
    const double  SPIKE_TAU_SAMPLES = 200.0;   /* 4ms @ 50ksps */
    const double  SPIKE_FREQ_HZ = 1500.0;
    const double  FS = 50000.0;

    bool triggered_early = false;
    int  trigger_sample = -1;

    for (int i = 0; i < 45000; i++) {
        int32_t noise = rng_uniform(-100, 100);
        double sample = (double)baseline + (double)noise;

        if (i >= SPIKE_AT && i < SPIKE_AT + 4000) {
            double t = (double)(i - SPIKE_AT) / FS;
            sample += SPIKE_AMP * exp(-t * FS / SPIKE_TAU_SAMPLES)
                      * sin(2.0 * M_PI * SPIKE_FREQ_HZ * t);
        }

        if (sample > 32767) sample = 32767;
        if (sample < -32768) sample = -32768;

        debris_detector_step(&d, (int16_t)sample);

        if (d.event_ready && trigger_sample < 0) {
            trigger_sample = i;
            if (i < SPIKE_AT) triggered_early = true;
        }
    }

    if (triggered_early) {
        printf("FAIL: false trigger before the injected impact\n");
        errors++;
    }
    if (trigger_sample < 0) {
        printf("FAIL: never triggered on the injected impact\n");
        errors++;
    } else if (trigger_sample < SPIKE_AT || trigger_sample > SPIKE_AT + 2000) {
        printf("FAIL: trigger at sample %d, expected shortly after %d\n",
               trigger_sample, SPIKE_AT);
        errors++;
    }
    if (d.events_dropped != 0) {
        printf("FAIL: %u events dropped (unexpected in this test)\n",
               d.events_dropped);
        errors++;
    }

    errors += test_event_lifecycle();

    /* the capture buffer should contain the impact's peak amplitude
     * somewhere around the trigger point (logical addr PRE_LEN) */
    if (trigger_sample >= 0) {
        int16_t peak = 0;
        for (uint16_t a = 0; a < DEBRIS_BUF_LEN; a++) {
            int16_t v = debris_detector_read_buf(&d, a);
            if (v > peak) peak = v;
        }
        if (peak < 1000) {
            printf("FAIL: captured buffer peak %d, expected a large impact amplitude\n",
                   peak);
            errors++;
        } else {
            printf("note: captured buffer peak = %d LSB\n", peak);
        }
    }

    if (errors == 0) {
        printf("TB_PASS: test_debris (trigger at sample %d, event_count=%u)\n",
               trigger_sample, d.event_count);
        return 0;
    } else {
        printf("TB_FAIL: test_debris (%d errors)\n", errors);
        return 1;
    }
}
