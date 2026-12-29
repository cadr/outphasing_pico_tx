// mic_proc.c - see mic_proc.h. Pure C; mp_process runs in the microphone
// pump on core 0 (thread mode) from SRAM, after every .time_critical kernel (voice_ram.h).
#include "mic_proc.h"

#include "voice_ram.h"

void mp_init(mp_t *m, bool open) {
    m->last = 2048;
    m->primed = false;
    m->dc = 0;
    m->gain = m->target = open ? MP_UNITY : 0;
    m->errors = m->clips = 0;
    m->peak = 0;
    m->sumsq = 0;
    m->nmeter = 0;
    m->peak_hold = 0;
    m->n = 0;
}

// Per sample: error hold; rail count; y = code<<16 - dc (Q16), dc += y >> MP_DC_SHIFT
// (arithmetic shifts); v = y >> 12 (= (code - dc) x 16) saturated to
// int16 (a saturation counts as a clip, once per sample); meter on v; gate gain ramps
// by MP_UNITY / MP_RAMP_N per sample towards its target; out = (v gain) >> 15.
//
// Speed (it runs for every ADC sample): the rings are walked in contiguous
// runs (no per-sample masking), and while the gate is settled (gain == target, the
// normal case) a loop without the ramp is used, with out = v (open) or 0 (closed).
// The DMA never writes the entries being read (the reader only takes written ones),
// so the input is read through a plain pointer.
#define MP_SAMPLE_HEAD()                                                                 \
    uint32_t r = src[k];                                                                 \
    uint32_t e = r >> 15;                                                                \
    errors += e;                                                                         \
    uint32_t code = e ? last : (r & ADCM_CODE_MAX);                                      \
    last = code;                                                                         \
    int32_t y = (int32_t)(code << 16) - dc;                                              \
    dc += y >> MP_DC_SHIFT;                                                              \
    int32_t v = y >> 12;                                                                 \
    uint32_t clip = (code - 1u) >= ADCM_CODE_MAX - 1u;   /* code 0 or 4095 */            \
    if (v > 32767) { v = 32767; clip = 1u; }                                             \
    else if (v < -32768) { v = -32768; clip = 1u; }                                      \
    clips += clip;                                                                       \
    uint32_t a = (uint32_t)(v < 0 ? -v : v);                                             \
    peak = a > peak ? a : peak;                                                          \
    sumsq += (uint64_t)((int64_t)v * v);

uint32_t VOICE_RAM_FUNC mp_process(mp_t *m, const volatile uint16_t *in, uint32_t imask, uint32_t ird,
                                   int16_t *out, uint32_t omask, uint32_t owr, uint32_t n) {
    uint32_t last = m->last, errors = m->errors, clips = m->clips, peak = m->peak;
    int32_t dc = m->dc, gain = m->gain;
    const int32_t target = m->target, step = (MP_UNITY + (int32_t)MP_RAMP_N - 1) / (int32_t)MP_RAMP_N;
    uint64_t sumsq = m->sumsq;
    const uint16_t *ring = (const uint16_t *)(uintptr_t)in;
    if (!m->primed && n) {
        for (uint32_t k = 0; k < n; ++k) {           // the first good code sets the DC
            uint32_t r = ring[(ird + k) & imask];
            if (!(r & ADCM_FIFO_ERR_BIT)) {
                dc = (int32_t)((r & ADCM_CODE_MAX) << 16);
                last = r & ADCM_CODE_MAX;
                m->primed = true;
                break;
            }
        }
    }
    uint32_t done = 0;
    while (done < n) {
        uint32_t i0 = (ird + done) & imask, o0 = (owr + done) & omask;
        uint32_t run = n - done;
        if (run > imask + 1u - i0) run = imask + 1u - i0;
        if (run > omask + 1u - o0) run = omask + 1u - o0;
        const uint16_t *src = ring + i0;
        int16_t *dst = out + o0;
        if (gain == target && gain == MP_UNITY) {
            for (uint32_t k = 0; k < run; ++k) { MP_SAMPLE_HEAD() dst[k] = (int16_t)v; }
        } else if (gain == target && gain == 0) {
            for (uint32_t k = 0; k < run; ++k) { MP_SAMPLE_HEAD() dst[k] = 0; }
        } else {
            for (uint32_t k = 0; k < run; ++k) {
                MP_SAMPLE_HEAD()
                if (gain != target) {
                    if (gain < target) { gain += step; if (gain > target) gain = target; }
                    else { gain -= step; if (gain < target) gain = target; }
                }
                dst[k] = (int16_t)((v * gain) >> 15);
            }
        }
        done += run;
    }
    m->last = (uint16_t)last;
    m->errors = errors;
    m->clips = clips;
    m->peak = peak;
    if (peak > m->peak_hold) m->peak_hold = peak;
    m->dc = dc;
    m->gain = gain;
    m->sumsq = sumsq;
    m->nmeter += n;
    m->n += n;
    return n;
}
