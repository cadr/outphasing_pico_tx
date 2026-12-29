// voice_tx.c - on-Pico voice transmit chain glue (see voice_tx.h).
#include "voice_tx.h"

#include "voice_ram.h"

bool vt_init(vt_t *t, const vw_const_t *c, uint32_t out_num, uint32_t out_den, bool lsb,
             double gain_b) {
    if (!vw_init(&t->vw, c, out_num, out_den)) return false;
    vw_set_taps(&t->vw, t->taps, VT_TAP_ROWS);
    vw_dec_init(&t->dec);
    vw_upshift_init(&t->up, &t->vw);
    va_init(&t->ang, lsb, gain_b);
    t->n_pcm = 0;
    t->n_out = 0;
    return true;
}

uint32_t VOICE_RAM_FUNC vt_feed(vt_t *t, const int16_t *pcm, uint32_t n, uint16_t *out) {
    if (n > VT_BLOCK) n = VT_BLOCK;
    uint32_t m = vw_dec_process(&t->dec, pcm, n, t->x11);
    uint32_t k = vw_process(&t->vw, t->x11, m, t->iq, VT_MAX_OUT);
    va_process(&t->ang, t->iq, k, &t->up, out);
    t->n_pcm += n;
    t->n_out += k;
    return k;
}
