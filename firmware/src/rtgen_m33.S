// rtgen_m33.S - Cortex-M33 version of rtgen_branch_segment() (rtgen.c).
//
// Same arguments and the same result bit for bit as the C kernel :
//   void rtgen_branch_segment_m33(const rtgen_entry_t *tab, uint16_t *out,
//                                 rtgen_seg_t s, uint32_t *e_io, uint32_t *l_io);
//   AAPCS: r0 = tab, r1 = out, r2 = s.a, r3 = s.b (8-byte struct in r2:r3),
//          [sp] = e_io, [sp + 4] = l_io.
//
// Cost model (calibrated on hardware):
//   cycles ~= max(issue + stalls, 0.96 x bus beats)
// issue = instructions + N per LDM of N registers (+2 per taken branch); beats =
// instruction words fetched + data accesses (code in SRAM shares the bus port with
// data); stalls = 1 each when an instruction uses, right after it was written,
//   * a UMULL result,
//   * a register as a shifted operand (add ..., rX, lsl #n),
//   * a register as a load/store base address (AGU),
//   * the last register loaded by an LDM/LDR.
// The order of the instructions avoids the stalls:
//   * `add r8, r9` fills the UMULL slot;
//   * `add r12, r11, r7, lsr #16` (tab + 64 + 16 L, now precomputed) sits
//     between the idx adc and the shifted add;
//   * the previous block's last store (`strh r3`, kept alive by using lr for i)
//     sits between the address add and the LDM;
//   * the stores after the LDM start with its first register.
// Model: issue 22.6, no stalls, beats 21.0 per block.
//
// Per block (2 windows, 80 samples, one branch):
//   {x2, phi} = tau * 80;  e += phi  -> carry c1;  i = x2 + c1
//   phi += lo(80 B);  x2 += hi(80 B) + c2;  e += phi -> c3;  idx = x2 + 4 i + c3
//   row = tab + 64 + 32 idx + 16 L;  3 words -> 5 halfwords; 16 L' = w2 >> 16.
//
// Registers in the loop:
//   r0  out (halfword pointer; +60 bytes per group of 3 blocks)
//   r1  e (EF error, biased)
//   r2, r4  x2 / phi, then r2, r3 = table words 0 and 1 (r3's upper half is
//          stored one block later)
//   r12 tab + 64 + 16 L     lr  i
//   r5  lo(80 B)    r6  hi(80 B) (0 or -1)
//   r7  table word 2 of the previous block: h4 | (16 L) << 16
//   r8  tau         r9  2 B          r10 80          r11 tab + 64

    .syntax unified
    .cpu cortex-m33
    .thumb

    // off: this block's offset from r0; pend: offset of the previous block's
    // pending h3 store (none for the first block); inc: advance r0 by a group first.
    // A halfword store, or with probe=1 a NOP of the same size (store-cost probe).
    .macro  RTGEN_STRH rt, off, probe
    .if \probe
    .if \off < 0
    nop.w
    .else
    nop
    .endif
    .else
    strh    \rt, [r0, #\off]
    .endif
    .endm

    .macro  RTGEN_BLOCK off, pend, inc=0, probe=0
    umull   r4, r2, r8, r10         // {x2, phi} = tau * 80
    .if \inc
    adds    r0, #60                 // next group of 3 blocks (flags: rewritten below)
    .endif
    add     r8, r9                  // tau += 2 B
    adds    r1, r1, r4              // e += phi
    adc     lr, r2, #0              // i = x2 + c1
    adds    r4, r4, r5              // phi += lo(80 B)
    adcs    r2, r6                  // x2 += hi(80 B) + c2
    adds    r1, r1, r4              // e += phi
    adc     r2, r2, lr, lsl #2      // idx = x2 + 4 i + c3
    add     r12, r11, r7, lsr #16   // tab + 64 + 16 L (upper half of the previous w2)
    add     r2, r12, r2, lsl #5     //   + 32 idx
    .ifnc   \pend, none
    RTGEN_STRH r3, \pend, \probe   // previous block's h3
    .endif
    ldm     r2, {r2, r3, r7}
    RTGEN_STRH r2, (\off + 0), \probe
    RTGEN_STRH r3, (\off + 8), \probe
    RTGEN_STRH r7, (\off + 16), \probe
    lsrs    r2, r2, #16
    lsrs    r3, r3, #16
    RTGEN_STRH r2, (\off + 4), \probe
    .endm

    // Blocks at r0 + 0, 20, 40; the previous group's last h3 is at r0 - 60 + 52.
    .macro  RTGEN_GROUP3 probe=0
    RTGEN_BLOCK 0, -8, 1, \probe
    RTGEN_BLOCK 20, 12, 0, \probe
    RTGEN_BLOCK 40, 32, 0, \probe
    .endm

    // The whole kernel body (probe=1: without its halfword stores).
    .macro  RTGEN_SEGMENT_BODY probe=0
    push    {r4-r11, lr}            // 9 words: stack arguments now at sp+36, sp+40
    add     r11, r0, #64            // tab + 64 (row 2 (idx + 2) at 32 idx from here)
    mov     r0, r1                  // out
    mov     r8, r2                  // tau
    movs    r4, #80
    mov     r10, r4
    smull   r5, r6, r3, r4          // 80 B, signed 64-bit
    lsls    r3, r3, #1
    mov     r9, r3                  // 2 B
    ldr     r4, [sp, #36]
    ldr     r1, [r4]                // e
    ldr     r4, [sp, #40]
    ldr     r7, [r4]                // L
    lsls    r7, r7, #20             // 16 L << 16 (as in a table word 2)

    RTGEN_BLOCK 0, none, 0, \probe // blocks 1-3 (r0 = out)
    RTGEN_BLOCK 20, 12, 0, \probe
    RTGEN_BLOCK 40, 32, 0, \probe
    .rept   9                       // blocks 4-30
    RTGEN_GROUP3 \probe
    .endr
    RTGEN_BLOCK 0, -8, 1, \probe   // blocks 31, 32
    RTGEN_BLOCK 20, 12, 0, \probe
    RTGEN_STRH r3, 32, \probe      // block 32's h3

    ldr     r4, [sp, #36]
    str     r1, [r4]                // e
    lsrs    r7, r7, #20
    ldr     r4, [sp, #40]
    str     r7, [r4]                // L
    pop     {r4-r11, pc}
    .endm

    .section .time_critical.rtgen_m33, "ax", %progbits
    .align 2
    .global rtgen_branch_segment_m33
    .type rtgen_branch_segment_m33, %function
    .thumb_func
rtgen_branch_segment_m33:
    RTGEN_SEGMENT_BODY 0
    .size rtgen_branch_segment_m33, . - rtgen_branch_segment_m33

// ---------------------------------------------------------------------------
// rtgen_branch_runs_m33: rtgen_branch_runs (rtgen.c), the large-offset variant.
//   void rtgen_branch_runs_m33(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
//                              uint32_t *e_io, uint32_t *l_io, const rtgen_wrap_t *w);
//   [sp] = e_io, [sp + 4] = l_io, [sp + 8] = w = {runs, step}.
// The block of the unrolled kernel (same instructions and schedule, i in lr,
// the previous block's h3 stored in the LDM slot) in a loop of 16 blocks (r0 += 320
// in block 0, stores at r0 + 20 k). A run of n blocks enters the loop at block
// (16 - n % 16) % 16 (TBH) with r0 = out - 20 (16 - n % 16); the pass ends when r0
// reaches the run's last pass base, kept on the stack. Run r starts with
// tau -= step. The first block of the segment is peeled (no previous h3); the last
// h3 is stored after the last run. A zero run byte ends the segment (guard).
// Stack after `sub sp, #16`: [sp] step, [sp + 4] runs left, [sp + 8] end base,
// [sp + 12] scratch; the arguments move to sp + 52, 56, 60.

    .macro  RTGEN_RUN_BLOCK k
    umull   r4, r2, r8, r10         // {x2, phi} = tau * 80
    .if \k == 0
    add     r0, r0, #320            // next pass of 16 blocks
    .endif
    add     r8, r9                  // tau += 2 B
    adds    r1, r1, r4              // e += phi
    adc     lr, r2, #0              // i = x2 + c1
    adds    r4, r4, r5              // phi += lo(80 B)
    adcs    r2, r6                  // x2 += hi(80 B) + c2
    adds    r1, r1, r4              // e += phi
    adc     r2, r2, lr, lsl #2      // idx = x2 + 4 i + c3
    add     r12, r11, r7, lsr #16   // tab + 64 + 16 L
    add     r2, r12, r2, lsl #5     //   + 32 idx
    strh    r3, [r0, #(20 * \k - 8)]   // previous block's h3
    ldm     r2, {r2, r3, r7}
    strh    r2, [r0, #(20 * \k)]
    strh    r3, [r0, #(20 * \k + 8)]
    strh    r7, [r0, #(20 * \k + 16)]
    lsrs    r2, r2, #16
    lsrs    r3, r3, #16
    strh    r2, [r0, #(20 * \k + 4)]
    .endm

    .align 2
    .global rtgen_branch_runs_m33
    .type rtgen_branch_runs_m33, %function
    .thumb_func
rtgen_branch_runs_m33:
    push    {r4-r11, lr}            // stack arguments now at sp+36, sp+40, sp+44
    add     r11, r0, #64
    mov     r0, r1
    mov     r8, r2
    movs    r4, #80
    mov     r10, r4
    smull   r5, r6, r3, r4          // 80 B, signed 64-bit
    lsls    r3, r3, #1
    mov     r9, r3                  // 2 B
    ldr     r4, [sp, #36]
    ldr     r1, [r4]                // e
    ldr     r4, [sp, #40]
    ldr     r7, [r4]                // L
    lsls    r7, r7, #20             // 16 L << 16
    ldr     r4, [sp, #44]           // w
    ldr     r2, [r4, #4]            // step
    ldr     r12, [r4]               // runs
    sub     sp, #16
    str     r2, [sp]
    ands    r4, r12, #0xFF          // n0
    beq     8f                      // zero first run: nothing to render
    lsr     r12, r12, #8
    str     r12, [sp, #4]
    str     r4, [sp, #12]
    // Block 1 (peeled: no previous h3), at r0 = out.
    umull   r4, r2, r8, r10
    add     r8, r9
    adds    r1, r1, r4
    adc     lr, r2, #0
    adds    r4, r4, r5
    adcs    r2, r6
    adds    r1, r1, r4
    adc     r2, r2, lr, lsl #2
    add     r12, r11, r7, lsr #16
    add     r2, r12, r2, lsl #5
    ldr     r4, [sp, #12]           // n0 (AGU slot)
    ldm     r2, {r2, r3, r7}
    strh    r2, [r0, #0]
    strh    r3, [r0, #8]
    strh    r7, [r0, #16]
    lsrs    r2, r2, #16
    lsrs    r3, r3, #16
    strh    r2, [r0, #4]
    adds    r0, #20                 // out of the next block
    subs    r4, r4, #1              // rest of run 0
    bne     3f
2:  ldr     r2, [sp, #4]            // next run
    ands    r4, r2, #0xFF
    beq     7f                      // done
    lsrs    r2, r2, #8
    str     r2, [sp, #4]
    ldr     r2, [sp]
    sub     r8, r8, r2              // tau -= step
3:  add     r2, r4, r4, lsl #2      // r4 = n >= 1 blocks from r0 = out:
    add     r2, r0, r2, lsl #2      //   end base = out + 20 n - 320
    sub     r2, r2, #320
    str     r2, [sp, #8]
    and     r12, r4, #15
    rsb     r2, r12, #16
    add     r2, r2, r2, lsl #2
    sub     r0, r0, r2, lsl #2      // r0 = out - 20 (16 - n % 16)
    tbh     [pc, r12, lsl #1]
4:  .hword  (10f - 4b) / 2, (25f - 4b) / 2, (24f - 4b) / 2, (23f - 4b) / 2
    .hword  (22f - 4b) / 2, (21f - 4b) / 2, (20f - 4b) / 2, (19f - 4b) / 2
    .hword  (18f - 4b) / 2, (17f - 4b) / 2, (16f - 4b) / 2, (15f - 4b) / 2
    .hword  (14f - 4b) / 2, (13f - 4b) / 2, (12f - 4b) / 2, (11f - 4b) / 2
10: RTGEN_RUN_BLOCK 0
11: RTGEN_RUN_BLOCK 1
12: RTGEN_RUN_BLOCK 2
13: RTGEN_RUN_BLOCK 3
14: RTGEN_RUN_BLOCK 4
15: RTGEN_RUN_BLOCK 5
16: RTGEN_RUN_BLOCK 6
17: RTGEN_RUN_BLOCK 7
18: RTGEN_RUN_BLOCK 8
19: RTGEN_RUN_BLOCK 9
20: RTGEN_RUN_BLOCK 10
21: RTGEN_RUN_BLOCK 11
22: RTGEN_RUN_BLOCK 12
23: RTGEN_RUN_BLOCK 13
24: RTGEN_RUN_BLOCK 14
25: RTGEN_RUN_BLOCK 15
    ldr     r12, [sp, #8]
    cmp     r0, r12
    bne     10b
    add     r0, r0, #320            // out of the next block
    b       2b
7:  strh    r3, [r0, #-8]           // last block's h3
8:  add     sp, #16
    ldr     r4, [sp, #36]
    str     r1, [r4]                // e
    lsrs    r7, r7, #20
    ldr     r4, [sp, #40]
    str     r7, [r4]                // L
    pop     {r4-r11, pc}
    .size rtgen_branch_runs_m33, . - rtgen_branch_runs_m33

// ---------------------------------------------------------------------------
// rtgen_pair_m33: rtgen_pair (rtgen.c), both branches of a segment in one pass.
//   void rtgen_pair_m33(const rtgen_entry_t *tab, uint32_t *out, rtgen_pair_t *p);
// Bit for bit the same as rtgen_branch_segment / rtgen_branch_runs on each branch
// (the branches are independent; only the stores are shared). Per block and branch,
// on the 64-bit accumulator {t : e}:
//   t = 0;  {t : e} += tau * 80 (UMLAL)       -> e += phi, t = i = x2 + c1
//   t <<= 2 (4 i);  {t : e} += 80 B (SMLAL)   -> the second window's phase step
//   {t : e} += tau * 80 (UMLAL)               -> e += phi + lo(80 B), t = idx
// The 64-bit sum e + 4 i 2^32 + 80 B + 80 tau has the same carries as the order of RTGEN_BLOCK
// (e + phi, then + phi + 80 B, x2 + hi(80 B) unreduced), so e and idx are exact.
//   row = Lp + 32 idx, Lp = tab + 64 + 16 L = word 3 of the previous row
//   (rtgen_link_table);  tau += 2 B.
// Words 0..2 of the two rows are packed into the 5 output words (PKHBT/PKHTB) and
// stored as words: per block 8 loads, 5 packs and 5 stores for both branches, where
// the single-branch kernels need 2 x (3 loads + 5 halfword stores).
// Runs (p->runs, ended by n == 0): before run r, tau_a -= sub_a, tau_b -= sub_b.
// A run of n blocks enters a 16-block loop at block f = (16 - n % 16) % 16 (TBH)
// with r0 = out - 20 (f % 4); r0 += 80 before blocks 4, 8, 12 and at the loop end
// (16-bit stores at offsets 0..76); the loop ends at out + 20 n.
// Registers in the loop:
//   r0 out   r1, r2  t / row of branch a, b   r3, r4  table words   r5 80, then the
//   packed word   r6, r7  Lp of a, b   r8, r9  e of a, b   r10, r11  tau of a, b
//   r12, lr  B of a, b
// Stack after `sub sp, #16`: [0] end of the run, [4] next run, [8] p, [12] tab + 64.

    .macro  RTGEN_PAIR_BLOCK k
    movs    r5, #80
    movs    r2, #0                  // (r1 = 0 from the previous block)
    umlal   r8, r1, r10, r5         // {i_a : e_a} += tau_a * 80
    umlal   r9, r2, r11, r5
    lsls    r1, r1, #2              // 4 i
    lsls    r2, r2, #2
    smlal   r8, r1, r12, r5         // {4 i_a : e_a} += 80 B_a
    smlal   r9, r2, lr, r5
    umlal   r8, r1, r10, r5         // {idx_a : e_a} += tau_a * 80
    umlal   r9, r2, r11, r5
    add     r10, r10, r12, lsl #1   // tau_a += 2 B_a
    add     r11, r11, lr, lsl #1
    add     r1, r6, r1, lsl #5      // row a
    add     r2, r7, r2, lsl #5      // row b
    ldr     r3, [r1]                // h1a | h0a
    ldr     r4, [r2]                // h1b | h0b
    ldr     r6, [r1, #12]           // next Lp a
    pkhbt   r5, r3, r4, lsl #16     // h0b | h0a
    pkhtb   r4, r4, r3, asr #16     // h1b | h1a
    str     r5, [r0, #(20 * \k)]
    str     r4, [r0, #(20 * \k + 4)]
    ldr     r3, [r1, #4]
    ldr     r4, [r2, #4]
    ldr     r7, [r2, #12]           // next Lp b
    pkhbt   r5, r3, r4, lsl #16
    pkhtb   r4, r4, r3, asr #16
    str     r5, [r0, #(20 * \k + 8)]
    str     r4, [r0, #(20 * \k + 12)]
    ldr     r3, [r1, #8]
    ldr     r4, [r2, #8]
    movs    r1, #0                  // (spacer before the pack; t_a of the next block)
    pkhbt   r5, r3, r4, lsl #16     // h4b | h4a
    str     r5, [r0, #(20 * \k + 16)]
    .endm

    .align 2
    .global rtgen_pair_m33
    .type rtgen_pair_m33, %function
    .thumb_func
rtgen_pair_m33:
    push    {r4-r11, lr}
    sub     sp, #16
    adds    r0, #64
    strd    r2, r0, [sp, #8]        // p, tab + 64
    ldr     r3, [r2, #32]           // runs
    str     r3, [sp, #4]
    ldm     r2, {r6, r7, r8, r9, r10, r11, r12, lr}   // l_a, l_b, e_a, e_b, a_a, a_b, b_a, b_b
    add     r6, r0, r6, lsl #4      // Lp a
    add     r7, r0, r7, lsl #4
    mov     r0, r1                  // out
1:  ldr     r3, [sp, #4]            // next run
    ldm     r3!, {r1, r2, r4}       // n, sub_a, sub_b
    cmp     r1, #0
    beq     9f
    str     r3, [sp, #4]
    sub     r10, r10, r2
    sub     r11, r11, r4
    add     r3, r1, r1, lsl #2      // end = out + 20 n
    add     r3, r0, r3, lsl #2
    str     r3, [sp, #0]
    rsb     r1, r1, #0
    and     r3, r1, #15             // first block in the loop: (16 - n % 16) % 16
    and     r1, r1, #3
    add     r1, r1, r1, lsl #2
    sub     r0, r0, r1, lsl #2      // out - 20 (first % 4)
    movs    r1, #0                  // t_a of the first block
    tbh     [pc, r3, lsl #1]
2:  .hword  (10f - 2b) / 2, (11f - 2b) / 2, (12f - 2b) / 2, (13f - 2b) / 2
    .hword  (14f - 2b) / 2, (15f - 2b) / 2, (16f - 2b) / 2, (17f - 2b) / 2
    .hword  (18f - 2b) / 2, (19f - 2b) / 2, (20f - 2b) / 2, (21f - 2b) / 2
    .hword  (22f - 2b) / 2, (23f - 2b) / 2, (24f - 2b) / 2, (25f - 2b) / 2
10: RTGEN_PAIR_BLOCK 0
11: RTGEN_PAIR_BLOCK 1
12: RTGEN_PAIR_BLOCK 2
13: RTGEN_PAIR_BLOCK 3
    adds    r0, #80
14: RTGEN_PAIR_BLOCK 0
15: RTGEN_PAIR_BLOCK 1
16: RTGEN_PAIR_BLOCK 2
17: RTGEN_PAIR_BLOCK 3
    adds    r0, #80
18: RTGEN_PAIR_BLOCK 0
19: RTGEN_PAIR_BLOCK 1
20: RTGEN_PAIR_BLOCK 2
21: RTGEN_PAIR_BLOCK 3
    adds    r0, #80
22: RTGEN_PAIR_BLOCK 0
23: RTGEN_PAIR_BLOCK 1
24: RTGEN_PAIR_BLOCK 2
25: RTGEN_PAIR_BLOCK 3
    ldr     r3, [sp, #0]
    adds    r0, #80
    cmp     r0, r3
    bne     10b
    b       1b
9:  ldrd    r3, r4, [sp, #8]        // p, tab + 64
    subs    r6, r6, r4
    lsrs    r6, r6, #4
    subs    r7, r7, r4
    lsrs    r7, r7, #4
    stm     r3, {r6, r7, r8, r9}    // l_a, l_b, e_a, e_b
    add     sp, #16
    pop     {r4-r11, pc}
    .size rtgen_pair_m33, . - rtgen_pair_m33
