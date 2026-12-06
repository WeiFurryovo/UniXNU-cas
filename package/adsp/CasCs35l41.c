/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "CasCs35l41.h"

typedef struct {CasCs35Step *p; unsigned n;} Seq;
static void wr(Seq *s, uint32_t reg, uint32_t val) {if (s->n < CAS_CS35_MAX_STEPS) s->p[s->n++] = (CasCs35Step){Cs35l41Write, reg, 0, val};}
static void up(Seq *s, uint32_t reg, uint32_t mask, uint32_t val) {if (s->n < CAS_CS35_MAX_STEPS) s->p[s->n++] = (CasCs35Step){Cs35l41Update, reg, mask, val & mask};}
static void ms(Seq *s, uint32_t delay) {if (s->n < CAS_CS35_MAX_STEPS) s->p[s->n++] = (CasCs35Step){Cs35l41DelayMs, 0, 0, delay};}

typedef struct {
    uint32_t reg;
    uint8_t shift;
    uint8_t size;
} OtpField;

/* Stock audio_cs35l41.ko otp_map_1 (100 entries; bit_offset=16, word_offset=2).
 * otp_map_2 (OTPID 6/8) is identical except entry 93 is {0x04000u, 11u, 1u} instead of {0x00000u, 0u, 1u}. */
static const OtpField kOtpMap[100] = {
    {0x02030u,  0u,  4u}, {0x02030u,  7u,  1u}, {0x0208cu, 24u,  6u}, {0x02090u, 14u,  4u},
    {0x02090u, 10u,  4u}, {0x0300cu, 11u,  4u}, {0x0394cu, 23u,  2u}, {0x03950u,  0u,  7u},
    {0x03950u,  8u,  7u}, {0x03950u, 16u,  8u}, {0x03950u, 24u,  8u}, {0x03954u,  0u,  7u},
    {0x03954u,  8u,  7u}, {0x03954u, 16u,  8u}, {0x03954u, 24u,  8u}, {0x03958u,  0u,  7u},
    {0x03958u,  8u,  7u}, {0x03958u, 16u,  8u}, {0x03958u, 24u,  8u}, {0x0395cu,  0u,  7u},
    {0x0395cu,  8u,  7u}, {0x0395cu, 16u,  8u}, {0x0395cu, 24u,  8u}, {0x0416cu,  0u,  8u},
    {0x04160u,  0u,  7u}, {0x0416cu,  8u,  8u}, {0x04160u, 16u, 10u}, {0x0416cu, 16u, 12u},
    {0x0416cu, 28u,  1u}, {0x04170u,  0u,  6u}, {0x04170u,  6u,  1u}, {0x04170u,  8u,  6u},
    {0x04170u, 14u,  1u}, {0x04170u, 16u,  9u}, {0x04360u,  0u,  5u}, {0x04360u,  6u,  9u},
    {0x04448u,  0u,  8u}, {0x04448u,  8u,  8u}, {0x04448u, 16u,  8u}, {0x04448u, 24u,  8u},
    {0x0444cu,  0u,  3u}, {0x06e30u,  0u,  5u}, {0x06e30u,  8u,  5u}, {0x06e30u, 16u,  5u},
    {0x06e30u, 24u,  5u}, {0x06e34u,  0u,  5u}, {0x06e34u,  8u,  5u}, {0x06e34u, 16u,  5u},
    {0x06e34u, 24u,  5u}, {0x06e38u,  0u,  5u}, {0x06e38u,  8u,  5u}, {0x06e38u, 16u,  5u},
    {0x06e38u, 24u,  5u}, {0x06e3cu,  0u,  5u}, {0x06e3cu,  8u,  5u}, {0x06e3cu, 16u,  5u},
    {0x06e3cu, 24u,  5u}, {0x06e40u,  0u,  5u}, {0x06e40u,  8u,  5u}, {0x06e40u, 16u,  5u},
    {0x06e40u, 24u,  5u}, {0x06e44u,  0u,  5u}, {0x06e48u,  0u, 10u}, {0x06e48u, 10u, 10u},
    {0x06e48u, 20u, 10u}, {0x06e4cu,  0u, 10u}, {0x06e4cu, 10u, 10u}, {0x06e4cu, 20u, 10u},
    {0x06e50u,  0u, 10u}, {0x06e50u, 10u, 10u}, {0x06e50u, 20u, 10u}, {0x06e54u,  0u, 10u},
    {0x06e54u, 10u, 10u}, {0x06e54u, 20u, 10u}, {0x06e58u,  0u, 10u}, {0x06e58u, 10u, 10u},
    {0x06e58u, 20u, 10u}, {0x06e5cu,  0u, 10u}, {0x06e5cu, 10u, 10u}, {0x06e5cu, 20u, 10u},
    {0x06e60u,  0u, 10u}, {0x06e60u, 10u, 10u}, {0x06e60u, 20u, 10u}, {0x06e64u,  0u, 10u},
    {0x07418u,  7u,  5u}, {0x0741cu,  0u,  5u}, {0x0741cu, 11u,  4u}, {0x0741cu, 19u,  4u},
    {0x07434u, 17u,  1u}, {0x07434u, 18u,  7u}, {0x07068u,  0u,  9u}, {0x0410cu,  7u,  1u},
    {0x0400cu,  0u,  7u}, {0x00000u,  0u,  1u}, {0x17040u,  0u,  8u}, {0x17040u,  8u,  8u},
    {0x17040u, 16u,  8u}, {0x17040u, 24u,  8u}, {0x17044u,  0u, 24u}, {0x00000u,  0u,  0u},
};

unsigned cas_cs35l41_errata_steps(CasCs35Step *out)
{
    Seq s = {out, 0};
    /* RevB2 errata patch (exact 11 writes from stock audio_cs35l41.ko cs35l41_revb2_errata_patch). */
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00005555u);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x0000aaaau);
    wr(&s, 0x00004100u, 0x00000000u);
    wr(&s, 0x00004310u, 0x00000000u);
    wr(&s, 0x00004400u, 0x00000000u);
    wr(&s, 0x0000381cu, 0x00000051u);
    wr(&s, 0x02bc20e0u, 0x00000000u);
    wr(&s, 0x02bc2020u, 0x00000000u);
    wr(&s, 0x00004854u, 0x01010000u);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x0000ccccu);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00003333u);
    return s.n;
}

int cas_cs35l41_otp_unpack(uint32_t otpid, const uint32_t otp_words[CS35L41_OTP_SIZE_WORDS],
                           CasCs35OtpUpdate *out, unsigned max_out)
{
    /* Stock cs35l41_otp_map_map supports OTPID 1, 2 (otp_map_1) and 6, 8 (otp_map_2). */
    const unsigned map2 = (otpid == 6u || otpid == 8u);
    if (!map2 && otpid != 1u && otpid != 2u) return -1;

    unsigned bit_off = 16u;
    unsigned word_off = 2u;
    unsigned count = 0;

    for (unsigned i = 0; i < 100u; ++i) {
        uint32_t reg = kOtpMap[i].reg;
        uint8_t shift = kOtpMap[i].shift;
        uint8_t size = kOtpMap[i].size;
        if (map2 && i == 93u) {
            reg = 0x04000u;
            shift = 11u;
            size = 1u;
        }
        if (size == 0u) continue;
        if (word_off >= CS35L41_OTP_SIZE_WORDS) return -1;

        uint32_t val = 0;
        const unsigned end_bit = bit_off + size;
        if (end_bit > 32u) {
            if (word_off + 1u >= CS35L41_OTP_SIZE_WORDS) return -1;
            const unsigned lo_bits = 32u - bit_off;
            const unsigned hi_bits = end_bit - 32u;
            const uint32_t lo = otp_words[word_off] >> bit_off;
            const uint32_t hi_mask = hi_bits >= 32u ? 0xffffffffu : ((1u << hi_bits) - 1u);
            word_off += 1u;
            const uint32_t hi = otp_words[word_off] & hi_mask;
            val = lo | (hi << lo_bits);
            bit_off = hi_bits;
        } else {
            const uint32_t mask = size >= 32u ? 0xffffffffu : ((1u << size) - 1u);
            val = (otp_words[word_off] >> bit_off) & mask;
            bit_off = end_bit;
        }
        if (bit_off == 32u) {
            bit_off = 0u;
            word_off += 1u;
        }
        if (reg == 0u) continue;

        const uint32_t fmask = (size >= 32u ? 0xffffffffu : ((1u << size) - 1u)) << shift;
        const uint32_t fval = (val << shift) & fmask;

        /* Coalesce fields belonging to the same register into one RMW update. */
        unsigned idx = count;
        for (unsigned j = 0; j < count; ++j) {
            if (out[j].reg == reg) {
                idx = j;
                break;
            }
        }
        if (idx == count) {
            if (count >= max_out) return -1;
            out[count].reg = reg;
            out[count].mask = fmask;
            out[count].value = fval;
            count++;
        } else {
            out[idx].mask |= fmask;
            out[idx].value = (out[idx].value & ~fmask) | fval;
        }
    }
    return (int)count;
}

unsigned cas_cs35l41_init_steps(CasCs35Step *out, unsigned slot, unsigned gain_step, unsigned openloop)
{
    Seq s = {out, 0};
    if (gain_step > 18u) gain_step = 18u;

    /* Stock cs35l41_probe post-OTP writes (0xe5c, 0xfc8..0x1024): disable Halo DSP core clock,
     * configure VP brownout and DAC MSM cfg, keep IRQ pins masked and clear latched boot status. */
    wr(&s, CS35L41_DSP1_CCM_CORE_CTRL, 0x00000000u);
    wr(&s, CS35L41_IRQ1_MASK1, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_MASK2, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_MASK3, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_MASK4, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_STATUS1, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_STATUS2, 0xffffffffu);
    up(&s, CS35L41_PWR_CTRL3, 0x00001000u, 0x00001000u);  /* stock probe bit 12 */
    wr(&s, CS35L41_VPBR_CFG, 0x0200530eu);                /* stock probe 0xff4 */
    wr(&s, CS35L41_DAC_MSM_CFG, 0x00100000u);             /* stock probe 0x1004 */

    /* Board DT parameters (live-fdt.dts): boost 4000 mA peak, 1000 nH inductor (idx 0), 15 uF cap (idx 0),
     * Class-H tracking, temp-warn threshold 3, SDOUT Hi-Z unused slots, GPIO2 active-low output. */
    up(&s, CS35L41_BSTCVRT_COEFF, 0x0000ffffu, 0x00002424u);
    up(&s, CS35L41_BSTCVRT_SLOPE_LB, 0x0000ff03u, 0x00007500u);
    up(&s, CS35L41_BSTCVRT_PEAK_CUR, 0x0000007fu, 0x40u); /* (4000 - 1600) / 50 + 0x10 */
    up(&s, CS35L41_BSTCVRT_VCTRL2, 0x00000001u, 0x01u);   /* Class-H */
    up(&s, CS35L41_DTEMP_WARN_THLD, 0x00000003u, 0x03u);  /* cirrus,temp-warn_threshold = 3 */
    up(&s, CS35L41_SP_HIZ_CTRL, 0x00000003u, 0x03u);
    up(&s, CS35L41_GPIO2_CTRL1, 0x80000000u, 0u);         /* GPIO2 output enable */
    up(&s, CS35L41_GPIO_PAD_CONTROL, 0x07000000u, 4u << 24);

    /* Serial port: I2S slave (BCLK/FSYNC from SoC, non-inverted), 16-bit slots and 16-bit words, 48 kHz. */
    up(&s, CS35L41_SP_FORMAT, 0xff000755u, (16u << 24) | (2u << 8));
    up(&s, CS35L41_SP_RX_WL, 0x0000003fu, 16u);
    up(&s, CS35L41_GLOBAL_CLK_CTRL, 0x0000001fu, 0x03u);  /* 48 kHz */

    /* PLL locked to 1.536 MHz BCLK (refclk src=0, freq code 0x1b), matching stock cs35l41_component_set_sysclk:
     * toggle bit 11 (PLL_FORCE_CONFIG) while updating freq/src, enable PLL_CLK_EN, then set bit 16 (0x10000). */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000800u, 0x00000800u); /* PLL_FORCE_CONFIG = 1 */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x000007e0u, 0x1bu << 5);  /* 1.536 MHz */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000010u, 0u);          /* PLL_CLK_EN = 0 */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000007u, 0u);          /* PLL_CLK_SEL = BCLK */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000800u, 0u);          /* PLL_FORCE_CONFIG = 0 */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000010u, 0x00000010u); /* PLL_CLK_EN = 1 */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00010000u, openloop ? 0x00010000u : 0u); /* stock bit 16 (cleared on PDN) */
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00000055u);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x000000aau);
    wr(&s, CS35L41_FS_MON_0, 0x00054034u);                  /* lo=52, hi=84 for 1.536 MHz */
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x000000ccu);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00000033u);

    /* Direct ASP RX1 -> DAC (bypass Halo DSP), slot selection, low analog gain, muted until power-up, 4 ms soft ramp. */
    up(&s, CS35L41_DAC_PCM1_SRC, 0x0000007fu, 0x08u);       /* ASPRX1 */
    up(&s, CS35L41_SP_FRAME_RX_SLOT, 0x0000003fu, slot & 0x3fu);
    up(&s, CS35L41_AMP_GAIN_CTRL, 0x000003e0u, (gain_step & 0x1fu) << 5);
    up(&s, CS35L41_AMP_DIG_VOL_CTRL, 0x00003fffu, 0x2004u); /* muted (0x400 << 3) + 4 ms ramp */
    return s.n;
}

unsigned cas_cs35l41_power_up_steps(CasCs35Step *out)
{
    Seq s = {out, 0};
    up(&s, CS35L41_SP_ENABLES, 1u << 16, 1u << 16);         /* ASP_RX1_EN */
    /* Stock cs35l41_pup_patch */
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00000055u);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x000000aau);
    wr(&s, 0x00002084u, 0x002f1aa0u);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x000000ccu);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00000033u);
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00010000u, 0x00010000u); /* restore bit 16 cleared by power_down_steps */
    up(&s, CS35L41_PWR_CTRL2, 0x00000031u, 0x00000021u);    /* BST_EN = active (2 << 4), AMP_EN = 1 */
    up(&s, CS35L41_PWR_CTRL1, 0x00000001u, 0x00000001u);    /* GLOBAL_EN = 1 */
    ms(&s, 2);
    up(&s, CS35L41_AMP_DIG_VOL_CTRL, 0x00003ff8u, 0x0000u); /* unmute (0 dB; waveform itself is attenuated) */
    return s.n;
}

unsigned cas_cs35l41_power_down_steps(CasCs35Step *out)
{
    Seq s = {out, 0};
    up(&s, CS35L41_AMP_DIG_VOL_CTRL, 0x00003ff8u, 0x2000u); /* mute */
    ms(&s, 5);
    up(&s, CS35L41_PWR_CTRL2, 0x00000001u, 0u);             /* AMP_EN = 0 */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00010000u, 0u);          /* PLL_OPENLOOP = 0 */
    up(&s, CS35L41_PWR_CTRL1, 0x00000001u, 0u);             /* GLOBAL_EN = 0 */
    ms(&s, 5);
    /* Stock cs35l41_pdn_patch */
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00000055u);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x000000aau);
    wr(&s, 0x00002084u, 0x002f1aa3u);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x000000ccu);
    wr(&s, CS35L41_TEST_KEY_CTRL, 0x00000033u);
    up(&s, CS35L41_SP_ENABLES, 1u << 16, 0u);               /* ASP_RX1_EN = 0 */
    return s.n;
}
