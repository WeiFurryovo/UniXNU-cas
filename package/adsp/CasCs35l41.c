/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "CasCs35l41.h"

typedef struct {CasCs35Step *p; unsigned n;} Seq;
static void wr(Seq *s, uint32_t reg, uint32_t val) {if (s->n < CAS_CS35_MAX_STEPS) s->p[s->n++] = (CasCs35Step){Cs35l41Write, reg, 0, val};}
static void up(Seq *s, uint32_t reg, uint32_t mask, uint32_t val) {if (s->n < CAS_CS35_MAX_STEPS) s->p[s->n++] = (CasCs35Step){Cs35l41Update, reg, mask, val & mask};}
static void ms(Seq *s, uint32_t delay) {if (s->n < CAS_CS35_MAX_STEPS) s->p[s->n++] = (CasCs35Step){Cs35l41DelayMs, 0, 0, delay};}

unsigned cas_cs35l41_init_steps(CasCs35Step *out, unsigned slot, unsigned gain_step, unsigned openloop)
{
    Seq s = {out, 0};
    if (gain_step > 18u) gain_step = 18u;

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

    /* Keep IRQ pins masked; the driver polls IRQ1_STATUS1/2 directly. Clear any latched boot status. */
    wr(&s, CS35L41_IRQ1_MASK1, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_MASK2, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_MASK3, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_MASK4, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_STATUS1, 0xffffffffu);
    wr(&s, CS35L41_IRQ1_STATUS2, 0xffffffffu);

    /* Board DT parameters (live-fdt.dts): boost 4000 mA peak, 1000 nH inductor (idx 0), 15 uF cap (idx 0),
     * Class-H tracking, SDOUT Hi-Z unused slots, GPIO2 active-low output. */
    up(&s, CS35L41_BSTCVRT_COEFF, 0x0000ffffu, 0x00002424u);
    up(&s, CS35L41_BSTCVRT_SLOPE_LB, 0x0000ff03u, 0x00007500u);
    up(&s, CS35L41_BSTCVRT_PEAK_CUR, 0x0000007fu, 0x40u); /* (4000 - 1600) / 50 + 0x10 */
    up(&s, CS35L41_BSTCVRT_VCTRL2, 0x00000001u, 0x01u);   /* Class-H */
    up(&s, CS35L41_SP_HIZ_CTRL, 0x00000003u, 0x03u);
    up(&s, CS35L41_GPIO2_CTRL1, 0x80000000u, 0u);         /* GPIO2 output enable */
    up(&s, CS35L41_GPIO_PAD_CONTROL, 0x07000000u, 4u << 24);
    up(&s, CS35L41_PWR_CTRL3, 0x00001000u, 0x00001000u);  /* stock probe bit 12 */

    /* Serial port: I2S slave (BCLK/FSYNC from SoC, non-inverted), 16-bit slots and 16-bit words, 48 kHz. */
    up(&s, CS35L41_SP_FORMAT, 0xff000755u, (16u << 24) | (2u << 8));
    up(&s, CS35L41_SP_RX_WL, 0x0000003fu, 16u);
    up(&s, CS35L41_GLOBAL_CLK_CTRL, 0x0000001fu, 0x03u);  /* 48 kHz */

    /* PLL locked to 1.536 MHz BCLK (refclk src=0, freq code 0x1b), open-loop enabled, FS monitor for 1.536 MHz. */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000800u, 0x00000800u); /* PLL_FORCE_CONFIG */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x000007e0u, 0x1bu << 5);  /* 1.536 MHz */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000010u, 0u);          /* PLL_CLK_EN = 0 */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000007u, 0u);          /* PLL_CLK_SEL = BCLK */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000800u, 0u);          /* clear FORCE_CONFIG, as cs35l41_component_set_sysclk */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000800u, openloop ? 0x00000800u : 0u); /* PLL_OPENLOOP (upstream ends closed loop) */
    up(&s, CS35L41_PLL_CLK_CTRL, 0x00000010u, 0x00000010u); /* PLL_CLK_EN = 1 */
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
