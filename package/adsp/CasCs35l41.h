/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Cirrus Logic CS35L41 revB2 register sequences for Xiaomi 10 Ultra (cas):
 * two amplifiers on QUP SE3 I2C (0x40 right/main speaker, slot 1; 0x42 earpiece/left, slot 0), shared reset GPIO114.
 * Runs in direct ASP->DAC bypass (DACPCM1_INPUT = ASPRX1, no Halo DSP firmware), 48 kHz 16-bit stereo I2S clock slave
 * (1.536 MHz BCLK), minimum analog gain (0 = 10 dB) for speaker safety.
 * Register addresses, revB2 errata, and power-up/down patches verified against the phone's stock audio_cs35l41.ko and live-fdt.dts. */
#ifndef CAS_CS35L41_H
#define CAS_CS35L41_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define CS35L41_DEVID             0x00000000u
#define CS35L41_REVID             0x00000004u
#define CS35L41_OTPID             0x00000010u
#define CS35L41_TEST_KEY_CTRL     0x00000040u
#define CS35L41_OTP_MEM0          0x00000400u
#define CS35L41_OTP_SIZE_WORDS    32u
#define CS35L41_PWR_CTRL1         0x00002014u
#define CS35L41_PWR_CTRL2         0x00002018u
#define CS35L41_PWR_CTRL3         0x0000201cu
#define CS35L41_CTRL_OVRRIDE      0x00002020u
#define CS35L41_AMP_OUT_MUTE      0x00002024u
#define CS35L41_GPIO_PAD_CONTROL  0x0000242cu
#define CS35L41_PLL_CLK_CTRL      0x00002c04u
#define CS35L41_GLOBAL_CLK_CTRL   0x00002c0cu
#define CS35L41_FS_MON_0          0x00002d10u
#define CS35L41_BSTCVRT_VCTRL1    0x00003800u
#define CS35L41_BSTCVRT_VCTRL2    0x00003804u
#define CS35L41_BSTCVRT_PEAK_CUR  0x00003808u
#define CS35L41_BSTCVRT_COEFF     0x00003810u
#define CS35L41_BSTCVRT_SLOPE_LB  0x00003814u
#define CS35L41_DTEMP_WARN_THLD   0x00004220u
#define CS35L41_SP_ENABLES        0x00004800u
#define CS35L41_SP_FORMAT         0x00004808u
#define CS35L41_SP_HIZ_CTRL       0x0000480cu
#define CS35L41_SP_FRAME_RX_SLOT  0x00004820u
#define CS35L41_SP_RX_WL          0x00004840u
#define CS35L41_DAC_PCM1_SRC      0x00004c00u
#define CS35L41_AMP_DIG_VOL_CTRL  0x00006000u
#define CS35L41_VPBR_CFG          0x00006404u
#define CS35L41_VPBR_STATUS       0x0000640cu
#define CS35L41_NG_CFG            0x00006808u
#define CS35L41_AMP_GAIN_CTRL     0x00006c04u
#define CS35L41_DAC_MSM_CFG       0x00007400u
#define CS35L41_IRQ1_STATUS1      0x00010010u
#define CS35L41_IRQ1_STATUS2      0x00010014u
#define CS35L41_IRQ1_STATUS3      0x00010018u
#define CS35L41_IRQ1_STATUS4      0x0001001cu
#define CS35L41_IRQ1_MASK1        0x00010110u
#define CS35L41_IRQ1_MASK2        0x00010114u
#define CS35L41_IRQ1_MASK3        0x00010118u
#define CS35L41_IRQ1_MASK4        0x0001011cu
#define CS35L41_GPIO2_CTRL1       0x0001100cu
#define CS35L41_DSP1_CCM_CORE_CTRL 0x02bc1000u

/* IRQ1_STATUS1 bits verified from stock cs35l41_irq and cs35l41_main_amp_event:
 * bit 31 AMP_SHORT, bit 23 PDN_DONE, bit 17 TEMP_ERR, bit 15 TEMP_WARN, bit 8 BST_SHORT, bit 7 BST_UVP, bit 6 BST_OVP. */
#define CS35L41_IRQ1_PDN_DONE     (1u << 23)
#define CS35L41_IRQ1_ERRORS       ((1u << 31) | (1u << 17) | (1u << 15) | (1u << 8) | (1u << 7) | (1u << 6))
/* IRQ1_STATUS2 bit 21 = DC_WATCHDOG (verified from cs35l41_irq 11d4). */
#define CS35L41_IRQ2_DC_ERR       (1u << 21)
/* IRQ1_STATUS3 bit 1 = PLL_LOCK, bit 31 = OTP_BOOT_ERR; IRQ1_STATUS4 bit 1 = OTP_BOOT_DONE
 * (verified from stock cs35l41_probe 0x280..0x2c4 and cs35l41_irq). */
#define CS35L41_IRQ3_PLL_LOCK     (1u << 1)
#define CS35L41_IRQ3_OTP_BOOT_ERR (1u << 31)
#define CS35L41_IRQ4_OTP_BOOT_DONE (1u << 1)

#define CS35L41_DEVID_EXPECTED    0x00035a40u
#define CS35L41_REVID_B2          0x000000b2u

enum {Cs35l41Write = 1, Cs35l41Update = 2, Cs35l41DelayMs = 3};
typedef struct {
    uint8_t op;
    uint32_t reg;
    uint32_t mask;
    uint32_t value;
} CasCs35Step;

typedef struct {
    uint32_t reg;
    uint32_t mask;
    uint32_t value;
} CasCs35OtpUpdate;

#define CAS_CS35_MAX_STEPS    64u
#define CAS_CS35_MAX_OTP_REGS 48u

unsigned cas_cs35l41_errata_steps(CasCs35Step *out);
int cas_cs35l41_otp_unpack(uint32_t otpid, const uint32_t otp_words[CS35L41_OTP_SIZE_WORDS],
                           CasCs35OtpUpdate *out, unsigned max_out);
unsigned cas_cs35l41_init_steps(CasCs35Step *out, unsigned slot, unsigned gain_step, unsigned openloop);
unsigned cas_cs35l41_power_up_steps(CasCs35Step *out);
unsigned cas_cs35l41_power_down_steps(CasCs35Step *out);

#ifdef __cplusplus
}
#endif
#endif
