/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Minimal Qualcomm APR v2 packet builders and parsers for SM8250 (kona) ADSP audio playback over GLINK "apr_audio_svc".
 * Service IDs, opcodes, and struct layouts verified from the phone's stock audio_apr.ko / audio_q6.ko / audio_platform.ko. */
#ifndef CAS_APR_H
#define CAS_APR_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* APR v2 domains and QDSP6 audio service IDs (audio_apr.ko svc_tbl_qdsp6). */
#define CAS_APR_DOMAIN_ADSP  4u
#define CAS_APR_DOMAIN_APPS  5u
#define CAS_APR_SVC_CORE     3u
#define CAS_APR_SVC_AFE      4u
#define CAS_APR_SVC_ASM      7u
#define CAS_APR_SVC_ADM      8u

#define CAS_APR_HDR_SIZE     20u
#define CAS_APR_HDR_SEQCMD   0x0250u /* ver=0, hdr_size=5 (20 B), pkt_type=0 (SEQCMD) */

/* Common APR basic response */
#define CAS_APRV2_IBASIC_RSP_RESULT       0x000110e8u

/* Q6Core / AVCS */
#define CAS_AVCS_CMD_ADSP_EVENT_GET_STATE 0x0001290cu
#define CAS_AVCS_CMDRSP_ADSP_EVENT_STATE  0x0001290du
#define CAS_AVCS_GET_VERSIONS             0x0001292cu
#define CAS_AVCS_GET_VERSIONS_RSP         0x0001292du

/* Q6AFE */
#define CAS_AFE_PORT_TERTIARY_MI2S_RX     0x1004u
#define CAS_AFE_PORT_TX_CODEC_DMA_TX_3    0xb037u
#define CAS_AFE_CLK_ID_TER_MI2S_IBIT      0x0104u
#define CAS_AFE_CLK_ID_VA_CORE_MCLK       0x030bu
#define CAS_AFE_CLK_ID_TX_CORE_MCLK       0x030cu
#define CAS_AFE_CLK_ID_TX_CORE_NPL        0x030du
#define CAS_AFE_CLK_ID_VA_CORE_NPL        0x0310u
#define CAS_AFE_PORT_CMD_DEVICE_START     0x000100e5u
#define CAS_AFE_PORT_CMD_DEVICE_STOP      0x000100e6u
#define CAS_AFE_PORT_CMD_SET_PARAM_V2     0x000100efu
#define CAS_AFE_SVC_CMD_SET_PARAM         0x000100f3u
#define CAS_AFE_CMD_LPASS_HW_VOTE         0x000100f4u
#define CAS_AFE_CMDRSP_LPASS_HW_VOTE      0x000100f5u
#define CAS_AFE_CMD_LPASS_HW_DEVOTE       0x000100f6u
#define CAS_AFE_HW_BLOCK_MACRO            0x3u
#define CAS_AFE_HW_BLOCK_DCODEC           0x4u
#define CAS_AFE_PORTS_CMD_DTMF_CTL        0x00010102u
#define CAS_AFE_MODULE_AUDIO_DEV_INTF     0x0001020cu
#define CAS_AFE_PARAM_ID_I2S_CONFIG       0x0001020du
#define CAS_AFE_MODULE_CLOCK_SET          0x0001028fu
#define CAS_AFE_PARAM_ID_CLOCK_SET        0x00010290u
#define CAS_AFE_PARAM_ID_CDC_DMA_CONFIG   0x000102b8u
#define CAS_AFE_I2S_SD0                   1u
#define CAS_AFE_I2S_SD1                   2u
#define CAS_AFE_I2S_STEREO                1u
#define CAS_AFE_I2S_WS_INTERNAL           1u
#define CAS_AFE_I2S_CFG_UNION_BYTES       0x98u /* sizeof(union afe_port_config) in stock audio_q6.ko */

/* Q6ADM */
#define CAS_ADM_CMD_MATRIX_MAP_ROUTINGS_V5 0x00010325u
#define CAS_ADM_CMD_DEVICE_OPEN_V5         0x00010326u
#define CAS_ADM_CMD_DEVICE_CLOSE_V5        0x00010327u
#define CAS_ADM_CMD_SET_PP_PARAMS_V5       0x00010328u
#define CAS_ADM_CMDRSP_DEVICE_OPEN_V5      0x00010329u
#define CAS_ADM_CMD_DEVICE_OPEN_V8         0x0001036au
#define CAS_ADM_CMDRSP_DEVICE_OPEN_V8      0x0001036bu
#define CAS_ADM_TOPOLOGY_NULL              0x00010312u
#define CAS_ADM_TOPOLOGY_DEFAULT           0x00010314u
#define CAS_ADM_MODE_RX                    1u
#define CAS_ADM_MODE_TX                    2u
#define CAS_ADM_MATRIX_AUDIO_RX            0u
#define CAS_ADM_MATRIX_AUDIO_TX            1u

/* Q6ASM */
#define CAS_ASM_STREAM_CMD_CLOSE           0x00010bcdu
#define CAS_ASM_STREAM_CMD_SET_ENCDEC_PARAM 0x00010c10u
#define CAS_ASM_CMD_SHARED_MEM_MAP_REGIONS 0x00010d92u
#define CAS_ASM_CMDRSP_SHARED_MEM_MAP      0x00010d93u
#define CAS_ASM_CMD_SHARED_MEM_UNMAP       0x00010d94u
#define CAS_ASM_DATA_CMD_MEDIA_FMT_V2      0x00010d98u
#define CAS_ASM_DATA_EVENT_WRITE_DONE_V2   0x00010d99u
#define CAS_ASM_DATA_EVENT_READ_DONE_V2    0x00010d9au
#define CAS_ASM_STREAM_CMD_SET_PP_PARAMS_V2 0x00010da1u
#define CAS_ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2 0x00010da3u
#define CAS_ASM_MEDIA_FMT_PCM_V2           0x00010da5u
#define CAS_ASM_SESSION_CMD_RUN_V2         0x00010daau
#define CAS_ASM_DATA_CMD_WRITE_V2          0x00010dabu
#define CAS_ASM_DATA_CMD_READ_V2           0x00010dacu
#define CAS_ASM_STREAM_CMD_OPEN_WRITE_V3   0x00010db3u
#define CAS_ASM_STREAM_CMD_OPEN_READ_V3    0x00010db4u
#define CAS_ASM_TOPOLOGY_DEFAULT           0x00010be4u
#define CAS_ASM_TOPOLOGY_NONE              0x00010c68u
#define CAS_ASM_SHMEM8_4K_POOL             3u

/* Volume control PP module/param shared by Q6ASM and Q6ADM (audio_q6.ko q6asm_set_volume / adm_set_volume). */
#define CAS_AUDPROC_MODULE_ID_VOL_CTRL     0x00010bfeu
#define CAS_AUDPROC_PARAM_ID_MASTER_GAIN   0x00010bffu
#define CAS_VOL_UNITY_GAIN                 0x2000u /* Q13 unity (0 dB) */

typedef struct {
    uint16_t hdr_field;
    uint16_t pkt_size;
    uint8_t src_svc;
    uint8_t src_domain;
    uint16_t src_port;
    uint8_t dest_svc;
    uint8_t dest_domain;
    uint16_t dest_port;
    uint32_t token;
    uint32_t opcode;
    const uint8_t *payload;
    uint32_t payload_size;
} CasAprPacket;

/* Parses a raw APR v2 packet from GLINK; returns 0 on success, negative on malformed input. */
int cas_apr_parse(const uint8_t *data, uint32_t length, CasAprPacket *out);

/* Returns the service API version from an AVCS_GET_VERSIONS_RSP payload, or -1 if absent. */
int cas_apr_core_find_version(const uint8_t *payload, uint32_t payload_size, uint32_t service_id);

/* Packet builders: each writes into buf (cap bytes) and returns total packet size, or 0 if cap is too small. */
uint32_t cas_apr_core_get_state(uint8_t *buf, uint32_t cap, uint32_t token);
uint32_t cas_apr_core_get_versions(uint8_t *buf, uint32_t cap, uint32_t token);
uint32_t cas_apr_afe_set_clock(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t clk_id, uint32_t freq_hz, uint32_t enable);
uint32_t cas_apr_afe_lpass_hw_vote(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t hw_block_id, const char *client_name);
uint32_t cas_apr_afe_set_i2s(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                             uint16_t bit_width, uint16_t line_mode, uint16_t channel_mode, uint16_t ws_src);
uint32_t cas_apr_afe_set_cdc_dma(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                                 uint16_t bit_width, uint16_t channels, uint16_t active_mask);
uint32_t cas_apr_afe_port_cmd(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t opcode, uint16_t port_id);
uint32_t cas_apr_afe_dtmf_ctl(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id,
                              int64_t duration_ms, uint16_t high_hz, uint16_t low_hz, uint16_t gain_q13);
uint32_t cas_apr_adm_open_v5(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                             uint16_t channels, uint16_t bit_width, uint32_t topology_id);
uint32_t cas_apr_adm_open_tx_v5(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                                uint16_t channels, uint16_t bit_width, uint32_t topology_id);
uint32_t cas_apr_adm_open_v8(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                             uint16_t channels, uint16_t bit_width, uint32_t topology_id);
uint32_t cas_apr_adm_set_volume(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint16_t copp_id,
                                uint16_t gain_q13);
uint32_t cas_apr_adm_close(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint16_t copp_id);
uint32_t cas_apr_adm_matrix_map(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t session_id, uint16_t copp_id);
uint32_t cas_apr_adm_matrix_map_dir(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t matrix_id, uint16_t session_id, uint16_t copp_id);
uint32_t cas_apr_asm_open_write(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                uint16_t bit_width);
uint32_t cas_apr_asm_open_read(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                               uint16_t bit_width);
uint32_t cas_apr_asm_set_volume(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                uint16_t gain_q13);
uint32_t cas_apr_asm_mem_map(uint8_t *buf, uint32_t cap, uint8_t session_id, uint32_t addr_lsw, uint32_t addr_msw,
                             uint32_t size_bytes);
uint32_t cas_apr_asm_mem_map_dir(uint8_t *buf, uint32_t cap, uint8_t session_id, uint8_t dir, uint32_t addr_lsw, uint32_t addr_msw,
                                 uint32_t size_bytes);
uint32_t cas_apr_asm_mem_unmap(uint8_t *buf, uint32_t cap, uint8_t session_id, uint32_t mem_map_handle);
uint32_t cas_apr_asm_mem_unmap_dir(uint8_t *buf, uint32_t cap, uint8_t session_id, uint8_t dir, uint32_t mem_map_handle);
uint32_t cas_apr_asm_media_fmt_pcm(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                   uint32_t sample_rate, uint16_t channels, uint16_t bit_width);
uint32_t cas_apr_asm_enc_cfg_pcm(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                 uint32_t sample_rate, uint16_t channels, uint16_t bit_width);
uint32_t cas_apr_asm_run(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id);
uint32_t cas_apr_asm_close(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id);
uint32_t cas_apr_asm_write(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                           uint32_t addr_lsw, uint32_t addr_msw, uint32_t mem_map_handle, uint32_t size_bytes, uint32_t seq_id);
uint32_t cas_apr_asm_read(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                          uint32_t addr_lsw, uint32_t addr_msw, uint32_t mem_map_handle, uint32_t size_bytes, uint32_t seq_id);

static inline uint32_t cas_apr_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint16_t cas_apr_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

#ifdef __cplusplus
}
#endif
#endif
