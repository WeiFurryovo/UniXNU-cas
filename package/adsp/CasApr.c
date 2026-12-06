/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "CasApr.h"

static void zero(uint8_t *p, uint32_t n) {for (uint32_t i = 0; i < n; ++i) p[i] = 0;}
static void put16(uint8_t *p, uint16_t v) {p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);}
static void put32(uint8_t *p, uint32_t v) {p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);}

static void fill_hdr(uint8_t *b, uint16_t pkt_size, uint8_t svc, uint16_t src_port, uint16_t dest_port,
                     uint32_t token, uint32_t opcode)
{
    put16(b + 0, CAS_APR_HDR_SEQCMD);
    put16(b + 2, pkt_size);
    b[4] = svc;
    b[5] = CAS_APR_DOMAIN_APPS;
    put16(b + 6, src_port);
    b[8] = svc;
    b[9] = CAS_APR_DOMAIN_ADSP;
    put16(b + 10, dest_port);
    put32(b + 12, token);
    put32(b + 16, opcode);
}

int cas_apr_parse(const uint8_t *data, uint32_t length, CasAprPacket *out)
{
    if (!data || !out || length < CAS_APR_HDR_SIZE) return -1;
    const uint16_t hdr_field = cas_apr_le16(data + 0);
    const uint16_t pkt_size = cas_apr_le16(data + 2);
    const uint32_t hdr_bytes = ((uint32_t)(hdr_field >> 4) & 0xfu) * 4u;
    if ((hdr_field & 0xfu) > 1u || hdr_bytes < CAS_APR_HDR_SIZE || pkt_size < hdr_bytes || pkt_size > length) return -2;
    out->hdr_field = hdr_field;
    out->pkt_size = pkt_size;
    out->src_svc = data[4];
    out->src_domain = data[5];
    out->src_port = cas_apr_le16(data + 6);
    out->dest_svc = data[8];
    out->dest_domain = data[9];
    out->dest_port = cas_apr_le16(data + 10);
    out->token = cas_apr_le32(data + 12);
    out->opcode = cas_apr_le32(data + 16);
    out->payload = data + hdr_bytes;
    out->payload_size = pkt_size - hdr_bytes;
    return 0;
}

int cas_apr_core_find_version(const uint8_t *payload, uint32_t payload_size, uint32_t service_id)
{
    /* AVCS_GET_VERSIONS_RSP (audio_q6.ko aprv2_core_fn_q / q6core_get_avcs_api_version_per_service):
     * +0x00..+0x0f: build_id / major / minor / branch (16 B), +0x10: num_services (u32),
     * +0x14 + 12*i: { u32 service_id, u32 api_version, u32 api_branch_version }. */
    if (!payload || payload_size < 20u) return -1;
    const uint32_t count = cas_apr_le32(payload + 16);
    if (count > 26u || 20u + count * 12u > payload_size) return -1;
    for (uint32_t i = 0; i < count; ++i) {
        const uint8_t *e = payload + 20u + i * 12u;
        if (cas_apr_le32(e + 0) == service_id) return (int)cas_apr_le32(e + 4);
    }
    return -1;
}

uint32_t cas_apr_core_get_state(uint8_t *buf, uint32_t cap, uint32_t token)
{
    if (cap < CAS_APR_HDR_SIZE) return 0;
    zero(buf, CAS_APR_HDR_SIZE);
    fill_hdr(buf, CAS_APR_HDR_SIZE, CAS_APR_SVC_CORE, 0, 0, token, CAS_AVCS_CMD_ADSP_EVENT_GET_STATE);
    return CAS_APR_HDR_SIZE;
}

uint32_t cas_apr_core_get_versions(uint8_t *buf, uint32_t cap, uint32_t token)
{
    if (cap < CAS_APR_HDR_SIZE) return 0;
    zero(buf, CAS_APR_HDR_SIZE);
    fill_hdr(buf, CAS_APR_HDR_SIZE, CAS_APR_SVC_CORE, 0, 0, token, CAS_AVCS_GET_VERSIONS);
    return CAS_APR_HDR_SIZE;
}

uint32_t cas_apr_afe_set_clock(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t clk_id, uint32_t freq_hz, uint32_t enable)
{
    /* AFE_SVC_CMD_SET_PARAM (0x100f3): hdr(20) + svc_set_param(16) + param_data_v2(12) + afe_clk_set(20) = 68 B. */
    const uint32_t size = 68u;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_AFE, 0, 0, token, CAS_AFE_SVC_CMD_SET_PARAM);
    put32(buf + 20, 32u); /* payload_size = 12 + 20; mem_map_handle / addr_lsw / addr_msw = 0 (in-band) */
    put32(buf + 36, CAS_AFE_MODULE_CLOCK_SET);
    put32(buf + 40, CAS_AFE_PARAM_ID_CLOCK_SET);
    put16(buf + 44, 20u); /* param_size */
    put32(buf + 48, 1u);  /* clk_set_minor_version */
    put32(buf + 52, clk_id);
    put32(buf + 56, freq_hz);
    put16(buf + 60, 1u);  /* clk_attri = COUPLE_NO */
    put16(buf + 62, 0u);  /* clk_root = DEFAULT */
    put32(buf + 64, enable ? 1u : 0u);
    return size;
}

uint32_t cas_apr_afe_lpass_hw_vote(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t hw_block_id, const char *client_name)
{
    /* AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST (0x100f4): hdr(20) + hw_block_id(4) + client_name[8](8) = 32 B. */
    const uint32_t size = 32u;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_AFE, 0, 0, token, CAS_AFE_CMD_LPASS_HW_VOTE);
    put32(buf + 20, hw_block_id);
    if (client_name) {
        for (uint32_t i = 0; i < 7u && client_name[i]; ++i) buf[24u + i] = (uint8_t)client_name[i];
    }
    return size;
}

uint32_t cas_apr_afe_set_i2s(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                             uint16_t bit_width, uint16_t line_mode, uint16_t channel_mode, uint16_t ws_src)
{
    /* AFE_PORT_CMD_SET_PARAM_V2 (0x100ef): hdr(20) + port_set_param_v2(16) + param_data_v2(12) + union(0x98) = 200 B. */
    const uint32_t param_bytes = CAS_AFE_I2S_CFG_UNION_BYTES;
    const uint32_t payload_bytes = 12u + param_bytes;
    const uint32_t size = 36u + payload_bytes;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_AFE, 0, 0, token, CAS_AFE_PORT_CMD_SET_PARAM_V2);
    put16(buf + 20, port_id);
    put16(buf + 22, (uint16_t)payload_bytes);
    /* buf + 24..35 = 0 (in-band: lsw=0, msw=0, mem_map_handle=0) */
    put32(buf + 36, CAS_AFE_MODULE_AUDIO_DEV_INTF);
    put32(buf + 40, CAS_AFE_PARAM_ID_I2S_CONFIG);
    put16(buf + 44, (uint16_t)param_bytes);
    /* struct afe_param_id_i2s_cfg at buf + 48 */
    put32(buf + 48, 1u);          /* i2s_cfg_minor_version */
    put16(buf + 52, bit_width);
    put16(buf + 54, line_mode);
    put16(buf + 56, channel_mode);
    put16(buf + 58, ws_src);
    put32(buf + 60, sample_rate);
    put16(buf + 64, 0u);          /* data_format = linear PCM */
    return size;
}

uint32_t cas_apr_afe_set_cdc_dma(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                                 uint16_t bit_width, uint16_t channels, uint16_t active_mask)
{
    /* AFE_PORT_CMD_SET_PARAM_V2 (0x100ef) with AFE_PARAM_ID_CODEC_DMA_CONFIG (0x102b8). */
    const uint32_t param_bytes = CAS_AFE_I2S_CFG_UNION_BYTES;
    const uint32_t payload_bytes = 12u + param_bytes;
    const uint32_t size = 36u + payload_bytes;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_AFE, 0, 0, token, CAS_AFE_PORT_CMD_SET_PARAM_V2);
    put16(buf + 20, port_id);
    put16(buf + 22, (uint16_t)payload_bytes);
    put32(buf + 36, CAS_AFE_MODULE_AUDIO_DEV_INTF);
    put32(buf + 40, CAS_AFE_PARAM_ID_CDC_DMA_CONFIG);
    put16(buf + 44, (uint16_t)param_bytes);
    /* struct afe_param_id_cdc_dma_cfg at buf + 48 */
    put32(buf + 48, 1u);          /* cdc_dma_cfg_minor_version */
    put32(buf + 52, sample_rate);
    put16(buf + 56, bit_width);
    put16(buf + 58, 0u);          /* data_format = linear PCM */
    put16(buf + 60, channels);
    put16(buf + 62, active_mask ? active_mask : (uint16_t)((1u << channels) - 1u));
    return size;
}

uint32_t cas_apr_afe_port_cmd(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t opcode, uint16_t port_id)
{
    const uint32_t size = 24u;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_AFE, 0, 0, token, opcode);
    put16(buf + 20, port_id);
    return size;
}

uint32_t cas_apr_afe_dtmf_ctl(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id,
                              int64_t duration_ms, uint16_t high_hz, uint16_t low_hz, uint16_t gain_q13)
{
    /* AFE_PORTS_CMD_DTMF_CTL (0x10102, audio_q6.ko afe_dtmf_generate_rx 173f4..1743c):
     * hdr(20) + duration_ms(8) + high_hz(2) + low_hz(2) + gain_q13(2) + num_ports(2) + port_id(2) + pad(2) = 40 B. */
    const uint32_t size = 40u;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_AFE, 0, 0, token, CAS_AFE_PORTS_CMD_DTMF_CTL);
    const uint64_t dur = (uint64_t)duration_ms;
    put32(buf + 20, (uint32_t)(dur & 0xffffffffu));
    put32(buf + 24, (uint32_t)(dur >> 32));
    put16(buf + 28, high_hz);
    put16(buf + 30, low_hz);
    put16(buf + 32, gain_q13);
    put16(buf + 34, 1u); /* num_ports */
    put16(buf + 36, port_id);
    return size;
}

static uint32_t adm_open_v5_dir(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t mode, uint16_t port_id,
                                uint32_t sample_rate, uint16_t channels, uint16_t bit_width, uint32_t topology_id)
{
    const uint32_t size = 48u;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ADM, port_id, port_id, token, CAS_ADM_CMD_DEVICE_OPEN_V5);
    put16(buf + 20, 0u); /* flags */
    put16(buf + 22, mode);
    put16(buf + 24, port_id);
    put16(buf + 26, 0xffffu);
    put32(buf + 28, topology_id);
    put16(buf + 32, channels);
    put16(buf + 34, bit_width);
    put32(buf + 36, sample_rate);
    if (channels == 1u) {
        buf[40] = 4u; /* PCM_CHANNEL_FC */
    } else {
        buf[40] = 1u; /* PCM_CHANNEL_FL */
        buf[41] = channels >= 2u ? 2u : 0u; /* PCM_CHANNEL_FR */
    }
    return size;
}

uint32_t cas_apr_adm_open_v5(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                             uint16_t channels, uint16_t bit_width, uint32_t topology_id)
{
    return adm_open_v5_dir(buf, cap, token, CAS_ADM_MODE_RX, port_id, sample_rate, channels, bit_width, topology_id);
}

uint32_t cas_apr_adm_open_tx_v5(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                                uint16_t channels, uint16_t bit_width, uint32_t topology_id)
{
    return adm_open_v5_dir(buf, cap, token, CAS_ADM_MODE_TX, port_id, sample_rate, channels, bit_width, topology_id);
}

uint32_t cas_apr_adm_open_v8(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint32_t sample_rate,
                             uint16_t channels, uint16_t bit_width, uint32_t topology_id)
{
    /* ADM_CMD_DEVICE_OPEN_V8 (audio_q6.ko adm_open 6a00..6c48):
     * 36-byte fixed header + 8-byte ep1 fmt + align4(channels) channel map = 48 B for 2 ch. */
    const uint32_t ch_pad = (channels + 3u) & ~3u;
    const uint32_t size = 44u + ch_pad;
    if (cap < size || channels == 0 || channels > 8u) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ADM, port_id, port_id, token, CAS_ADM_CMD_DEVICE_OPEN_V8);
    put16(buf + 20, 0u); /* flags */
    put16(buf + 22, CAS_ADM_MODE_RX);
    put32(buf + 24, topology_id);
    put16(buf + 28, port_id);
    put16(buf + 30, 0xffffu);
    put16(buf + 32, 0u); /* reserved */
    put16(buf + 34, 0u); /* perf/bit flag */
    put16(buf + 36, channels);
    put16(buf + 38, bit_width);
    put32(buf + 40, sample_rate);
    buf[44] = 1u; /* PCM_CHANNEL_FL */
    if (channels >= 2u) buf[45] = 2u; /* PCM_CHANNEL_FR */
    return size;
}

uint32_t cas_apr_adm_set_volume(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint16_t copp_id,
                                uint16_t gain_q13)
{
    /* ADM_CMD_SET_PP_PARAMS_V5 (0x10328, audio_q6.ko adm_set_volume + adm_set_pp_params):
     * hdr(20) + in-band lsw/msw/handle(12) + payload_size(4) + param_data_v2(12) + master_gain(4) = 52 B. */
    const uint32_t size = 52u;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ADM, port_id, copp_id, token, CAS_ADM_CMD_SET_PP_PARAMS_V5);
    put32(buf + 32, 16u); /* payload_size = 12 + 4 */
    put32(buf + 36, CAS_AUDPROC_MODULE_ID_VOL_CTRL);
    put32(buf + 40, CAS_AUDPROC_PARAM_ID_MASTER_GAIN);
    put16(buf + 44, 4u);  /* param_size */
    put16(buf + 48, gain_q13);
    return size;
}

uint32_t cas_apr_adm_close(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t port_id, uint16_t copp_id)
{
    if (cap < CAS_APR_HDR_SIZE) return 0;
    zero(buf, CAS_APR_HDR_SIZE);
    fill_hdr(buf, CAS_APR_HDR_SIZE, CAS_APR_SVC_ADM, port_id, copp_id, token, CAS_ADM_CMD_DEVICE_CLOSE_V5);
    return CAS_APR_HDR_SIZE;
}

uint32_t cas_apr_adm_matrix_map_dir(uint8_t *buf, uint32_t cap, uint32_t token, uint32_t matrix_id, uint16_t session_id, uint16_t copp_id)
{
    /* ADM_CMD_MATRIX_MAP_ROUTINGS_V5 (audio_q6.ko adm_matrix_map): 36 B for 1 session, 1 COPP. */
    const uint32_t size = 36u;
    if (cap < size) return 0;
    zero(buf, size);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ADM, 0, 0, token, CAS_ADM_CMD_MATRIX_MAP_ROUTINGS_V5);
    put32(buf + 20, matrix_id);
    put32(buf + 24, 1u); /* num_sessions */
    put16(buf + 28, session_id);
    put16(buf + 30, 1u); /* num_copps */
    put16(buf + 32, copp_id);
    return size;
}

uint32_t cas_apr_adm_matrix_map(uint8_t *buf, uint32_t cap, uint32_t token, uint16_t session_id, uint16_t copp_id)
{
    return cas_apr_adm_matrix_map_dir(buf, cap, token, CAS_ADM_MATRIX_AUDIO_RX, session_id, copp_id);
}

static uint16_t asm_port(uint8_t session_id, uint8_t stream_id)
{
    return (uint16_t)(((uint16_t)session_id << 8) | stream_id);
}

uint32_t cas_apr_asm_open_write(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                uint16_t bit_width)
{
    const uint32_t size = 36u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_STREAM_CMD_OPEN_WRITE_V3);
    put32(buf + 20, 0u); /* mode_flags */
    put16(buf + 24, 0u); /* sink_endpointype */
    put16(buf + 26, bit_width);
    put32(buf + 28, CAS_ASM_TOPOLOGY_DEFAULT);
    put32(buf + 32, CAS_ASM_MEDIA_FMT_PCM_V2);
    return size;
}

uint32_t cas_apr_asm_open_read(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                               uint16_t bit_width)
{
    /* ASM_STREAM_CMD_OPEN_READ_V3 (0x10db4): hdr(20) + mode_flags(4) + src_ep(4) + preproc(4) + enc_cfg(4) + bps(2) + res(2) = 40 B. */
    const uint32_t size = 40u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_STREAM_CMD_OPEN_READ_V3);
    put32(buf + 20, 0u); /* mode_flags = legacy */
    put32(buf + 24, 0u); /* src_endpointype = DEVICE_MATRIX */
    put32(buf + 28, CAS_ASM_TOPOLOGY_NONE);
    put32(buf + 32, CAS_ASM_MEDIA_FMT_PCM_V2);
    put16(buf + 36, bit_width);
    put16(buf + 38, 0u);
    return size;
}

uint32_t cas_apr_asm_set_volume(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                uint16_t gain_q13)
{
    /* ASM_STREAM_CMD_SET_PP_PARAMS_V2 (0x10da1, audio_q6.ko q6asm_set_volume + q6asm_set_pp_params):
     * hdr(20) + in-band lsw/msw/handle(12) + payload_size(4) + param_data_v2(12) + master_gain(4) = 52 B. */
    const uint32_t size = 52u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_STREAM_CMD_SET_PP_PARAMS_V2);
    put32(buf + 32, 16u); /* payload_size = 12 + 4 */
    put32(buf + 36, CAS_AUDPROC_MODULE_ID_VOL_CTRL);
    put32(buf + 40, CAS_AUDPROC_PARAM_ID_MASTER_GAIN);
    put16(buf + 44, 4u);  /* param_size */
    put16(buf + 48, gain_q13);
    return size;
}

uint32_t cas_apr_asm_mem_map_dir(uint8_t *buf, uint32_t cap, uint8_t session_id, uint8_t dir, uint32_t addr_lsw, uint32_t addr_msw,
                                 uint32_t size_bytes)
{
    /* Sent to ASM service port 0 with token = (session_id << 8) | (dir & 1). */
    const uint32_t size = 40u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint32_t token = ((uint32_t)session_id << 8) | (dir & 1u);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, 0, 0, token, CAS_ASM_CMD_SHARED_MEM_MAP_REGIONS);
    put16(buf + 20, CAS_ASM_SHMEM8_4K_POOL);
    put16(buf + 22, 1u); /* num_regions */
    put32(buf + 24, 0u); /* property_flag = physical */
    put32(buf + 28, addr_lsw);
    put32(buf + 32, addr_msw);
    put32(buf + 36, size_bytes);
    return size;
}

uint32_t cas_apr_asm_mem_map(uint8_t *buf, uint32_t cap, uint8_t session_id, uint32_t addr_lsw, uint32_t addr_msw,
                             uint32_t size_bytes)
{
    return cas_apr_asm_mem_map_dir(buf, cap, session_id, 0u, addr_lsw, addr_msw, size_bytes);
}

uint32_t cas_apr_asm_mem_unmap_dir(uint8_t *buf, uint32_t cap, uint8_t session_id, uint8_t dir, uint32_t mem_map_handle)
{
    const uint32_t size = 24u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint32_t token = ((uint32_t)session_id << 8) | (dir & 1u);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, 0, 0, token, CAS_ASM_CMD_SHARED_MEM_UNMAP);
    put32(buf + 20, mem_map_handle);
    return size;
}

uint32_t cas_apr_asm_mem_unmap(uint8_t *buf, uint32_t cap, uint8_t session_id, uint32_t mem_map_handle)
{
    return cas_apr_asm_mem_unmap_dir(buf, cap, session_id, 0u, mem_map_handle);
}

uint32_t cas_apr_asm_media_fmt_pcm(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                   uint32_t sample_rate, uint16_t channels, uint16_t bit_width)
{
    const uint32_t size = 44u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_DATA_CMD_MEDIA_FMT_V2);
    put32(buf + 20, 20u); /* fmt_blk_size */
    put16(buf + 24, channels);
    put16(buf + 26, bit_width);
    put32(buf + 28, sample_rate);
    put16(buf + 32, 1u);  /* is_signed */
    buf[36] = 1u; /* FL */
    buf[37] = channels >= 2u ? 2u : 0u; /* FR */
    return size;
}

uint32_t cas_apr_asm_enc_cfg_pcm(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                 uint32_t sample_rate, uint16_t channels, uint16_t bit_width)
{
    /* ASM_STREAM_CMD_SET_ENCDEC_PARAM (0x10c10) + ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2 (0x10da3) = 56 B. */
    const uint32_t size = 56u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_STREAM_CMD_SET_ENCDEC_PARAM);
    put32(buf + 20, CAS_ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2);
    put32(buf + 24, 28u); /* param_size = 8 (encblk) + 20 (pcm cfg) */
    put32(buf + 28, 0u);  /* frames_per_buf */
    put32(buf + 32, 20u); /* enc_cfg_blk_size */
    put16(buf + 36, channels);
    put16(buf + 38, bit_width);
    put32(buf + 40, sample_rate);
    put16(buf + 44, 1u);  /* is_signed */
    put16(buf + 46, 0u);  /* reserved */
    if (channels == 1u) {
        buf[48] = 4u; /* PCM_CHANNEL_FC */
    } else {
        buf[48] = 1u; /* PCM_CHANNEL_FL */
        buf[49] = channels >= 2u ? 2u : 0u; /* PCM_CHANNEL_FR */
    }
    return size;
}

uint32_t cas_apr_asm_run(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id)
{
    const uint32_t size = 32u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_SESSION_CMD_RUN_V2);
    /* flags=0 (immediate), time_lsw=0, time_msw=0 */
    return size;
}

uint32_t cas_apr_asm_close(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id)
{
    if (cap < CAS_APR_HDR_SIZE) return 0;
    zero(buf, CAS_APR_HDR_SIZE);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, CAS_APR_HDR_SIZE, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_STREAM_CMD_CLOSE);
    return CAS_APR_HDR_SIZE;
}

uint32_t cas_apr_asm_write(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                           uint32_t addr_lsw, uint32_t addr_msw, uint32_t mem_map_handle, uint32_t size_bytes, uint32_t seq_id)
{
    const uint32_t size = 52u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_DATA_CMD_WRITE_V2);
    put32(buf + 20, addr_lsw);
    put32(buf + 24, addr_msw);
    put32(buf + 28, mem_map_handle);
    put32(buf + 32, size_bytes);
    put32(buf + 36, seq_id);
    /* timestamp_lsw=0, timestamp_msw=0, flags=0 (no timestamp) */
    return size;
}

uint32_t cas_apr_asm_read(uint8_t *buf, uint32_t cap, uint32_t token, uint8_t session_id, uint8_t stream_id,
                          uint32_t addr_lsw, uint32_t addr_msw, uint32_t mem_map_handle, uint32_t size_bytes, uint32_t seq_id)
{
    /* ASM_DATA_CMD_READ_V2 (0x10dac): hdr(20) + addr_lsw(4) + addr_msw(4) + mem_map_handle(4) + buf_size(4) + seq_id(4) = 40 B. */
    const uint32_t size = 40u;
    if (cap < size) return 0;
    zero(buf, size);
    const uint16_t port = asm_port(session_id, stream_id);
    fill_hdr(buf, (uint16_t)size, CAS_APR_SVC_ASM, port, port, token, CAS_ASM_DATA_CMD_READ_V2);
    put32(buf + 20, addr_lsw);
    put32(buf + 24, addr_msw);
    put32(buf + 28, mem_map_handle);
    put32(buf + 32, size_bytes);
    put32(buf + 36, seq_id);
    return size;
}
