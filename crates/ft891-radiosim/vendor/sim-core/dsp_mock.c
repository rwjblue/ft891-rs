/*
 * Virtual DSP 02-05 control-plane responder on MAIN SCI2.
 * Clean-room freestanding MIT C99 implementation.
 */
#include "dsp_mock.h"

static void zero_bytes(void *p, size_t n)
{
    uint8_t *b = (uint8_t *)p;
    size_t i;
    for (i = 0; i < n; ++i) {
        b[i] = 0u;
    }
}

static void push_tx(struct ft891_dsp_mock *d, uint8_t b)
{
    if (d->tx_count >= FT891_DSP_TX_QUEUE_SIZE) {
        return;
    }
    d->tx_q[d->tx_tail] = b;
    d->tx_tail = (uint8_t)((d->tx_tail + 1u) % FT891_DSP_TX_QUEUE_SIZE);
    d->tx_count++;
}

void ft891_dsp_init(struct ft891_dsp_mock *d)
{
    zero_bytes(d, sizeof(*d));
    d->state.version_major = 0x02u;
    d->state.version_minor = 0x05u;
    d->state.smeter_raw = 0x20u; /* quiet S3-ish idle noise floor */
    d->state.tx_comp_raw = 0x00u;
    d->state.zerobeat_status = 0x0000u;
    d->dvs_enabled = 1u;
    d->dvs_duration_ms[0] = FT891_DSP_DVS_DEFAULT_CH0_MS;
    d->dvs_duration_ms[1] = FT891_DSP_DVS_DEFAULT_CH1_MS;
    /* CH1 and CH2 start populated; CH3..CH5 start empty. */
    d->dvs_empty_mask = 0x1cu;
}

void ft891_dsp_reset_runtime(struct ft891_dsp_mock *d)
{
    uint8_t dvs_empty_mask = d->dvs_empty_mask;
    uint32_t dvs_erase_delay_ms = d->dvs_erase_delay_ms;
    uint32_t dvs_error_delay_ms = d->dvs_error_delay_ms;
    uint32_t dvs_event_seq = d->dvs_event_seq;
    uint32_t dvs_duration_ms[FT891_DSP_DVS_CHANNELS];
    unsigned i;
    for (i = 0u; i < FT891_DSP_DVS_CHANNELS; ++i) {
        dvs_duration_ms[i] = d->dvs_duration_ms[i];
    }
    ft891_dsp_init(d);
    d->dvs_enabled = 1u;
    d->dvs_empty_mask = dvs_empty_mask;
    d->dvs_erase_delay_ms = dvs_erase_delay_ms;
    d->dvs_error_delay_ms = dvs_error_delay_ms;
    d->dvs_event_seq = dvs_event_seq;
    for (i = 0u; i < FT891_DSP_DVS_CHANNELS; ++i) {
        d->dvs_duration_ms[i] = dvs_duration_ms[i];
    }
}

void ft891_dsp_set_dvs_playback(struct ft891_dsp_mock *d,
                                uint32_t duration_ms,
                                uint8_t empty_mask)
{
    unsigned i;
    uint8_t mask = (uint8_t)(empty_mask & 0x1fu);
    for (i = 0u; i < FT891_DSP_DVS_CHANNELS; ++i) {
        if ((mask & (uint8_t)(1u << i)) != 0u || duration_ms == 0u) {
            d->dvs_duration_ms[i] = 0u;
            mask |= (uint8_t)(1u << i);
        } else {
            d->dvs_duration_ms[i] = duration_ms;
        }
    }
    d->dvs_enabled = 1u;
    d->dvs_empty_mask = mask;
}

void ft891_dsp_set_dvs_channel(struct ft891_dsp_mock *d,
                               uint8_t ch,
                               uint32_t duration_ms,
                               int empty)
{
    if (ch >= FT891_DSP_DVS_CHANNELS) {
        return;
    }
    d->dvs_enabled = 1u;
    if (empty || duration_ms == 0u) {
        d->dvs_duration_ms[ch] = 0u;
        d->dvs_empty_mask |= (uint8_t)(1u << ch);
    } else {
        d->dvs_duration_ms[ch] = duration_ms;
        d->dvs_empty_mask &= (uint8_t)~(1u << ch);
    }
}

/* DSP 02-05: dsp_cmd_table_init (0x1180ef84) sets these 53 halfwords
 * in dsp_reg_valid_mask (0x1183210c), tested by the receiver at 0x1180eba8. */
static int dsp_write_enabled(uint8_t op)
{
    return op == 0x10u || op == 0x21u || op == 0x22u || op == 0x25u ||
           (op >= 0x31u && op <= 0x38u) || (op >= 0x3bu && op <= 0x3eu) ||
           (op >= 0x40u && op <= 0x47u) || (op >= 0x4au && op <= 0x4cu) ||
           (op >= 0x51u && op <= 0x52u) || (op >= 0x55u && op <= 0x69u) ||
           (op >= 0x70u && op <= 0x72u);
}

/* Control-plane prediction, one dispatch per relevant command. DSP 02-05
 * selects the width source at 0x118037ec (switch at 0x1181ebe4). Every
 * mode change invalidates the incoming cache at 0x11802f04, so only the
 * active comparison needs storage here. Preserve all seven input words.
 * This does not run the coefficient builders or predict audio timing. */
static void update_rx_filter(struct ft891_dsp_mock *d, uint8_t op)
{
    static const uint8_t source[] = {
        0x33u, 0x32u, 0x34u, 0x35u, 0x36u, 0x37u, 0x38u, 0x34u, 0x35u, 0x36u
    };
    /* Limit predictions to known table domains; never clamp a raw command. */
    static const uint8_t sizes[] = {21u, 21u, 17u, 17u, 17u, 4u, 3u};
    uint16_t mode = d->state.regs[0x31];
    unsigned slot;
    uint16_t code;

    if (op == 0x31u) {
        d->mode_seen = 1u;
    } else {
        d->width_seen |= (uint8_t)(1u << (op - 0x32u));
    }
    if (!d->mode_seen || mode >= sizeof(source)) {
        d->filter_op = 0u;
        return;
    }
    slot = source[mode] - 0x32u;
    code = d->state.width_code[slot];
    if (!(d->width_seen & (1u << slot)) || code >= sizes[slot]) {
        d->filter_op = 0u;
        return;
    }
    if (!d->filter_op || d->filter_mode != mode || d->filter_code != code) {
        d->filter_mode = (uint8_t)mode;
        d->filter_op = source[mode];
        d->filter_code = code;
        ++d->filter_rebuilds;
    }
}

static void apply_3byte_cmd(struct ft891_dsp_mock *d, uint8_t op, uint8_t lo, uint8_t hi)
{
    uint16_t arg = (uint16_t)((uint16_t)lo | ((uint16_t)hi << 8));
    struct ft891_dsp_state *s = &d->state;
    struct ft891_dsp_cmd_entry *ent = &d->log[d->log_head % FT891_DSP_LOG_SIZE];

    ent->op = op;
    ent->lo = lo;
    ent->hi = hi;
    ent->_pad = 0u;
    ent->arg = arg;
    ent->_pad2 = 0u;
    d->log_head = (d->log_head + 1u) % FT891_DSP_LOG_SIZE;
    d->log_total++;
    s->cmd_count++;
    push_tx(d, 0x06u); /* ACK even when the receiver ignores the payload. */

    if (!dsp_write_enabled(op)) {
        return;
    }
    s->regs[op] = arg;
    switch (op) {
    case 0x10u: s->tx_active = (uint8_t)(arg & 0xffu); break;
    case 0x22u: s->zerobeat_status = arg; break; /* 0xa2 has no meter refresh */
    case 0x31u:
        s->rx_mode = (uint8_t)(arg & 0xffu);
        update_rx_filter(d, op);
        break;
    case 0x32u: case 0x33u: case 0x34u: case 0x35u:
    case 0x36u: case 0x37u: case 0x38u:
        s->width_code[op - 0x32u] = arg;
        update_rx_filter(d, op);
        break;
    case 0x3bu: s->manual_notch = arg; break;
    case 0x3cu: s->agc_enable = (uint8_t)(arg & 0xffu); break;
    case 0x3du: s->agc_atten = arg; break;
    case 0x3eu: s->band_gain = arg; break;
    case 0x40u: s->agc_delay = arg; break;
    case 0x41u: s->rx_if_shift = arg; break;
    case 0x42u: s->cw_pitch_10hz = arg; break;
    case 0x45u: s->dnr_level = arg; break;
    case 0x46u: s->auto_notch = arg; break;
    case 0x47u: {
        uint8_t op_nibble = (uint8_t)(hi & 0xf0u);
        uint8_t raw_ch = (uint8_t)(hi & 0x0fu);
        uint32_t err_delay = d->dvs_error_delay_ms
            ? d->dvs_error_delay_ms
            : FT891_DSP_DVS_DEFAULT_ERROR_DELAY_MS;
        uint32_t erase_delay = d->dvs_erase_delay_ms
            ? d->dvs_erase_delay_ms
            : FT891_DSP_DVS_DEFAULT_ERASE_DELAY_MS;

        if (op_nibble == 0x30u) {
            /* Erase one channel (0..4) or all channels (0x3f00). */
            unsigned i;
            d->dvs_active = 0u;
            d->dvs_mode = FT891_DSP_DVS_MODE_IDLE;
            d->dvs_elapsed_ms = 0u;
            d->dvs_remaining_ms = 0u;
            d->dvs_pending_valid = 0u;
            if (raw_ch == 0x0fu) {
                for (i = 0u; i < FT891_DSP_DVS_CHANNELS; ++i) {
                    d->dvs_duration_ms[i] = 0u;
                }
                d->dvs_empty_mask = 0x1fu;
                d->dvs_active = 1u;
                d->dvs_mode = FT891_DSP_DVS_MODE_ERASING;
                d->dvs_active_ch = 0x0fu;
                d->dvs_active_status = 0x3fu;
                d->dvs_remaining_ms = erase_delay;
                d->dvs_event_seq++;
            } else if (raw_ch < FT891_DSP_DVS_CHANNELS) {
                d->dvs_duration_ms[raw_ch] = 0u;
                d->dvs_empty_mask |= (uint8_t)(1u << raw_ch);
                d->dvs_active = 1u;
                d->dvs_mode = FT891_DSP_DVS_MODE_ERASING;
                d->dvs_active_ch = raw_ch;
                d->dvs_active_status = (uint8_t)(0x30u | raw_ch);
                d->dvs_remaining_ms = erase_delay;
                d->dvs_event_seq++;
            }
        } else if (op_nibble == 0x10u) {
            /* Record start: requires an erased/empty slot (0xFFFF header on DSP 02-05). */
            d->dvs_active = 0u;
            d->dvs_mode = FT891_DSP_DVS_MODE_IDLE;
            d->dvs_elapsed_ms = 0u;
            d->dvs_remaining_ms = 0u;
            d->dvs_pending_valid = 0u;
            if (raw_ch < FT891_DSP_DVS_CHANNELS) {
                if ((d->dvs_empty_mask & (uint8_t)(1u << raw_ch)) != 0u) {
                    d->dvs_active = 1u;
                    d->dvs_mode = FT891_DSP_DVS_MODE_RECORDING;
                    d->dvs_active_ch = raw_ch;
                    d->dvs_active_status = (uint8_t)(0x10u | raw_ch);
                    d->dvs_remaining_ms = FT891_DSP_DVS_MAX_RECORD_MS;
                } else {
                    d->dvs_active = 1u;
                    d->dvs_mode = FT891_DSP_DVS_MODE_ERROR;
                    d->dvs_active_ch = raw_ch;
                    d->dvs_active_status = (uint8_t)(0x40u | raw_ch);
                    d->dvs_remaining_ms = err_delay;
                }
                d->dvs_event_seq++;
            }
        } else if (op_nibble == 0x20u) {
            /* Playback start: emits [0xC7, 0x20|ch] on EOF or [0xC7, 0x40|ch] if empty. */
            d->dvs_active = 0u;
            d->dvs_mode = FT891_DSP_DVS_MODE_IDLE;
            d->dvs_elapsed_ms = 0u;
            d->dvs_remaining_ms = 0u;
            d->dvs_pending_valid = 0u;
            if (raw_ch < FT891_DSP_DVS_CHANNELS) {
                if ((d->dvs_empty_mask & (uint8_t)(1u << raw_ch)) != 0u ||
                    d->dvs_duration_ms[raw_ch] == 0u) {
                    d->dvs_active = 1u;
                    d->dvs_mode = FT891_DSP_DVS_MODE_ERROR;
                    d->dvs_active_ch = raw_ch;
                    d->dvs_active_status = (uint8_t)(0x40u | raw_ch);
                    d->dvs_remaining_ms = err_delay;
                } else {
                    d->dvs_active = 1u;
                    d->dvs_mode = FT891_DSP_DVS_MODE_PLAYING;
                    d->dvs_active_ch = raw_ch;
                    d->dvs_active_status = (uint8_t)(0x20u | raw_ch);
                    d->dvs_remaining_ms = d->dvs_duration_ms[raw_ch];
                }
                d->dvs_event_seq++;
            }
        } else if (op_nibble == 0x00u) {
            /* Stop: commits recording duration + [0xC7, 0x10|ch], or cancels playback/erase. */
            if (d->dvs_active && d->dvs_mode == FT891_DSP_DVS_MODE_RECORDING &&
                d->dvs_active_ch < FT891_DSP_DVS_CHANNELS) {
                uint8_t ch = d->dvs_active_ch;
                uint32_t rec_ms = d->dvs_elapsed_ms > 0u ? d->dvs_elapsed_ms : 1u;
                if (rec_ms > FT891_DSP_DVS_MAX_RECORD_MS) {
                    rec_ms = FT891_DSP_DVS_MAX_RECORD_MS;
                }
                d->dvs_duration_ms[ch] = rec_ms;
                d->dvs_empty_mask &= (uint8_t)~(1u << ch);
                d->dvs_active = 0u;
                d->dvs_mode = FT891_DSP_DVS_MODE_IDLE;
                d->dvs_remaining_ms = 0u;
                d->dvs_pending_valid = 1u;
                d->dvs_pending_status = (uint8_t)(0x10u |
                    (raw_ch < FT891_DSP_DVS_CHANNELS ? raw_ch : ch));
                d->dvs_event_seq++;
            } else {
                if (d->dvs_active || d->dvs_pending_valid ||
                    d->dvs_mode != FT891_DSP_DVS_MODE_IDLE) {
                    d->dvs_event_seq++;
                }
                d->dvs_active = 0u;
                d->dvs_mode = FT891_DSP_DVS_MODE_IDLE;
                d->dvs_remaining_ms = 0u;
                d->dvs_pending_valid = 0u;
            }
        }
        break;
    }
    case 0x4au: s->contour_freq = arg; break;
    case 0x4bu: s->contour_level = arg; break;
    case 0x4cu: s->contour_width = arg; break;
    case 0x51u: s->tx_mode = (uint8_t)(arg & 0xffu); break;
    case 0x55u: s->tx_passband = arg; break;
    case 0x56u: s->tx_proc_level = arg; break;
    case 0x59u: s->tx_if_shift = arg; break;
    case 0x5au: s->cw_wave_shape = arg; break;
    case 0x5bu: s->tx_tone = arg; break;
    case 0x5cu: case 0x5du: case 0x5eu:
    case 0x5fu: case 0x60u: case 0x61u:
    case 0x62u: case 0x63u: case 0x64u:
        s->tx_eq[op - 0x5cu] = arg;
        break;
    case 0x65u: s->rx_hcut_freq = arg; break;
    case 0x66u: s->rx_hcut_slope = arg; break;
    case 0x67u: s->rx_lcut_freq = arg; break;
    case 0x68u: s->rx_lcut_slope = arg; break;
    case 0x69u: s->apf = arg; break;
    case 0x70u: s->scope_gain = arg; break;
    case 0x71u: s->nb_cfg = arg; break;
    case 0x72u: s->nb_level = arg; break;
    default:
        break;
    }
}

void ft891_dsp_rx_byte(struct ft891_dsp_mock *d, uint8_t b)
{
    /* One-byte polls (high bit set: 0xf0, 0xa1, 0xa2, 0xa5, or generic 0x80+ poll). */
    if (d->rx_pos == 0u && (b & 0x80u) != 0u) {
        d->state.poll_count++;
        switch (b) {
        case 0xf0u:
            d->state.link_ready = 1u;
            /* dsp_rx_dispatch: byte0 = minor (0x05), byte1 = major (0x02) -> DSP 02-05 */
            push_tx(d, d->state.version_minor);
            push_tx(d, d->state.version_major);
            return;
        case 0xa1u:
            push_tx(d, d->state.smeter_raw);
            push_tx(d, 0x00u);
            return;
        case 0xa2u:
            push_tx(d, (uint8_t)(d->state.zerobeat_status & 0xffu));
            push_tx(d, (uint8_t)((d->state.zerobeat_status >> 8) & 0xffu));
            return;
        case 0xa5u:
            push_tx(d, d->state.tx_comp_raw);
            push_tx(d, 0x00u);
            return;
        default: {
            uint16_t v = d->state.regs[b & 0x7fu];
            push_tx(d, (uint8_t)(v & 0xffu));
            push_tx(d, (uint8_t)((v >> 8) & 0xffu));
            return;
        }
        }
    }

    d->rx_buf[d->rx_pos++] = b;
    if (d->rx_pos == 3u) {
        d->rx_pos = 0u;
        apply_3byte_cmd(d, d->rx_buf[0], d->rx_buf[1], d->rx_buf[2]);
    }
}

void ft891_dsp_tick_ms(struct ft891_dsp_mock *d)
{
    if (!d->dvs_active) {
        return;
    }
    d->dvs_elapsed_ms++;
    if (d->dvs_remaining_ms > 0u) {
        d->dvs_remaining_ms--;
    }
    if (d->dvs_remaining_ms == 0u) {
        if (d->dvs_mode == FT891_DSP_DVS_MODE_RECORDING &&
            d->dvs_active_ch < FT891_DSP_DVS_CHANNELS) {
            d->dvs_duration_ms[d->dvs_active_ch] = FT891_DSP_DVS_MAX_RECORD_MS;
            d->dvs_empty_mask &= (uint8_t)~(1u << d->dvs_active_ch);
        }
        d->dvs_active = 0u;
        d->dvs_mode = FT891_DSP_DVS_MODE_IDLE;
        d->dvs_pending_valid = 1u;
        d->dvs_pending_status = d->dvs_active_status;
        d->dvs_event_seq++;
    }
}

int ft891_dsp_try_emit_async(struct ft891_dsp_mock *d)
{
    if (!d->dvs_pending_valid) {
        return 0;
    }
    /* Wait until no ACK/poll-reply bytes are queued and no 3-byte command is
     * mid-frame before emitting an async [0xC7, status] notification. */
    if (d->tx_count != 0u || d->rx_pos != 0u) {
        return 0;
    }
    push_tx(d, 0xc7u);
    push_tx(d, d->dvs_pending_status);
    d->dvs_pending_valid = 0u;
    return 1;
}

int ft891_dsp_pop_tx(struct ft891_dsp_mock *d, uint8_t *out)
{
    if (d->tx_count == 0u) {
        return 0;
    }
    *out = d->tx_q[d->tx_head];
    d->tx_head = (uint8_t)((d->tx_head + 1u) % FT891_DSP_TX_QUEUE_SIZE);
    d->tx_count--;
    return 1;
}
