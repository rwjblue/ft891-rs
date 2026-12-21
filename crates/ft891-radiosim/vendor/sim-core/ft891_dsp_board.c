/* Clean-room MIT C99 TMS320C6746 / FT-891 DSP peripheral board implementation.
 *
 * Zero OS/libc runtime dependencies (freestanding C99).
 */
#include "ft891_dsp_board.h"

/* ---- Freestanding sin(x) matching IEEE-754 double precision ---- */

static double dsp_sin(double x)
{
    /* Cody-Waite 2-part 2*pi reduction for high accuracy across large sample counts */
    static const double TWO_PI_HI = 6.28318530717958623200;
    static const double TWO_PI_LO = 2.44929359829470641379e-16;
    static const double PI        = 3.14159265358979323846;
    static const double HALF_PI   = 1.57079632679489661923;
    int64_t k = (int64_t)(x / TWO_PI_HI);
    double r = (x - (double)k * TWO_PI_HI) - (double)k * TWO_PI_LO;
    double r2, term, sum;
    unsigned i;

    while (r > PI) r -= TWO_PI_HI;
    while (r < -PI) r += TWO_PI_HI;
    if (r > HALF_PI) r = PI - r;
    else if (r < -HALF_PI) r = -PI - r;

    r2 = r * r;
    term = r;
    sum = r;
    for (i = 1u; i <= 10u; ++i) {
        term = -term * r2 / (double)((2u * i) * (2u * i + 1u));
        sum += term;
    }
    return sum;
}

/* ---- Byte FIFO helpers ---- */

static inline int fifo_empty(const struct ft891_dsp_fifo *f)
{
    return f->count == 0u;
}

static void fifo_push(struct ft891_dsp_fifo *f, uint8_t b)
{
    if (f->count == FT891_DSP_UART_FIFO_CAP) {
        f->head = (uint8_t)((f->head + 1u) % FT891_DSP_UART_FIFO_CAP);
        f->count--;
    }
    f->buf[f->tail] = b;
    f->tail = (uint8_t)((f->tail + 1u) % FT891_DSP_UART_FIFO_CAP);
    f->count++;
}

static uint8_t fifo_pop(struct ft891_dsp_fifo *f)
{
    uint8_t v;
    if (f->count == 0u) return 0u;
    v = f->buf[f->head];
    f->head = (uint8_t)((f->head + 1u) % FT891_DSP_UART_FIFO_CAP);
    f->count--;
    return v;
}

static void fifo_clear(struct ft891_dsp_fifo *f)
{
    f->head = 0u;
    f->tail = 0u;
    f->count = 0u;
}

/* ---- L2 RAM helpers ---- */

static inline uint16_t read_l2_u16(const struct ft891_dsp_board *b, uint32_t addr)
{
    uint32_t off = addr - FT891_DSP_L2_BASE;
    return (uint16_t)((uint16_t)b->l2_ram[off] | ((uint16_t)b->l2_ram[off + 1u] << 8));
}

static inline uint32_t read_l2_u32(const struct ft891_dsp_board *b, uint32_t addr)
{
    uint32_t off = addr - FT891_DSP_L2_BASE;
    return (uint32_t)b->l2_ram[off]
         | ((uint32_t)b->l2_ram[off + 1u] << 8)
         | ((uint32_t)b->l2_ram[off + 2u] << 16)
         | ((uint32_t)b->l2_ram[off + 3u] << 24);
}

static inline void write_l2_u32(struct ft891_dsp_board *b, uint32_t addr, uint32_t val)
{
    uint32_t off = addr - FT891_DSP_L2_BASE;
    b->l2_ram[off]      = (uint8_t)val;
    b->l2_ram[off + 1u] = (uint8_t)(val >> 8);
    b->l2_ram[off + 2u] = (uint8_t)(val >> 16);
    b->l2_ram[off + 3u] = (uint8_t)(val >> 24);
}

/* ---- INTC event routing ---- */

static void raise_intc_event(struct ft891_dsp_board *b, unsigned evt)
{
    unsigned n;
    if (evt >= 128u) return;
    b->intc_evtflag[evt >> 5] |= (1u << (evt & 31u));
    for (n = 4u; n < 16u; ++n) {
        unsigned mapped = (b->intc_mux[n >> 2] >> ((n & 3u) * 8u)) & 0x7fu;
        if (mapped == evt) {
            c674x_irq(&b->cpu, n);
        }
    }
}

/* ---- Subword & PSC helpers ---- */

static uint64_t extract_subword(uint32_t word, uint32_t addr, unsigned size)
{
    uint32_t shifted = word >> ((addr & 3u) * 8u);
    if (size == 1u) return shifted & 0xffu;
    if (size == 2u) return shifted & 0xffffu;
    return (uint64_t)shifted;
}

static uint32_t psc_read(const uint32_t *mdctl, const uint32_t *mdstat, uint32_t off)
{
    if (off == 0x128u) return 0u; /* PTSTAT = 0 (idle) */
    if (off >= 0x800u && off < 0x880u) return mdstat[(off - 0x800u) >> 2];
    if (off >= 0xa00u && off < 0xa80u) return mdctl[(off - 0xa00u) >> 2];
    return 0u;
}

static void psc_write(uint32_t *mdctl, uint32_t *mdstat, uint32_t off, uint32_t val)
{
    if (off >= 0xa00u && off < 0xa80u) {
        uint32_t idx = (off - 0xa00u) >> 2;
        mdctl[idx] = val;
        mdstat[idx] = (mdstat[idx] & ~0x3fu) | (val & 0x1fu);
    }
}

/* ---- UART0 peripheral ---- */

static void on_uart_tx_byte(struct ft891_dsp_board *b, uint8_t byte)
{
    if (b->active_uart_cmd >= 0 && (uint8_t)b->active_uart_cmd < b->uart_cmd_count) {
        struct ft891_dsp_uart_cmd *cmd = &b->uart_cmds[(uint8_t)b->active_uart_cmd];
        if (cmd->sent_cycle >= 0 && cmd->reply_len < cmd->expected_reply) {
            uint64_t latency;
            if (cmd->first_reply_cycle < 0) cmd->first_reply_cycle = (int64_t)b->cpu.cycle;
            cmd->last_reply_cycle = (int64_t)b->cpu.cycle;
            if (cmd->reply_len < FT891_DSP_UART_CMD_BYTES) {
                cmd->reply[cmd->reply_len] = byte;
            }
            cmd->reply_len++;
            latency = b->cpu.cycle - (uint64_t)cmd->sent_cycle;
            if (latency > b->uart_max_reply_latency_cycles) {
                b->uart_max_reply_latency_cycles = latency;
            }
            if (cmd->reply_len >= cmd->expected_reply) {
                b->active_uart_cmd = -1;
                if (b->next_uart_cmd < b->uart_cmd_count) {
                    b->next_uart_cmd_inject_cycle = b->cpu.cycle + 40000ULL;
                }
            }
        }
    }
}

static void inject_uart_rx_bytes(struct ft891_dsp_board *b, const uint8_t *bytes, uint8_t len)
{
    uint8_t i;
    for (i = 0u; i < len; ++i) {
        fifo_push(&b->uart_rx, bytes[i]);
        b->uart_rx_count++;
    }
    if ((b->uart_ier & 1u) != 0u && !fifo_empty(&b->uart_rx)) {
        raise_intc_event(b, 0x26u);
    }
}

static void maybe_arm_deferred_timed_cmd(struct ft891_dsp_board *b);

static uint32_t uart0_read(struct ft891_dsp_board *b, uint32_t off)
{
    switch (off) {
    case 0x00u: {
        uint32_t v = (uint32_t)fifo_pop(&b->uart_rx);
        maybe_arm_deferred_timed_cmd(b);
        return v;
    }
    case 0x04u: return b->uart_ier;
    case 0x08u: {
        uint32_t fifo_bits = ((b->uart_fcr & 1u) != 0u) ? 0xc0u : 0x00u;
        if ((b->uart_ier & 1u) != 0u && !fifo_empty(&b->uart_rx)) {
            return fifo_bits | 0x04u; /* RDA */
        }
        if ((b->uart_ier & 2u) != 0u && !b->uart_tx_busy && b->uart_tx_int_pending) {
            b->uart_tx_int_pending = 0u;
            return fifo_bits | 0x02u; /* THRE */
        }
        return fifo_bits | 0x01u; /* No interrupt pending */
    }
    case 0x0cu: return b->uart_lcr;
    case 0x10u: return b->uart_mcr;
    case 0x14u: {
        uint32_t lsr = 0u;
        if (!fifo_empty(&b->uart_rx)) lsr |= 0x01u; /* DR */
        if (!b->uart_tx_busy) lsr |= 0x60u;          /* THRE | TEMT */
        return lsr;
    }
    case 0x20u: return b->uart_dll;
    case 0x24u: return b->uart_dlh;
    case 0x30u: return b->uart_pwremu;
    case 0x34u: return b->uart_mdr;
    default: return 0u;
    }
}

static void uart0_write(struct ft891_dsp_board *b, uint32_t off, uint32_t val)
{
    switch (off) {
    case 0x00u: {
        uint8_t byte = (uint8_t)(val & 0xffu);
        uint32_t div;
        uint64_t byte_cycles;
        b->uart_tx_count++;
        fifo_push(&b->uart_tx, byte);
        on_uart_tx_byte(b, byte);
        b->uart_tx_busy = 1u;
        b->uart_tx_int_pending = 0u;
        div = ((b->uart_dlh & 0xffu) << 8) | (b->uart_dll & 0xffu);
        byte_cycles = (div > 0u) ? (10ULL * 16ULL * (uint64_t)div * 2ULL) : 4000ULL;
        if (byte_cycles > 96000ULL) byte_cycles = 96000ULL;
        b->next_uart_tx_done_cycle = b->cpu.cycle + byte_cycles;
        break;
    }
    case 0x04u: {
        uint32_t prev = b->uart_ier;
        b->uart_ier = val & 0x0fu;
        if ((b->uart_ier & 1u) != 0u && !fifo_empty(&b->uart_rx)) {
            raise_intc_event(b, 0x26u);
        }
        if ((b->uart_ier & 2u) != 0u && (prev & 2u) == 0u && !b->uart_tx_busy) {
            b->uart_tx_int_pending = 1u;
            raise_intc_event(b, 0x26u);
        }
        break;
    }
    case 0x08u:
        b->uart_fcr = val & 0xffu;
        if ((val & 0x02u) != 0u) {
            fifo_clear(&b->uart_rx);
            maybe_arm_deferred_timed_cmd(b);
        }
        if ((val & 0x04u) != 0u) fifo_clear(&b->uart_tx);
        break;
    case 0x0cu: b->uart_lcr = val & 0xffu; break;
    case 0x10u: b->uart_mcr = val & 0xffu; break;
    case 0x20u: b->uart_dll = val & 0xffu; break;
    case 0x24u: b->uart_dlh = val & 0xffu; break;
    case 0x30u: b->uart_pwremu = val; break;
    case 0x34u: b->uart_mdr = val & 0xffu; break;
    default: break;
    }
}

/* ---- SPI1 dynamic timing ---- */

static uint64_t compute_spi1_transfer_cycles(const struct ft891_dsp_board *b, int use_wdelay)
{
    uint32_t fmt0 = b->spi1_regs[0x50u >> 2];
    uint32_t charlen = fmt0 & 0x1fu;
    uint32_t prescale = (fmt0 >> 8) & 0xffu;
    uint64_t cycles;
    if (charlen == 0u) charlen = 16u;
    cycles = (uint64_t)charlen * 2ULL * ((uint64_t)prescale + 1ULL);
    if (use_wdelay) {
        uint32_t wdelay = (fmt0 >> 24) & 0x3fu;
        if (wdelay > 0u) cycles += 2ULL * ((uint64_t)wdelay + 2ULL);
    }
    return (cycles < 16ULL) ? 16ULL : cycles;
}

static void schedule_spi1_transfer(struct ft891_dsp_board *b, int use_wdelay)
{
    b->next_spi1_cycle = b->cpu.cycle + compute_spi1_transfer_cycles(b, use_wdelay);
}

static void complete_spi1_transfer(struct ft891_dsp_board *b)
{
    uint32_t spi_int0;
    b->next_spi1_cycle = UINT64_MAX;
    b->spi1_buf = (b->mock_adc_sample & 0x3ffu) << 2;
    b->spi1_intvec1 = 0x24u; /* RX buffer full */
    b->spi1_transfers++;
    if (b->cpu.gie_enabled_cycle != UINT64_MAX) {
        b->spi1_steady_transfers++;
        if (b->spi1_first_steady_cycle < 0) b->spi1_first_steady_cycle = (int64_t)b->cpu.cycle;
        b->spi1_last_steady_cycle = (int64_t)b->cpu.cycle;
    }
    spi_int0 = b->spi1_regs[0x08u >> 2];
    if ((spi_int0 & (1u << 8)) != 0u) {
        raise_intc_event(b, 0x2bu);
    }
}

/* ---- Profiler helpers ---- */

static void prof_record_minmax(uint64_t val,
                               uint64_t *count,
                               uint64_t *min_out,
                               uint64_t *max_out,
                               uint64_t *sum_out)
{
    if (*count == 0ULL) {
        *min_out = val;
        *max_out = val;
    } else {
        if (val < *min_out) *min_out = val;
        if (val > *max_out) *max_out = val;
    }
    (*count)++;
    *sum_out += val;
}

static void prof_sync_gp1(struct ft891_dsp_board *b)
{
    uint64_t now = b->cpu.cycle;
    if (now > b->profile.gp1_last_cycle) {
        uint64_t dt = now - b->profile.gp1_last_cycle;
        if ((b->gpio_out01 & (1u << 16)) != 0u) {
            b->profile.gp1_0_high_cycles += dt;
        }
        if ((b->gpio_out01 & (1u << 17)) != 0u) {
            b->profile.gp1_1_high_cycles += dt;
        }
        b->profile.gp1_last_cycle = now;
    }
}

static void prof_on_gpio01_change(struct ft891_dsp_board *b, uint32_t prev, uint32_t next)
{
    uint64_t now = b->cpu.cycle;
    uint32_t diff = prev ^ next;
    if ((diff & (1u << 16)) != 0u) {
        if ((next & (1u << 16)) != 0u) {
            b->profile.gp1_0_rise_cycle = now;
            b->profile.gp1_0_active = 1u;
        } else if (b->profile.gp1_0_active) {
            uint64_t dur = (now >= b->profile.gp1_0_rise_cycle)
                               ? (now - b->profile.gp1_0_rise_cycle)
                               : 0ULL;
            prof_record_minmax(dur,
                               &b->profile.gp1_0_pulse_count,
                               &b->profile.gp1_0_cycles_min,
                               &b->profile.gp1_0_cycles_max,
                               &b->profile.gp1_0_cycles_sum);
            b->profile.gp1_0_active = 0u;
        }
    }
    if ((diff & (1u << 17)) != 0u) {
        if ((next & (1u << 17)) != 0u) {
            b->profile.gp1_1_rise_cycle = now;
            b->profile.gp1_1_active = 1u;
        } else if (b->profile.gp1_1_active) {
            uint64_t dur = (now >= b->profile.gp1_1_rise_cycle)
                               ? (now - b->profile.gp1_1_rise_cycle)
                               : 0ULL;
            prof_record_minmax(dur,
                               &b->profile.gp1_1_pulse_count,
                               &b->profile.gp1_1_cycles_min,
                               &b->profile.gp1_1_cycles_max,
                               &b->profile.gp1_1_cycles_sum);
            if (dur > FT891_DSP_FRAME4MS_BUDGET_CYCLES) {
                b->profile.frame4ms_overruns++;
            }
            b->profile.gp1_1_active = 0u;
        }
    }
}

void ft891_dsp_board_finalize_profile(struct ft891_dsp_board *b)
{
    prof_sync_gp1(b);
    if (!b->profile.finalized) {
        if (b->profile.in_int5 && b->cpu.cycle > b->profile.int5_start_cycle) {
            uint64_t dur = b->cpu.cycle - b->profile.int5_start_cycle;
            if (dur > FT891_DSP_INT5_BUDGET_CYCLES) {
                b->profile.int5_overruns++;
            }
        }
        if (b->profile.gp1_1_active && b->cpu.cycle > b->profile.gp1_1_rise_cycle) {
            uint64_t dur = b->cpu.cycle - b->profile.gp1_1_rise_cycle;
            if (dur > FT891_DSP_FRAME4MS_BUDGET_CYCLES) {
                b->profile.frame4ms_overruns++;
            }
        }
        b->profile.finalized = 1u;
    }
}

/* ---- McASP0 + EDMA3CC 3 kHz ping-pong audio ---- */

static void maybe_start_audio_stream(struct ft891_dsp_board *b)
{
    int rx_active, tx_active, edma_rx;
    if (b->audio_stream_started) return;
    rx_active = (b->mcasp_gblctl & 0x1cu) == 0x1cu;
    tx_active = (b->mcasp_gblctl & 0x1c00u) == 0x1c00u;
    edma_rx = (b->edma_eer & 1u) != 0u;
    if (rx_active && tx_active && edma_rx) {
        b->audio_stream_started = 1u;
        b->next_audio_cycle = b->cpu.cycle + FT891_DSP_AUDIO_PERIOD;
        b->profile.dma_tick_count = 0ULL;
        b->profile.frame4ms_window_cycle_start = b->cpu.cycle;
        b->profile.frame4ms_window_active_start = b->cpu.active_cycles;
        b->profile.frame4ms_window_audio_overruns_start = b->audio_frame_overruns;
    }
}

static void reload_param_set(struct ft891_dsp_board *b, unsigned ch, uint32_t link_byte_off)
{
    uint32_t rel, src_idx, dst_idx;
    unsigned i;
    if (link_byte_off == 0xffffu) return;
    rel = (link_byte_off >= 0x4000u && link_byte_off < 0x5000u)
        ? (link_byte_off - 0x4000u)
        : link_byte_off;
    if (rel + 32u > 0x1000u) return;
    src_idx = rel >> 2;
    dst_idx = ch * 8u;
    for (i = 0u; i < 8u; ++i) {
        b->edma_param[dst_idx + i] = b->edma_param[src_idx + i];
    }
}

static void run_audio_dma_transfer(struct ft891_dsp_board *b)
{
    b->next_audio_cycle = b->cpu.cycle + FT891_DSP_AUDIO_PERIOD;

    /* Per-4 ms AF-frame (12 exact 122,880-cycle DMA ticks) active-cycle profiling */
    b->profile.dma_tick_count++;
    if ((b->profile.dma_tick_count % FT891_DSP_FRAME4MS_INT5_TICKS) == 0ULL) {
        uint64_t delta_total = (b->cpu.cycle >= b->profile.frame4ms_window_cycle_start)
                                   ? (b->cpu.cycle - b->profile.frame4ms_window_cycle_start)
                                   : 0ULL;
        uint64_t delta_active = (b->cpu.active_cycles >= b->profile.frame4ms_window_active_start)
                                    ? (b->cpu.active_cycles - b->profile.frame4ms_window_active_start)
                                    : 0ULL;
        /* Subtract any small pipeline-drain overshoot in the wall-cycle window so a
         * busy-wait main loop with 0 IDLE cycles is not falsely flagged on IRQ drain jitter. */
        if (delta_total > FT891_DSP_FRAME4MS_BUDGET_CYCLES
            && delta_active > FT891_DSP_FRAME4MS_BUDGET_CYCLES) {
            uint64_t excess = delta_total - FT891_DSP_FRAME4MS_BUDGET_CYCLES;
            delta_active = (delta_active > excess) ? (delta_active - excess) : 0ULL;
        }
        prof_record_minmax(delta_active,
                           &b->profile.frame4ms_count,
                           &b->profile.frame4ms_active_min,
                           &b->profile.frame4ms_active_max,
                           &b->profile.frame4ms_active_sum);
        if (delta_active > FT891_DSP_FRAME4MS_BUDGET_CYCLES
            || b->audio_frame_overruns > b->profile.frame4ms_window_audio_overruns_start) {
            b->profile.frame4ms_overruns++;
        }
        b->profile.frame4ms_window_cycle_start = b->cpu.cycle;
        b->profile.frame4ms_window_active_start = b->cpu.active_cycles;
        b->profile.frame4ms_window_audio_overruns_start = b->audio_frame_overruns;
    }

    /* Channel 0 (RX): McASP0 -> L2 RAM using live PaRAM 0 */
    if ((b->edma_eer & 1u) != 0u) {
        uint32_t opt0 = b->edma_param[0];
        uint32_t abcnt0 = b->edma_param[2];
        uint32_t dst0 = b->edma_param[3];
        uint32_t link0 = b->edma_param[5] & 0xffffu;
        uint32_t acnt0 = abcnt0 & 0xffffu;
        uint32_t bcnt0 = (abcnt0 >> 16) & 0xffffu;
        uint32_t total = acnt0 * ((bcnt0 > 0u) ? bcnt0 : 1u);
        if (dst0 >= FT891_DSP_L2_BASE && dst0 <= FT891_DSP_L2_END
            && total <= FT891_DSP_L2_END - dst0) {
            uint32_t off;
            if (b->audio_rx_cb != NULL) {
                for (off = 0u; off + 8u <= total; off += 8u) {
                    int32_t s0 = 0, s1 = 0;
                    b->audio_rx_cb(b->audio_cb_ctx, &s0, &s1);
                    write_l2_u32(b, dst0 + off, (uint32_t)s0);
                    write_l2_u32(b, dst0 + off + 4u, (uint32_t)s1);
                    b->rx_sample_counter += 2ULL;
                }
                if (off + 4u <= total) {
                    int32_t s0 = 0, s1 = 0;
                    b->audio_rx_cb(b->audio_cb_ctx, &s0, &s1);
                    write_l2_u32(b, dst0 + off, (uint32_t)s0);
                    b->rx_sample_counter++;
                }
            } else {
                for (off = 0u; off + 4u <= total; off += 4u) {
                    int32_t sample = (int32_t)(dsp_sin((double)(b->rx_sample_counter++) * 0.13089969) * 32768.0);
                    write_l2_u32(b, dst0 + off, (uint32_t)sample);
                }
            }
        }
        reload_param_set(b, 0u, link0);
        if ((opt0 & (1u << 20)) != 0u) {
            uint32_t tcc = (opt0 >> 12) & 0x3fu;
            if (tcc < 32u) {
                b->edma_ipr |= (1u << tcc);
                if ((b->edma_ier & (1u << tcc)) != 0u) {
                    raise_intc_event(b, 0x08u);
                }
            }
        }
    }

    /* Channel 1 (TX): L2 RAM -> McASP0 using live PaRAM 1 */
    if ((b->edma_eer & 2u) != 0u) {
        uint32_t abcnt1 = b->edma_param[8u + 2u];
        uint32_t src1 = b->edma_param[8u + 1u];
        uint32_t link1 = b->edma_param[8u + 5u] & 0xffffu;
        uint32_t acnt1 = abcnt1 & 0xffffu;
        uint32_t bcnt1 = (abcnt1 >> 16) & 0xffffu;
        uint32_t total = acnt1 * ((bcnt1 > 0u) ? bcnt1 : 1u);
        if (src1 >= FT891_DSP_L2_BASE && src1 <= FT891_DSP_L2_END
            && total <= FT891_DSP_L2_END - src1) {
            uint32_t base_off = src1 - FT891_DSP_L2_BASE;
            uint32_t i;
            for (i = 0u; i < total; ++i) {
                b->tx_audio_checksum ^= (uint64_t)b->l2_ram[base_off + i];
                b->tx_audio_checksum *= 0x100000001b3ULL;
            }
            if (b->audio_tx_cb != NULL) {
                uint32_t off;
                for (off = 0u; off + 8u <= total; off += 8u) {
                    int32_t s0 = (int32_t)read_l2_u32(b, src1 + off);
                    int32_t s1 = (int32_t)read_l2_u32(b, src1 + off + 4u);
                    b->audio_tx_cb(b->audio_cb_ctx, s0, s1);
                }
                if (off + 4u <= total) {
                    int32_t s0 = (int32_t)read_l2_u32(b, src1 + off);
                    b->audio_tx_cb(b->audio_cb_ctx, s0, 0);
                }
            }
            b->tx_audio_blocks++;
        }
        reload_param_set(b, 1u, link1);
    }
}

/* ---- Timer64P2 (0x01f0c000) ---- */

static void update_timer2_schedule(struct ft891_dsp_board *b)
{
    uint32_t tcr = b->timer2_regs[0x20u >> 2];
    uint32_t enamode12 = (tcr >> 6) & 3u;
    uint32_t prd12 = b->timer2_regs[0x18u >> 2];
    if (enamode12 != 0u && prd12 != 0u) {
        uint64_t presc = (b->timer2_prescale > 0ULL) ? b->timer2_prescale : 1ULL;
        uint64_t period = ((uint64_t)prd12 * 2ULL) / presc;
        if (period < 1000ULL) period = 1000ULL;
        if (b->next_timer2_cycle == UINT64_MAX) {
            b->next_timer2_cycle = b->cpu.cycle + period;
        }
    } else {
        b->next_timer2_cycle = UINT64_MAX;
    }
}

static void fire_timer2(struct ft891_dsp_board *b)
{
    uint32_t tcr = b->timer2_regs[0x20u >> 2];
    uint32_t enamode12 = (tcr >> 6) & 3u;
    uint32_t prd12 = b->timer2_regs[0x18u >> 2];
    uint32_t intctl;
    if (enamode12 == 2u && prd12 != 0u) {
        uint64_t presc = (b->timer2_prescale > 0ULL) ? b->timer2_prescale : 1ULL;
        uint64_t period = ((uint64_t)prd12 * 2ULL) / presc;
        if (period < 1000ULL) period = 1000ULL;
        b->next_timer2_cycle = b->cpu.cycle + period;
    } else {
        b->next_timer2_cycle = UINT64_MAX;
    }
    intctl = b->timer2_regs[0x44u >> 2];
    b->timer2_regs[0x44u >> 2] = intctl | 0x02u; /* PRDINTSTAT12 */
    if ((intctl & 0x01u) != 0u) {
        raise_intc_event(b, 0x19u);
    }
}

/* ---- EMIFA CS2 DVS backing store & JEDEC CFI NOR model ---- */

static uint8_t dvs_read_byte(const struct ft891_dsp_board *b, uint32_t addr)
{
    uint32_t i;
    if (b->dvs_nor_buf != NULL && addr >= FT891_DSP_EMIFA_SBL_END) {
        uint32_t off = addr - FT891_DSP_EMIFA_SBL_END;
        if (off < b->dvs_nor_size) {
            return b->dvs_nor_buf[off];
        }
        return 0xffu;
    }
    for (i = 0u; i < b->dvs_store_count; ++i) {
        if (b->dvs_store[i].valid && b->dvs_store[i].addr == addr) {
            return b->dvs_store[i].val;
        }
    }
    return 0xffu;
}

static void dvs_write_byte(struct ft891_dsp_board *b, uint32_t addr, uint8_t val)
{
    uint32_t i;
    if (b->dvs_nor_buf != NULL && addr >= FT891_DSP_EMIFA_SBL_END) {
        uint32_t off = addr - FT891_DSP_EMIFA_SBL_END;
        if (off < b->dvs_nor_size) {
            b->dvs_nor_buf[off] = val;
        }
        return;
    }
    for (i = 0u; i < b->dvs_store_count; ++i) {
        if (b->dvs_store[i].valid && b->dvs_store[i].addr == addr) {
            b->dvs_store[i].val = val;
            return;
        }
    }
    if (b->dvs_store_count < FT891_DSP_DVS_STORE_CAP) {
        b->dvs_store[b->dvs_store_count].addr = addr;
        b->dvs_store[b->dvs_store_count].val = val;
        b->dvs_store[b->dvs_store_count].valid = 1u;
        b->dvs_store_count++;
    }
}

static void dvs_program_byte(struct ft891_dsp_board *b, uint32_t addr, uint8_t val)
{
    if (b->dvs_nor_buf != NULL && addr >= FT891_DSP_EMIFA_SBL_END) {
        uint32_t off = addr - FT891_DSP_EMIFA_SBL_END;
        if (off < b->dvs_nor_size) {
            b->dvs_nor_buf[off] &= val;
        }
        return;
    }
    dvs_write_byte(b, addr, (uint8_t)(dvs_read_byte(b, addr) & val));
}

static void dvs_erase_sector(struct ft891_dsp_board *b, uint32_t sector_base)
{
    uint32_t i;
    if (sector_base < FT891_DSP_EMIFA_SBL_END || sector_base >= FT891_DSP_EMIFA_CS2_END) {
        return;
    }
    if (b->dvs_nor_buf != NULL) {
        uint32_t off = sector_base - FT891_DSP_EMIFA_SBL_END;
        if (off < b->dvs_nor_size) {
            uint32_t rem = b->dvs_nor_size - off;
            uint32_t n = (rem < FT891_DSP_CFI_SECTOR_SIZE) ? rem : FT891_DSP_CFI_SECTOR_SIZE;
            for (i = 0u; i < n; ++i) {
                b->dvs_nor_buf[off + i] = 0xffu;
            }
        }
    }
    for (i = 0u; i < b->dvs_store_count; ++i) {
        if (b->dvs_store[i].valid
            && b->dvs_store[i].addr >= sector_base
            && b->dvs_store[i].addr < sector_base + FT891_DSP_CFI_SECTOR_SIZE) {
            b->dvs_store[i].valid = 0u;
        }
    }
}

static void dvs_trip_sbl_fault(struct ft891_dsp_board *b, uint32_t addr)
{
    b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
    b->dvs_cfi_wbuf_expected = 0u;
    b->dvs_cfi_wbuf_loaded = 0u;
    b->emifa_sbl_faults++;
    b->dvs_guard_trip = FT891_DSP_GUARD_EMIFA_SBL;
    b->dvs_guard_pc = b->cpu.pc;
    b->dvs_guard_addr = addr;
    c674x_set_fault(&b->cpu, C674X_FAULT_FLASH_WRITE, addr);
}

static void dvs_cfi_handle_write(struct ft891_dsp_board *b,
                                 uint32_t addr,
                                 unsigned size,
                                 uint32_t val)
{
    uint16_t hw = (uint16_t)(val & 0xffffu);
    int is_unlock_555 = (size == 2u && addr == (FT891_DSP_EMIFA_CS2_BASE + 0x0aaau));
    /* C674x STH to 0x60000555 drops bit 0 on the 16-bit bus (0x60000554); accept both. */
    int is_unlock_2aa = (size == 2u && (addr & ~1u) == (FT891_DSP_EMIFA_CS2_BASE + 0x0554u));

    switch (b->dvs_cfi_state) {
    case FT891_DSP_CFI_IDLE:
        if (is_unlock_555 && hw == 0x00aau) {
            b->dvs_cfi_state = FT891_DSP_CFI_UNLOCK1;
            return;
        }
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        return;

    case FT891_DSP_CFI_UNLOCK1:
        if (is_unlock_2aa && hw == 0x0055u) {
            b->dvs_cfi_state = FT891_DSP_CFI_UNLOCK2;
            return;
        }
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        return;

    case FT891_DSP_CFI_UNLOCK2:
        if (is_unlock_555 && hw == 0x0080u) {
            b->dvs_cfi_state = FT891_DSP_CFI_ERASE_SETUP;
            return;
        }
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        if (size == 2u && addr < FT891_DSP_EMIFA_CS2_END && hw == 0x0025u) {
            b->dvs_cfi_sector_base = addr & ~(FT891_DSP_CFI_SECTOR_SIZE - 1u);
            b->dvs_cfi_wbuf_expected = 0u;
            b->dvs_cfi_wbuf_loaded = 0u;
            b->dvs_cfi_state = FT891_DSP_CFI_WBUF_COUNT;
            return;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        return;

    case FT891_DSP_CFI_ERASE_SETUP:
        if (is_unlock_555 && hw == 0x00aau) {
            b->dvs_cfi_state = FT891_DSP_CFI_ERASE_UNLOCK1;
            return;
        }
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        return;

    case FT891_DSP_CFI_ERASE_UNLOCK1:
        if (is_unlock_2aa && hw == 0x0055u) {
            b->dvs_cfi_state = FT891_DSP_CFI_ERASE_UNLOCK2;
            return;
        }
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        return;

    case FT891_DSP_CFI_ERASE_UNLOCK2:
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        if (size == 2u && addr < FT891_DSP_EMIFA_CS2_END && hw == 0x0030u) {
            dvs_erase_sector(b, addr & ~(FT891_DSP_CFI_SECTOR_SIZE - 1u));
            b->dvs_cfi_sectors_erased++;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        return;

    case FT891_DSP_CFI_WBUF_COUNT:
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        if (size == 2u
            && addr < FT891_DSP_EMIFA_CS2_END
            && (addr & ~(FT891_DSP_CFI_SECTOR_SIZE - 1u)) == b->dvs_cfi_sector_base
            && hw < FT891_DSP_CFI_WBUF_MAX) {
            b->dvs_cfi_wbuf_expected = (uint8_t)(hw + 1u);
            b->dvs_cfi_wbuf_loaded = 0u;
            b->dvs_cfi_state = FT891_DSP_CFI_WBUF_DATA;
            return;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        return;

    case FT891_DSP_CFI_WBUF_DATA:
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        if (size == 2u
            && addr + 1u < FT891_DSP_EMIFA_CS2_END
            && (addr & ~(FT891_DSP_CFI_SECTOR_SIZE - 1u)) == b->dvs_cfi_sector_base
            && b->dvs_cfi_wbuf_loaded < b->dvs_cfi_wbuf_expected
            && b->dvs_cfi_wbuf_loaded < FT891_DSP_CFI_WBUF_MAX) {
            uint32_t aligned = addr & ~1u;
            uint32_t page_base = aligned & ~(FT891_DSP_CFI_WBUF_PAGE_SIZE - 1u);
            if (b->dvs_cfi_wbuf_loaded == 0u) {
                b->dvs_cfi_wbuf_page_base = page_base;
            } else if (page_base != b->dvs_cfi_wbuf_page_base) {
                b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
                b->dvs_cfi_wbuf_expected = 0u;
                b->dvs_cfi_wbuf_loaded = 0u;
                return;
            }
            {
                uint8_t idx = b->dvs_cfi_wbuf_loaded++;
                b->dvs_cfi_wbuf_addr[idx] = aligned;
                b->dvs_cfi_wbuf_data[idx] = hw;
            }
            if (b->dvs_cfi_wbuf_loaded >= b->dvs_cfi_wbuf_expected) {
                b->dvs_cfi_state = FT891_DSP_CFI_WBUF_CONFIRM;
            }
            return;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        b->dvs_cfi_wbuf_expected = 0u;
        b->dvs_cfi_wbuf_loaded = 0u;
        return;

    case FT891_DSP_CFI_WBUF_CONFIRM:
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        if (size == 2u
            && addr < FT891_DSP_EMIFA_CS2_END
            && (addr & ~(FT891_DSP_CFI_SECTOR_SIZE - 1u)) == b->dvs_cfi_sector_base
            && hw == 0x0029u) {
            uint8_t k;
            for (k = 0u; k < b->dvs_cfi_wbuf_loaded; ++k) {
                uint32_t wa = b->dvs_cfi_wbuf_addr[k];
                uint16_t wd = b->dvs_cfi_wbuf_data[k];
                dvs_program_byte(b, wa, (uint8_t)(wd & 0xffu));
                dvs_program_byte(b, wa + 1u, (uint8_t)(wd >> 8));
            }
            b->dvs_cfi_wbuf_programs++;
        }
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        b->dvs_cfi_wbuf_expected = 0u;
        b->dvs_cfi_wbuf_loaded = 0u;
        return;

    default:
        b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
        }
        return;
    }
}

/* ---- MMIO Read / Write ---- */

uint64_t ft891_dsp_board_mmio_read(struct ft891_dsp_board *b, uint32_t addr, unsigned size)
{
    /* Hot steady-state peripherals first (UART0 polling, GPIO, SPI1, INTC) */
    /* UART0 (0x01c42000) */
    if ((addr & 0xfffff000u) == FT891_DSP_UART0_BASE) {
        return extract_subword(uart0_read(b, addr & 0xffu), addr, size);
    }
    /* GPIO (0x01e26000) */
    if ((addr & 0xfffff000u) == FT891_DSP_GPIO_BASE) {
        uint32_t off = addr & 0xffu;
        uint32_t word = 0u;
        if (off == 0x14u) word = b->gpio_out01;
        else if (off == 0x20u) {
            uint32_t dir01 = b->gpio_regs[0x10u >> 2];
            word = (b->gpio_in01 & dir01) | (b->gpio_out01 & ~dir01);
        } else if (off == 0x8cu) word = b->gpio_out67;
        else if (off == 0x98u) {
            uint32_t dir67 = b->gpio_regs[0x88u >> 2];
            word = (b->gpio_in67 & dir67) | (b->gpio_out67 & ~dir67);
        } else if ((off >> 2) < 64u) {
            word = b->gpio_regs[off >> 2];
        }
        return extract_subword(word, addr, size);
    }
    /* SPI1 (0x01f0e000) */
    if ((addr & 0xfffff000u) == FT891_DSP_SPI1_BASE) {
        uint32_t off = addr & 0xffu;
        uint32_t word = 0u;
        if (off == 0x40u) {
            word = b->spi1_buf;
            b->spi1_buf |= 0x80000000u; /* Mark RXEMPTY after read */
            b->spi1_intvec1 = 0u;
        } else if (off == 0x64u) {
            word = b->spi1_intvec1;
        } else if ((off >> 2) < 32u) {
            word = b->spi1_regs[off >> 2];
        }
        return extract_subword(word, addr, size);
    }
    /* C64x+ INTC (0x01800000..0x01800fff) */
    if ((addr & 0xfffff000u) == FT891_DSP_INTC_BASE) {
        uint32_t off = addr & 0xfffu;
        uint32_t word = 0u;
        if (off < 0x10u) word = b->intc_evtflag[off >> 2];
        else if (off >= 0x80u && off < 0x90u) word = b->intc_evtmask[(off - 0x80u) >> 2];
        else if (off >= 0xa0u && off < 0xb0u) {
            uint32_t idx = (off - 0xa0u) >> 2;
            word = b->intc_evtflag[idx] & ~b->intc_evtmask[idx];
        } else if (off >= 0x100u && off < 0x110u) {
            word = b->intc_mux[(off - 0x100u) >> 2];
        }
        return extract_subword(word, addr, size);
    }
    /* EMIFA CS2 (0x60000000..0x603fffff) */
    if (addr >= FT891_DSP_EMIFA_CS2_BASE && addr < FT891_DSP_EMIFA_CS2_END) {
        uint64_t out = 0u;
        unsigned i;
        for (i = 0u; i < size; ++i) {
            out |= (uint64_t)dvs_read_byte(b, addr + i) << (i * 8u);
        }
        return out;
    }
    /* PDCCMD (0x01810000) */
    if (addr == FT891_DSP_PDCCMD_ADDR) {
        return (uint64_t)b->pdccmd;
    }
    /* EDMA3CC (0x01c00000..0x01c07fff) */
    if ((addr & 0xffff8000u) == FT891_DSP_EDMA_BASE) {
        uint32_t off = addr & 0x7fffu;
        uint32_t word = 0u;
        if (off >= 0x4000u && off < 0x5000u) {
            word = b->edma_param[(off - 0x4000u) >> 2];
        } else if (off == 0x2220u || off == 0x1020u || off == 0x2230u || off == 0x1030u) {
            word = b->edma_eer;
        } else if (off == 0x2250u || off == 0x1050u || off == 0x2260u || off == 0x1060u) {
            word = b->edma_ier;
        } else if (off == 0x2268u || off == 0x1068u) {
            word = b->edma_ipr;
        } else if (off == 0x0300u || off == 0x0308u) {
            word = b->edma_emr;
        } else if ((off >> 2) < 0x1000u) {
            word = b->edma_regs[off >> 2];
        }
        return extract_subword(word, addr, size);
    }
    /* PSC0 (0x01c10000) */
    if ((addr & 0xfffff000u) == FT891_DSP_PSC0_BASE) {
        return extract_subword(psc_read(b->psc0_mdctl, b->psc0_mdstat, addr & 0xfffu), addr, size);
    }
    /* PLLC0 (0x01c11000) */
    if ((addr & 0xfffff000u) == FT891_DSP_PLLC0_BASE) {
        uint32_t off = addr & 0xfffu;
        uint32_t word = (off == 0x13cu) ? 0u : (((off >> 2) < 128u) ? b->pllc0_regs[off >> 2] : 0u);
        return extract_subword(word, addr, size);
    }
    /* SYSCFG0 (0x01c14000) */
    if ((addr & 0xfffff000u) == FT891_DSP_SYSCFG0_BASE) {
        uint32_t off = addr & 0xfffu;
        uint32_t word = ((off >> 2) < 128u) ? b->syscfg0_regs[off >> 2] : 0u;
        return extract_subword(word, addr, size);
    }
    /* McASP0 (0x01d00000..0x01d03fff) */
    if ((addr & 0xffffc000u) == FT891_DSP_MCASP0_BASE) {
        uint32_t off = addr & 0x3fffu;
        uint32_t word = 0u;
        if (off == 0x44u || off == 0x60u || off == 0xa0u) word = b->mcasp_gblctl;
        else if (off == 0x80u) word = b->mcasp_rstat;
        else if (off == 0xc0u) word = b->mcasp_xstat;
        else if ((off >> 2) < 0x500u) word = b->mcasp_regs[off >> 2];
        return extract_subword(word, addr, size);
    }
    /* PSC1 (0x01e27000) */
    if ((addr & 0xfffff000u) == FT891_DSP_PSC1_BASE) {
        return extract_subword(psc_read(b->psc1_mdctl, b->psc1_mdstat, addr & 0xfffu), addr, size);
    }
    /* ePWM1 (0x01f02000) */
    if ((addr & 0xfffff000u) == FT891_DSP_EPWM1_BASE) {
        uint32_t off = addr & 0xffu;
        if (size == 2u && (off >> 1) < 64u) {
            uint32_t v = b->epwm_regs[off >> 1];
            if (off == 0x0eu) v &= ~0x0300u;
            return v;
        }
        {
            uint32_t lo = ((off >> 1) < 64u) ? b->epwm_regs[off >> 1] : 0u;
            uint32_t hi = (((off + 2u) >> 1) < 64u) ? b->epwm_regs[(off + 2u) >> 1] : 0u;
            return extract_subword(lo | (hi << 16), addr, size);
        }
    }
    /* Timer64P2 (0x01f0c000) */
    if ((addr & 0xfffff000u) == FT891_DSP_TIMER2_BASE) {
        uint32_t off = addr & 0xffu;
        uint32_t word = ((off >> 2) < 32u) ? b->timer2_regs[off >> 2] : 0u;
        return extract_subword(word, addr, size);
    }
    return 0u;
}

static uint64_t earliest_pending_event_cycle(const struct ft891_dsp_board *b);

static inline void sync_cpu_run_limit(struct ft891_dsp_board *b)
{
    uint64_t e = earliest_pending_event_cycle(b);
    if (e < b->cpu.run_limit) {
        b->cpu.run_limit = e;
    }
}

static void maybe_arm_deferred_timed_cmd(struct ft891_dsp_board *b)
{
    if (b->timed_cmd_next < b->timed_cmd_count) {
        const struct ft891_dsp_timed_cmd *tc = &b->timed_cmds[b->timed_cmd_next];
        if (b->cpu.cycle >= tc->trigger_cycle
            && (unsigned)b->uart_rx.count + (unsigned)tc->len <= FT891_DSP_UART_FIFO_CAP) {
            b->next_timed_cmd_cycle = b->cpu.cycle;
            sync_cpu_run_limit(b);
        }
    }
}

static int board_stop_conditions_met(const struct ft891_dsp_board *b)
{
    if (b->target_min_int5 <= 0) return 0;
    if ((int64_t)b->int5_frames < b->target_min_int5) return 0;
    if (b->active_uart_cmd >= 0 || b->next_uart_cmd < b->uart_cmd_count) return 0;
    if (b->timed_cmd_next < b->timed_cmd_count) return 0;
    if (b->timed_cmds_injected > 0ULL) {
        if (b->uart_rx.count != 0u || b->uart_tx_busy) return 0;
        if (b->cpu.cycle < b->timed_cmd_settle_until_cycle) return 0;
        if (b->audio_stream_started && b->int5_frames < b->timed_cmd_settle_until_int5) return 0;
    }
    if (b->tx_toggle_enabled && !b->rx_return_observed) return 0;
    return 1;
}

int ft891_dsp_board_target_reached(const struct ft891_dsp_board *b)
{
    if (b->target_min_int5 <= 0) return 1;
    return board_stop_conditions_met(b);
}

static void maybe_check_stop_soon(struct ft891_dsp_board *b, uint64_t stop_at)
{
    if (board_stop_conditions_met(b)) {
        if (stop_at < b->cpu.run_limit) {
            b->cpu.run_limit = stop_at;
        }
    }
}

void ft891_dsp_board_mmio_write(struct ft891_dsp_board *b, uint32_t addr, unsigned size, uint64_t raw_val)
{
    uint32_t val = (uint32_t)raw_val;

    /* EMIFA NOR flash write-guard (0x60000000..0x68ffffff) */
    if (addr >= FT891_DSP_EMIFA_CS2_BASE && addr < FT891_DSP_EMIFA_GUARD_END) {
        if (addr >= FT891_DSP_EMIFA_NOR_END) {
            /* 0x68000000..0x68007fff are EMIFA controller config MMRs (written by stock
             * dsp_main before GIE=1: AWCC 0x68000004, CE2CFG 0x68000010). Guard any
             * post-boot write or any write above 0x68007fff. */
            if (addr < FT891_DSP_EMIFA_CFG_END && b->cpu.gie_enabled_cycle == UINT64_MAX) {
                return;
            }
            b->emifa_writes++;
            if (b->dvs_flash_guard) {
                b->dvs_guard_trip = FT891_DSP_GUARD_EMIFA_NOR;
                b->dvs_guard_pc = b->cpu.pc;
                b->dvs_guard_addr = addr;
                c674x_set_fault(&b->cpu, C674X_FAULT_FLASH_WRITE, addr);
            }
            return;
        }
        b->emifa_writes++;
        if (!b->dvs_flash_guard && b->dvs_cfi_enabled) {
            dvs_cfi_handle_write(b, addr, size, val);
            return;
        }
        if (addr < FT891_DSP_EMIFA_SBL_END) {
            dvs_trip_sbl_fault(b, addr);
            return;
        }
        if (b->dvs_flash_guard) {
            b->dvs_guard_trip = FT891_DSP_GUARD_EMIFA_NOR;
            b->dvs_guard_pc = b->cpu.pc;
            b->dvs_guard_addr = addr;
            c674x_set_fault(&b->cpu, C674X_FAULT_FLASH_WRITE, addr);
            return;
        }
        if (addr < FT891_DSP_EMIFA_CS2_END) {
            unsigned i;
            for (i = 0u; i < size; ++i) {
                dvs_write_byte(b, addr + i, (uint8_t)(raw_val >> (i * 8u)));
            }
        }
        return;
    }
    /* C64x+ INTC (0x01800000) */
    if ((addr & 0xfffff000u) == FT891_DSP_INTC_BASE) {
        uint32_t off = addr & 0xfffu;
        if (off >= 0x20u && off < 0x30u) {
            unsigned bank = (off - 0x20u) >> 2;
            unsigned bit;
            for (bit = 0u; bit < 32u; ++bit) {
                if ((val & (1u << bit)) != 0u) raise_intc_event(b, bank * 32u + bit);
            }
        } else if (off >= 0x40u && off < 0x50u) {
            b->intc_evtflag[(off - 0x40u) >> 2] &= ~val;
        } else if (off >= 0x80u && off < 0x90u) {
            b->intc_evtmask[(off - 0x80u) >> 2] = val;
        } else if (off >= 0x100u && off < 0x110u) {
            b->intc_mux[(off - 0x100u) >> 2] = val;
        }
        return;
    }
    /* PDCCMD (0x01810000): enforce Supervisor mode (TSR.CXM == 0, bits 7:6) */
    if (addr == FT891_DSP_PDCCMD_ADDR) {
        uint32_t cxm = (b->cpu.ctrl[C674X_CTRL_TSR] >> 6) & 3u;
        if (cxm != 0u) {
            c674x_set_fault(&b->cpu, C674X_FAULT_PRIVILEGE, addr);
            return;
        }
        b->pdccmd = val;
        return;
    }
    /* EDMA3CC (0x01c00000) */
    if ((addr & 0xffff8000u) == FT891_DSP_EDMA_BASE) {
        uint32_t off = addr & 0x7fffu;
        if (off >= 0x4000u && off < 0x5000u) {
            b->edma_param[(off - 0x4000u) >> 2] = val;
        } else if (off == 0x2230u || off == 0x1030u) {
            b->edma_eer |= val;
            maybe_start_audio_stream(b);
            sync_cpu_run_limit(b);
        } else if (off == 0x2228u || off == 0x1028u) {
            b->edma_eer &= ~val;
        } else if (off == 0x2260u || off == 0x1060u) {
            b->edma_ier |= val;
        } else if (off == 0x2258u || off == 0x1058u) {
            b->edma_ier &= ~val;
        } else if (off == 0x2270u || off == 0x1070u) {
            b->edma_ipr &= ~val;
        } else if (off == 0x0308u) {
            b->edma_emr &= ~val;
        } else if ((off >> 2) < 0x1000u) {
            b->edma_regs[off >> 2] = val;
        }
        return;
    }
    /* PSC0 */
    if ((addr & 0xfffff000u) == FT891_DSP_PSC0_BASE) {
        psc_write(b->psc0_mdctl, b->psc0_mdstat, addr & 0xfffu, val);
        return;
    }
    /* PLLC0 */
    if ((addr & 0xfffff000u) == FT891_DSP_PLLC0_BASE) {
        uint32_t off = addr & 0xfffu;
        if ((off >> 2) < 128u) b->pllc0_regs[off >> 2] = val;
        return;
    }
    /* SYSCFG0 */
    if ((addr & 0xfffff000u) == FT891_DSP_SYSCFG0_BASE) {
        uint32_t off = addr & 0xfffu;
        if ((off >> 2) < 128u) b->syscfg0_regs[off >> 2] = val;
        return;
    }
    /* UART0 */
    if ((addr & 0xfffff000u) == FT891_DSP_UART0_BASE) {
        uart0_write(b, addr & 0xffu, val);
        sync_cpu_run_limit(b);
        maybe_check_stop_soon(b, b->cpu.cycle + 1ULL);
        return;
    }
    /* McASP0 */
    if ((addr & 0xffffc000u) == FT891_DSP_MCASP0_BASE) {
        uint32_t off = addr & 0x3fffu;
        if (off == 0x44u) {
            b->mcasp_gblctl = val;
            maybe_start_audio_stream(b);
            sync_cpu_run_limit(b);
        } else if (off == 0x60u) {
            b->mcasp_gblctl = (b->mcasp_gblctl & ~0x1fu) | (val & 0x1fu);
            maybe_start_audio_stream(b);
            sync_cpu_run_limit(b);
        } else if (off == 0xa0u) {
            b->mcasp_gblctl = (b->mcasp_gblctl & ~0x1f00u) | (val & 0x1f00u);
            maybe_start_audio_stream(b);
            sync_cpu_run_limit(b);
        } else if (off == 0x80u) {
            b->mcasp_rstat &= ~val;
        } else if (off == 0xc0u) {
            b->mcasp_xstat &= ~val;
        } else if ((off >> 2) < 0x500u) {
            b->mcasp_regs[off >> 2] = val;
        }
        return;
    }
    /* GPIO */
    if ((addr & 0xfffff000u) == FT891_DSP_GPIO_BASE) {
        uint32_t off = addr & 0xffu;
        if (off == 0x14u || off == 0x18u || off == 0x1cu) {
            uint32_t prev = b->gpio_out01;
            prof_sync_gp1(b);
            if (off == 0x14u) b->gpio_out01 = val;
            else if (off == 0x18u) b->gpio_out01 |= val;
            else b->gpio_out01 &= ~val;
            prof_on_gpio01_change(b, prev, b->gpio_out01);
        } else if (off == 0x8cu) b->gpio_out67 = val;
        else if (off == 0x90u) b->gpio_out67 |= val;
        else if (off == 0x94u) b->gpio_out67 &= ~val;
        else if ((off >> 2) < 64u) b->gpio_regs[off >> 2] = val;
        return;
    }
    /* PSC1 */
    if ((addr & 0xfffff000u) == FT891_DSP_PSC1_BASE) {
        psc_write(b->psc1_mdctl, b->psc1_mdstat, addr & 0xfffu, val);
        return;
    }
    /* ePWM1 */
    if ((addr & 0xfffff000u) == FT891_DSP_EPWM1_BASE) {
        uint32_t off = addr & 0xffu;
        if (size == 2u && (off >> 1) < 64u) {
            b->epwm_regs[off >> 1] = (uint16_t)val;
            if (off == 0x14u) {
                b->epwm_cmpb_writes++;
                b->epwm_cmpb_last = (uint16_t)(val & 0xffffu);
            }
        } else if (size == 4u && ((off + 2u) >> 1) < 64u) {
            b->epwm_regs[off >> 1] = (uint16_t)val;
            b->epwm_regs[(off + 2u) >> 1] = (uint16_t)(val >> 16);
            if (off == 0x14u) {
                b->epwm_cmpb_writes++;
                b->epwm_cmpb_last = (uint16_t)(val & 0xffffu);
            } else if (off == 0x12u) {
                b->epwm_cmpb_writes++;
                b->epwm_cmpb_last = (uint16_t)((val >> 16) & 0xffffu);
            }
        }
        return;
    }
    /* Timer64P2 */
    if ((addr & 0xfffff000u) == FT891_DSP_TIMER2_BASE) {
        uint32_t off = addr & 0xffu;
        if (off == 0x44u) {
            uint32_t prev = b->timer2_regs[off >> 2];
            uint32_t next = (prev & ~0x03u) | (val & 0x01u);
            if ((val & 0x02u) == 0u) next |= (prev & 0x02u);
            b->timer2_regs[off >> 2] = next;
        } else if ((off >> 2) < 32u) {
            b->timer2_regs[off >> 2] = val;
        }
        if (off == 0x20u || off == 0x18u || off == 0x44u) {
            update_timer2_schedule(b);
            sync_cpu_run_limit(b);
        }
        return;
    }
    /* SPI1 */
    if ((addr & 0xfffff000u) == FT891_DSP_SPI1_BASE) {
        uint32_t off = addr & 0xffu;
        if ((off >> 2) < 32u) b->spi1_regs[off >> 2] = val;
        if (off == 0x38u || off == 0x3cu) {
            schedule_spi1_transfer(b, off == 0x3cu && (val & (1u << 26)) != 0u);
            sync_cpu_run_limit(b);
        }
        return;
    }
}

/* ---- Bus Callbacks ---- */

static uint64_t bus_mmio_read(void *ctx, uint32_t addr, unsigned size)
{
    return ft891_dsp_board_mmio_read((struct ft891_dsp_board *)ctx, addr, size);
}

static void bus_mmio_write(void *ctx, uint32_t addr, unsigned size, uint64_t val)
{
    ft891_dsp_board_mmio_write((struct ft891_dsp_board *)ctx, addr, size, val);
}

static void bus_on_l2_write(void *ctx, uint32_t addr, unsigned size, uint64_t val)
{
    struct ft891_dsp_board *b = (struct ft891_dsp_board *)ctx;
    /* Guard unexpected writes to dsp_dvs_state (0x11833300..0x11833327).
     * Stock DSP-02-05 performs 11 legitimate initialization writes inside dsp_dvs_init
     * (0x1180af44..0x1180afbf) during pre-GIE boot and zero writes afterward in RX/TX. */
    if (addr < FT891_DSP_ADDR_DVS_STATE_HI && addr + size > FT891_DSP_ADDR_DVS_STATE_LO) {
        int stock_boot_init = (b->cpu.gie_enabled_cycle == UINT64_MAX
                               && b->cpu.pc >= FT891_DSP_ADDR_DVS_INIT_LO
                               && b->cpu.pc < FT891_DSP_ADDR_DVS_INIT_HI);
        if (stock_boot_init) {
            b->dvs_state_init_writes++;
        } else {
            b->dvs_state_unexpected_writes++;
            if (b->dvs_flash_guard) {
                b->dvs_guard_trip = FT891_DSP_GUARD_DVS_STATE_WRITE;
                b->dvs_guard_pc = b->cpu.pc;
                b->dvs_guard_addr = addr;
                c674x_set_fault(&b->cpu, C674X_FAULT_FLASH_WRITE, addr);
                return;
            }
        }
    }
    if (size != 2u) return;
    if (addr == FT891_DSP_ADDR_AUDIO_FRAME_READY) {
        uint16_t prev = read_l2_u16(b, FT891_DSP_ADDR_AUDIO_FRAME_READY);
        uint16_t next = (uint16_t)(val & 0xffffu);
        if (next != 0u) {
            if (prev != 0u) b->audio_frame_overruns++;
            b->audio_frames_published++;
        } else if (prev != 0u) {
            b->audio_frames_consumed++;
        }
    } else if (addr == FT891_DSP_ADDR_TX_ACTIVE) {
        uint16_t next = (uint16_t)(val & 0xffffu);
        if (next != 0u) {
            b->tx_active_observed = 1u;
        } else if (b->tx_active_observed) {
            b->rx_return_observed = 1u;
            maybe_check_stop_soon(b, b->cpu.cycle + 1ULL);
        }
    }
}

static void bus_on_irq_accept(void *ctx, unsigned irq_num)
{
    struct ft891_dsp_board *b = (struct ft891_dsp_board *)ctx;
    if (irq_num < 16u) b->wakeups[irq_num]++;
    b->profile.irq_depth++;
    if (irq_num == 5u) {
        b->int5_frames++;
        if (!b->profile.in_int5) {
            b->profile.in_int5 = 1u;
            b->profile.int5_depth = b->profile.irq_depth;
            b->profile.int5_start_cycle = b->cpu.cycle;
        }
        if (b->next_uart_cmd == 0u && b->uart_cmd_count > 0u
            && b->next_uart_cmd_inject_cycle == UINT64_MAX
            && b->int5_frames >= 3u) {
            if (b->cpu.cycle < b->cpu.run_limit) b->cpu.run_limit = b->cpu.cycle;
        }
        if (b->tx_toggle_enabled) {
            if ((int64_t)b->int5_frames == b->tx_toggle_start_int5
                || (int64_t)b->int5_frames == b->tx_toggle_end_int5) {
                if (b->cpu.cycle < b->cpu.run_limit) b->cpu.run_limit = b->cpu.cycle;
            }
        }
        maybe_check_stop_soon(b, b->cpu.cycle);
    }
    if (irq_num == 7u) b->int7_wakeups++;
}

static void bus_on_irq_return(void *ctx)
{
    struct ft891_dsp_board *b = (struct ft891_dsp_board *)ctx;
    if (b->profile.in_int5 && b->profile.irq_depth == b->profile.int5_depth) {
        /* B.S2 IRP takes 5 delay slots before returning to IRP (lands at cycle + 6) */
        uint64_t end_cycle = b->cpu.cycle + 6ULL;
        uint64_t dur = (end_cycle >= b->profile.int5_start_cycle)
                           ? (end_cycle - b->profile.int5_start_cycle)
                           : 0ULL;
        prof_record_minmax(dur,
                           &b->profile.int5_count,
                           &b->profile.int5_cycles_min,
                           &b->profile.int5_cycles_max,
                           &b->profile.int5_cycles_sum);
        if (dur > FT891_DSP_INT5_BUDGET_CYCLES) {
            b->profile.int5_overruns++;
        }
        b->profile.in_int5 = 0u;
    }
    if (b->profile.irq_depth > 0u) {
        b->profile.irq_depth--;
    }
}

static void bus_on_guard_pc(void *ctx, uint32_t pc)
{
    struct ft891_dsp_board *b = (struct ft891_dsp_board *)ctx;
    b->dvs_guard_trip = FT891_DSP_GUARD_DVS_WRITER_PC;
    b->dvs_guard_pc = pc;
    b->dvs_guard_addr = pc;
    c674x_set_fault(&b->cpu, C674X_FAULT_FLASH_WRITE, pc);
}

static void sync_dvs_guards(struct ft891_dsp_board *b)
{
    if (b->dvs_flash_guard) {
        c674x_set_guard_pcs(&b->cpu, b->dvs_writer_pcs, b->dvs_writer_pc_count);
        b->cpu.bus.watch_write2_lo = FT891_DSP_ADDR_DVS_STATE_LO;
        b->cpu.bus.watch_write2_hi = FT891_DSP_ADDR_DVS_STATE_HI;
    } else {
        c674x_set_guard_pcs(&b->cpu, NULL, 0u);
        b->cpu.bus.watch_write2_lo = 0u;
        b->cpu.bus.watch_write2_hi = 0u;
    }
}

/* ---- Lifecycle & Configuration ---- */

static void reset_peripherals(struct ft891_dsp_board *b)
{
    unsigned i;
    for (i = 0u; i < 4u; ++i) {
        b->intc_evtflag[i] = 0u;
        b->intc_evtmask[i] = 0u;
        b->intc_mux[i] = 0x7f7f7f7fu;
    }
    for (i = 0u; i < 16u; ++i) b->wakeups[i] = 0u;
    b->pdccmd = 0u;
    b->megpd_sleep_cycles = 0u;
    b->idle_entries = 0u;
    b->megpd_idle_entries = 0u;
    b->idle_megpd_armed = 0u;

    for (i = 0u; i < 0x1000u; ++i) b->edma_regs[i] = 0u;
    for (i = 0u; i < 128u * 8u; ++i) b->edma_param[i] = 0u;
    b->edma_eer = 0u;
    b->edma_ier = 0u;
    b->edma_ipr = 0u;
    b->edma_emr = 0u;

    for (i = 0u; i < 32u; ++i) {
        b->psc0_mdctl[i] = 0u;
        b->psc0_mdstat[i] = 3u;
        b->psc1_mdctl[i] = 0u;
        b->psc1_mdstat[i] = 3u;
    }
    for (i = 0u; i < 128u; ++i) {
        b->pllc0_regs[i] = 0u;
        b->syscfg0_regs[i] = 0u;
    }

    fifo_clear(&b->uart_rx);
    fifo_clear(&b->uart_tx);
    b->uart_ier = 0u;
    b->uart_fcr = 0u;
    b->uart_lcr = 0u;
    b->uart_mcr = 0u;
    b->uart_dll = 0x2cu;
    b->uart_dlh = 0x01u;
    b->uart_pwremu = 0u;
    b->uart_mdr = 0u;
    b->uart_tx_busy = 0u;
    b->uart_tx_int_pending = 0u;
    b->next_uart_tx_done_cycle = UINT64_MAX;
    b->uart_tx_count = 0u;
    b->uart_rx_count = 0u;
    b->uart_cmd_count = 0u;
    b->active_uart_cmd = -1;
    b->next_uart_cmd = 0u;
    b->next_uart_cmd_inject_cycle = UINT64_MAX;
    b->uart_max_reply_latency_cycles = 0u;
    b->timed_cmd_count = 0u;
    b->timed_cmd_next = 0u;
    b->timed_cmds_injected = 0ULL;
    b->next_timed_cmd_cycle = UINT64_MAX;
    b->timed_cmd_settle_until_cycle = 0ULL;
    b->timed_cmd_settle_until_int5 = 0ULL;

    for (i = 0u; i < 0x500u; ++i) b->mcasp_regs[i] = 0u;
    b->mcasp_gblctl = 0u;
    b->mcasp_rstat = 0u;
    b->mcasp_xstat = 0u;
    b->audio_stream_started = 0u;
    b->next_audio_cycle = UINT64_MAX;
    b->int5_frames = 0u;
    b->audio_frames_published = 0u;
    b->audio_frames_consumed = 0u;
    b->audio_frame_overruns = 0u;
    b->tx_audio_blocks = 0u;
    b->tx_audio_checksum = 0xcbf29ce484222325ULL;
    b->rx_sample_counter = 0u;
    b->audio_cb_ctx = NULL;
    b->audio_rx_cb = NULL;
    b->audio_tx_cb = NULL;

    for (i = 0u; i < 64u; ++i) b->gpio_regs[i] = 0u;
    b->gpio_regs[0x10u >> 2] = 0xffffffffu;
    b->gpio_regs[0x88u >> 2] = 0xffffffffu;
    b->gpio_out01 = 0u;
    b->gpio_in01 = 1u << 28; /* GP1[12] bit 28: 1 = RX, 0 = TX */
    b->gpio_out67 = 0u;
    b->gpio_in67 = 0u;
    b->tx_toggle_enabled = 0u;
    b->tx_toggle_start_int5 = -1;
    b->tx_toggle_end_int5 = -1;
    b->tx_active_observed = 0u;
    b->rx_return_observed = 0u;

    for (i = 0u; i < 64u; ++i) b->epwm_regs[i] = 0u;
    b->epwm_cmpb_writes = 0u;
    b->epwm_cmpb_last = 0u;

    for (i = 0u; i < 32u; ++i) b->timer2_regs[i] = 0u;
    b->timer2_prescale = 1ULL;
    b->next_timer2_cycle = UINT64_MAX;

    for (i = 0u; i < 32u; ++i) b->spi1_regs[i] = 0u;
    b->spi1_buf = 0x80000000u; /* RXEMPTY = 1 */
    b->spi1_intvec1 = 0u;
    b->next_spi1_cycle = UINT64_MAX;
    b->spi1_transfers = 0u;
    b->spi1_steady_transfers = 0u;
    b->spi1_first_steady_cycle = -1;
    b->spi1_last_steady_cycle = -1;
    b->int7_wakeups = 0u;
    b->mock_adc_sample = 0x0240u;

    for (i = 0u; i < FT891_DSP_DVS_STORE_CAP; ++i) b->dvs_store[i].valid = 0u;
    b->dvs_store_count = 0u;
    b->dvs_cfi_enabled = 0u;
    b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
    b->dvs_cfi_wbuf_expected = 0u;
    b->dvs_cfi_wbuf_loaded = 0u;
    b->dvs_cfi_sector_base = 0u;
    b->dvs_cfi_wbuf_page_base = 0u;
    b->dvs_cfi_sectors_erased = 0ULL;
    b->dvs_cfi_wbuf_programs = 0ULL;
    b->emifa_writes = 0u;
    b->emifa_sbl_faults = 0u;

    b->dvs_flash_guard = 1u;
    b->dvs_guard_trip = FT891_DSP_GUARD_NONE;
    b->dvs_guard_pc = 0u;
    b->dvs_guard_addr = 0u;
    b->dvs_writer_pcs[0] = FT891_DSP_ADDR_DVS_FLASH_ERASE;
    b->dvs_writer_pcs[1] = FT891_DSP_ADDR_DVS_RECORD_APPEND;
    b->dvs_writer_pcs[2] = FT891_DSP_ADDR_DVS_RECORD_FLUSH;
    b->dvs_writer_pc_count = 3u;
    b->dvs_state_init_writes = 0ULL;
    b->dvs_state_unexpected_writes = 0ULL;

    {
        uint8_t *pp = (uint8_t *)&b->profile;
        size_t k;
        for (k = 0u; k < sizeof(b->profile); ++k) pp[k] = 0u;
    }

    b->max_cycles = 6000000ULL;
    b->target_min_int5 = -1;
    b->reached_main = 0u;
    b->reached_main_cycle = -1;
    b->stop_on_breakpoint = 0u;
    b->breakpoint_pc = 0u;
    b->cpu.watch_pc = FT891_DSP_ADDR_MAIN;
    b->cpu.watch_pc_cycle = -1;
    b->cpu.watch_pc_hit = 0u;
    sync_dvs_guards(b);
}

void ft891_dsp_board_init(struct ft891_dsp_board *b)
{
    uint32_t i;
    struct c674x_bus bus;
    {
        uint8_t *bp = (uint8_t *)&bus;
        size_t k;
        for (k = 0u; k < sizeof(bus); ++k) bp[k] = 0u;
    }
    for (i = 0u; i < FT891_DSP_L2_SIZE; ++i) b->l2_ram[i] = 0u;
    b->dvs_nor_buf = NULL;
    b->dvs_nor_size = 0u;
    bus.ctx = b;
    bus.mmio_read = bus_mmio_read;
    bus.mmio_write = bus_mmio_write;
    bus.l2_ram = b->l2_ram;
    bus.l2_base = FT891_DSP_L2_BASE;
    bus.l2_size = FT891_DSP_L2_SIZE;
    bus.on_l2_write = bus_on_l2_write;
    bus.watch_write_lo = FT891_DSP_ADDR_TX_ACTIVE & ~3u;
    bus.watch_write_hi = FT891_DSP_ADDR_AUDIO_FRAME_READY + 4u;
    bus.watch_write2_lo = FT891_DSP_ADDR_DVS_STATE_LO;
    bus.watch_write2_hi = FT891_DSP_ADDR_DVS_STATE_HI;
    bus.on_irq_accept = bus_on_irq_accept;
    bus.on_irq_return = bus_on_irq_return;
    bus.on_guard_pc = bus_on_guard_pc;
    c674x_init(&b->cpu, bus);
    c674x_attach_cache(&b->cpu, &b->pkt_cache);
    reset_peripherals(b);
}

void ft891_dsp_board_reset(struct ft891_dsp_board *b)
{
    c674x_reset(&b->cpu);
    reset_peripherals(b);
}

void ft891_dsp_board_load_l2(struct ft891_dsp_board *b, const uint8_t *buf, size_t len)
{
    size_t n = (len > FT891_DSP_L2_SIZE) ? FT891_DSP_L2_SIZE : len;
    size_t i;
    for (i = 0u; i < n; ++i) b->l2_ram[i] = buf[i];
    for (; i < FT891_DSP_L2_SIZE; ++i) b->l2_ram[i] = 0u;
    c674x_cache_invalidate(&b->cpu);
}

static uint32_t dat_read_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

int ft891_dsp_board_load_dat(struct ft891_dsp_board *b,
                             const uint8_t *dat,
                             size_t len,
                             uint32_t *entry_pc_out)
{
    uint32_t file_length, header_sum, actual_sum = 0u, entry_point;
    uint32_t sec_lo[64], sec_hi[64];
    size_t sec_off[64];
    unsigned sec_count = 0u;
    size_t offset = 12u;
    size_t i;
    int terminated = 0;
    int entry_valid = 0;

    if (b == NULL || dat == NULL || len < 16u) {
        return 0;
    }
    file_length = dat_read_le32(dat);
    header_sum = dat_read_le32(dat + 4u);
    entry_point = dat_read_le32(dat + 8u);
    if ((size_t)file_length != len) {
        return 0;
    }
    for (i = 8u; i < len; ++i) {
        actual_sum += (uint32_t)dat[i];
    }
    if (actual_sum != header_sum) {
        return 0;
    }

    while (offset + 4u <= len) {
        uint32_t sz = dat_read_le32(dat + offset);
        uint32_t addr;
        size_t payload;
        unsigned k;
        if (sz == 0u) {
            if (offset + 4u != len) {
                return 0;
            }
            terminated = 1;
            break;
        }
        if (offset + 8u > len || sec_count >= 64u) {
            return 0;
        }
        addr = dat_read_le32(dat + offset + 4u);
        payload = offset + 8u;
        if ((size_t)sz > len - payload) {
            return 0;
        }
        if (addr < FT891_DSP_L2_BASE || addr > FT891_DSP_L2_END || sz > FT891_DSP_L2_END - addr) {
            return 0;
        }
        if ((addr & 3u) != 0u || (sz & 3u) != 0u) {
            return 0;
        }
        for (k = 0u; k < sec_count; ++k) {
            if (addr < sec_hi[k] && sec_lo[k] < addr + sz) {
                return 0;
            }
        }
        sec_lo[sec_count] = addr;
        sec_hi[sec_count] = addr + sz;
        sec_off[sec_count] = payload;
        sec_count++;
        if (entry_point >= addr && entry_point < addr + sz) {
            entry_valid = 1;
        }
        offset = payload + (size_t)sz;
    }

    if (!terminated || sec_count == 0u || !entry_valid) {
        return 0;
    }

    for (i = 0u; i < FT891_DSP_L2_SIZE; ++i) {
        b->l2_ram[i] = 0u;
    }
    for (i = 0u; i < sec_count; ++i) {
        uint32_t rel = sec_lo[i] - FT891_DSP_L2_BASE;
        uint32_t sz = sec_hi[i] - sec_lo[i];
        uint32_t j;
        for (j = 0u; j < sz; ++j) {
            b->l2_ram[rel + j] = dat[sec_off[i] + j];
        }
    }
    c674x_cache_invalidate(&b->cpu);
    if (entry_pc_out != NULL) {
        *entry_pc_out = entry_point;
    }
    return 1;
}

uint8_t ft891_dsp_board_read_l2(const struct ft891_dsp_board *b, uint32_t addr)
{
    if (b == NULL || addr < FT891_DSP_L2_BASE || addr >= FT891_DSP_L2_END) {
        return 0u;
    }
    return b->l2_ram[addr - FT891_DSP_L2_BASE];
}

void ft891_dsp_board_uart_push_rx(struct ft891_dsp_board *b, uint8_t byte)
{
    if (b == NULL) {
        return;
    }
    inject_uart_rx_bytes(b, &byte, 1u);
}

int ft891_dsp_board_uart_pop_tx(struct ft891_dsp_board *b, uint8_t *out)
{
    if (b == NULL || out == NULL || fifo_empty(&b->uart_tx)) {
        return 0;
    }
    *out = fifo_pop(&b->uart_tx);
    return 1;
}

int ft891_dsp_board_add_uart_cmd(struct ft891_dsp_board *b,
                                 const char *label,
                                 const uint8_t *tx,
                                 uint8_t tx_len,
                                 uint8_t expected_reply)
{
    struct ft891_dsp_uart_cmd *cmd;
    unsigned i;
    if (b->uart_cmd_count >= FT891_DSP_UART_MAX_CMDS || tx_len > FT891_DSP_UART_CMD_BYTES) {
        return 0;
    }
    cmd = &b->uart_cmds[b->uart_cmd_count++];
    for (i = 0u; i < 31u && label != NULL && label[i] != '\0'; ++i) {
        cmd->label[i] = label[i];
    }
    cmd->label[i] = '\0';
    for (i = 0u; i < tx_len; ++i) cmd->tx[i] = tx[i];
    cmd->tx_len = tx_len;
    cmd->expected_reply = expected_reply;
    cmd->reply_len = 0u;
    cmd->sent_cycle = -1;
    cmd->first_reply_cycle = -1;
    cmd->last_reply_cycle = -1;
    return 1;
}

void ft891_dsp_board_add_default_uart_script(struct ft891_dsp_board *b)
{
    static const uint8_t cmd_ver[1] = { 0xf0u };
    static const uint8_t cmd_usb[3] = { 0x31u, 0x01u, 0x00u };
    static const uint8_t cmd_smeter[1] = { 0xa1u };
    (void)ft891_dsp_board_add_uart_cmd(b, "version", cmd_ver, 1u, 2u);
    (void)ft891_dsp_board_add_uart_cmd(b, "rx_mode_usb", cmd_usb, 3u, 1u);
    (void)ft891_dsp_board_add_uart_cmd(b, "smeter", cmd_smeter, 1u, 2u);
}

int ft891_dsp_board_add_timed_uart_cmd(struct ft891_dsp_board *b,
                                       uint64_t trigger_cycle,
                                       const uint8_t *bytes,
                                       uint8_t len)
{
    uint8_t pos, i;
    if (b->timed_cmd_count >= FT891_DSP_TIMED_CMD_MAX
        || bytes == NULL || len == 0u || len > FT891_DSP_UART_CMD_BYTES) {
        return 0;
    }
    pos = b->timed_cmd_count;
    while (pos > b->timed_cmd_next
           && b->timed_cmds[pos - 1u].trigger_cycle > trigger_cycle) {
        b->timed_cmds[pos] = b->timed_cmds[pos - 1u];
        pos--;
    }
    b->timed_cmds[pos].trigger_cycle = trigger_cycle;
    for (i = 0u; i < len; ++i) b->timed_cmds[pos].bytes[i] = bytes[i];
    b->timed_cmds[pos].len = len;
    b->timed_cmds[pos].injected = 0u;
    b->timed_cmd_count++;
    if (b->timed_cmd_next < b->timed_cmd_count) {
        b->next_timed_cmd_cycle = b->timed_cmds[b->timed_cmd_next].trigger_cycle;
    }
    return 1;
}

void ft891_dsp_board_set_audio_callbacks(struct ft891_dsp_board *b,
                                         void *ctx,
                                         ft891_dsp_audio_rx_cb rx_cb,
                                         ft891_dsp_audio_tx_cb tx_cb)
{
    b->audio_cb_ctx = ctx;
    b->audio_rx_cb = rx_cb;
    b->audio_tx_cb = tx_cb;
}

void ft891_dsp_board_set_rx_unmuted(struct ft891_dsp_board *b, int unmuted)
{
    if (unmuted) {
        b->gpio_in01 |= (1u << 9);
    } else {
        b->gpio_in01 &= ~(1u << 9);
    }
}

void ft891_dsp_board_set_dvs_flash_guard(struct ft891_dsp_board *b, int enabled)
{
    b->dvs_flash_guard = enabled ? 1u : 0u;
    sync_dvs_guards(b);
}

void ft891_dsp_board_attach_dvs_nor(struct ft891_dsp_board *b, uint8_t *buf, uint32_t size)
{
    if (b == NULL) {
        return;
    }
    b->dvs_nor_buf = buf;
    b->dvs_nor_size = (buf != NULL) ? size : 0u;
}

void ft891_dsp_board_set_dvs_cfi(struct ft891_dsp_board *b, int enabled)
{
    if (b == NULL) {
        return;
    }
    b->dvs_cfi_enabled = enabled ? 1u : 0u;
    b->dvs_cfi_state = FT891_DSP_CFI_IDLE;
    b->dvs_cfi_wbuf_expected = 0u;
    b->dvs_cfi_wbuf_loaded = 0u;
}

size_t ft891_dsp_board_read_dvs_nor(const struct ft891_dsp_board *b,
                                    uint32_t addr,
                                    uint8_t *out,
                                    size_t len)
{
    size_t i;
    uint32_t avail;
    if (b == NULL || out == NULL || len == 0u
        || addr < FT891_DSP_EMIFA_SBL_END || addr >= FT891_DSP_EMIFA_CS2_END) {
        return 0u;
    }
    avail = FT891_DSP_EMIFA_CS2_END - addr;
    if (len > (size_t)avail) {
        len = (size_t)avail;
    }
    for (i = 0u; i < len; ++i) {
        out[i] = dvs_read_byte(b, addr + (uint32_t)i);
    }
    return len;
}

void ft891_dsp_board_set_dvs_writer_pcs(struct ft891_dsp_board *b,
                                        const uint32_t *pcs,
                                        unsigned count)
{
    unsigned i;
    if (count > FT891_DSP_MAX_GUARD_PCS) count = FT891_DSP_MAX_GUARD_PCS;
    b->dvs_writer_pc_count = (uint8_t)((pcs != NULL) ? count : 0u);
    for (i = 0u; i < b->dvs_writer_pc_count; ++i) {
        b->dvs_writer_pcs[i] = pcs[i];
    }
    sync_dvs_guards(b);
}

const char *ft891_dsp_guard_trip_name(uint8_t trip)
{
    switch (trip) {
    case FT891_DSP_GUARD_NONE:            return "none";
    case FT891_DSP_GUARD_EMIFA_SBL:       return "emifa_sbl_write";
    case FT891_DSP_GUARD_EMIFA_NOR:       return "emifa_nor_write";
    case FT891_DSP_GUARD_DVS_WRITER_PC:   return "dvs_writer_entry";
    case FT891_DSP_GUARD_DVS_STATE_WRITE: return "dvs_state_unexpected_write";
    default:                              return "unknown";
    }
}

void ft891_dsp_board_set_tx_toggle(struct ft891_dsp_board *b, int64_t start_int5, int64_t end_int5)
{
    b->tx_toggle_enabled = 1u;
    b->tx_toggle_start_int5 = start_int5;
    b->tx_toggle_end_int5 = end_int5;
}

/* ---- Peripheral Scheduling & Fast-Forward ---- */

static uint64_t earliest_pending_event_cycle(const struct ft891_dsp_board *b)
{
    uint64_t e = b->next_audio_cycle;
    if (b->next_spi1_cycle < e) e = b->next_spi1_cycle;
    if (b->next_timer2_cycle < e) e = b->next_timer2_cycle;
    if (b->next_uart_tx_done_cycle < e) e = b->next_uart_tx_done_cycle;
    if (b->next_uart_cmd_inject_cycle < e) e = b->next_uart_cmd_inject_cycle;
    if (b->next_timed_cmd_cycle < e) e = b->next_timed_cmd_cycle;
    return e;
}

void ft891_dsp_board_service_peripherals(struct ft891_dsp_board *b)
{
    uint64_t cyc = b->cpu.cycle;
    if (cyc >= b->next_spi1_cycle) {
        complete_spi1_transfer(b);
    }
    if (cyc >= b->next_audio_cycle) {
        run_audio_dma_transfer(b);
    }
    if (cyc >= b->next_timer2_cycle) {
        fire_timer2(b);
    }
    if (cyc >= b->next_uart_tx_done_cycle) {
        b->next_uart_tx_done_cycle = UINT64_MAX;
        b->uart_tx_busy = 0u;
        if ((b->uart_ier & 2u) != 0u) {
            b->uart_tx_int_pending = 1u;
            raise_intc_event(b, 0x26u);
        }
    }
    if (cyc >= b->next_uart_cmd_inject_cycle) {
        b->next_uart_cmd_inject_cycle = UINT64_MAX;
        if (b->active_uart_cmd < 0 && b->next_uart_cmd < b->uart_cmd_count) {
            struct ft891_dsp_uart_cmd *cmd;
            b->active_uart_cmd = (int8_t)(b->next_uart_cmd++);
            cmd = &b->uart_cmds[(uint8_t)b->active_uart_cmd];
            cmd->sent_cycle = (int64_t)cyc;
            inject_uart_rx_bytes(b, cmd->tx, cmd->tx_len);
            if (cmd->expected_reply == 0u) {
                b->active_uart_cmd = -1;
                if (b->next_uart_cmd < b->uart_cmd_count) {
                    b->next_uart_cmd_inject_cycle = cyc + 40000ULL;
                }
            }
        }
    }
    if (cyc >= b->next_timed_cmd_cycle) {
        while (b->timed_cmd_next < b->timed_cmd_count
               && cyc >= b->timed_cmds[b->timed_cmd_next].trigger_cycle) {
            struct ft891_dsp_timed_cmd *tc = &b->timed_cmds[b->timed_cmd_next];
            if ((unsigned)b->uart_rx.count + (unsigned)tc->len > FT891_DSP_UART_FIFO_CAP) {
                /* Wait for the DSP to drain UART0 RX FIFO rather than overflowing it */
                break;
            }
            b->timed_cmd_next++;
            tc->injected = 1u;
            b->timed_cmds_injected++;
            inject_uart_rx_bytes(b, tc->bytes, tc->len);
            /* Keep running at least one 4 ms AF-frame after injection so the DSP
             * can drain UART0 RX, dispatch the command, and emit updated audio. */
            b->timed_cmd_settle_until_cycle =
                (cyc <= UINT64_MAX - FT891_DSP_FRAME4MS_BUDGET_CYCLES)
                    ? (cyc + FT891_DSP_FRAME4MS_BUDGET_CYCLES)
                    : UINT64_MAX;
            b->timed_cmd_settle_until_int5 =
                b->int5_frames + (uint64_t)FT891_DSP_FRAME4MS_INT5_TICKS;
        }
        if (b->timed_cmd_next < b->timed_cmd_count) {
            uint64_t next_cyc = b->timed_cmds[b->timed_cmd_next].trigger_cycle;
            b->next_timed_cmd_cycle = (next_cyc > cyc) ? next_cyc : UINT64_MAX;
        } else {
            b->next_timed_cmd_cycle = UINT64_MAX;
        }
    }
    if (b->tx_toggle_enabled) {
        if (b->tx_toggle_start_int5 >= 0
            && (int64_t)b->int5_frames >= b->tx_toggle_start_int5
            && (b->tx_toggle_end_int5 < 0 || (int64_t)b->int5_frames < b->tx_toggle_end_int5)) {
            b->gpio_in01 &= ~(1u << 28); /* Low = TX */
        } else {
            b->gpio_in01 |= (1u << 28);  /* High = RX */
        }
    }
}

static int advance_board_idle(struct ft891_dsp_board *b, uint64_t end_cycle, int allow_external_wake)
{
    int woke = 0;
    while (b->cpu.cycle < end_cycle) {
        uint64_t next_evt, target, sleep;
        if ((b->cpu.ctrl[C674X_CTRL_IFR] & b->cpu.ctrl[C674X_CTRL_IER] & 0xfff0u) != 0u) {
            woke = 1;
            break;
        }
        next_evt = earliest_pending_event_cycle(b);
        if (next_evt == UINT64_MAX && !allow_external_wake) {
            c674x_set_fault(&b->cpu, C674X_FAULT_IDLE_DEADLOCK, b->cpu.pc);
            return b->cpu.status;
        }
        target = (next_evt < end_cycle) ? next_evt : end_cycle;
        sleep = (target > b->cpu.cycle) ? (target - b->cpu.cycle) : 1ULL;
        b->cpu.cycle += sleep;
        b->cpu.idle_cycles += sleep;
        if (b->idle_megpd_armed) b->megpd_sleep_cycles += sleep;
        ft891_dsp_board_service_peripherals(b);
    }
    if (!woke && (b->cpu.ctrl[C674X_CTRL_IFR] & b->cpu.ctrl[C674X_CTRL_IER] & 0xfff0u) != 0u) {
        woke = 1;
    }
    if (woke || !allow_external_wake) {
        /* PDCCMD MEGPD bit is one-shot per IDLE entry */
        b->pdccmd &= ~(1u << 16);
        b->idle_megpd_armed = 0u;
        b->cpu.in_idle = 0u;
        if (b->cpu.status == C674X_IDLE) b->cpu.status = C674X_OK;
    }
    return b->cpu.status;
}

static int handle_board_idle(struct ft891_dsp_board *b)
{
    b->idle_megpd_armed = ((b->pdccmd & (1u << 16)) != 0u) ? 1u : 0u;
    b->idle_entries++;
    if (b->idle_megpd_armed) b->megpd_idle_entries++;
    return advance_board_idle(b, b->max_cycles, 0);
}

int ft891_dsp_board_step_cycles(struct ft891_dsp_board *b, uint64_t delta_cycles)
{
    uint64_t end_cycle;
    if (b == NULL) {
        return C674X_OK;
    }
    if (b->cpu.status != C674X_OK && b->cpu.status != C674X_IDLE) {
        return b->cpu.status;
    }
    if (delta_cycles == 0ULL) {
        return C674X_OK;
    }
    end_cycle = b->cpu.cycle + delta_cycles;
    b->max_cycles = end_cycle;
    b->target_min_int5 = -1;
    b->cpu.stop_on_breakpoint = b->stop_on_breakpoint;
    b->cpu.breakpoint_pc = b->breakpoint_pc;

    while (b->cpu.cycle < end_cycle) {
        uint64_t next_evt, limit;
        int st;

        ft891_dsp_board_service_peripherals(b);

        if (b->cpu.in_idle) {
            st = advance_board_idle(b, end_cycle, 1);
            if (st != C674X_OK && st != C674X_IDLE) {
                ft891_dsp_board_finalize_profile(b);
                return st;
            }
            if (b->cpu.in_idle) {
                break;
            }
            if (b->cpu.cycle >= end_cycle) {
                break;
            }
        }

        if (b->stop_on_breakpoint && b->cpu.pc == b->breakpoint_pc
            && b->cpu.nop_remaining == 0u && !b->cpu.loop.active) {
            c674x_commit_writebacks(&b->cpu);
            break;
        }

        next_evt = earliest_pending_event_cycle(b);
        limit = (next_evt < end_cycle) ? next_evt : end_cycle;
        if (limit <= b->cpu.cycle) {
            limit = b->cpu.cycle + 1ULL;
        }

        st = c674x_run_cycles(&b->cpu, limit);
        if (b->cpu.watch_pc_hit && !b->reached_main) {
            b->reached_main = 1u;
            b->reached_main_cycle = b->cpu.watch_pc_cycle;
        }
        if (st == C674X_IDLE) {
            b->idle_megpd_armed = ((b->pdccmd & (1u << 16)) != 0u) ? 1u : 0u;
            b->idle_entries++;
            if (b->idle_megpd_armed) b->megpd_idle_entries++;
            b->cpu.in_idle = 1u;
            st = advance_board_idle(b, end_cycle, 1);
            if (st != C674X_OK && st != C674X_IDLE) {
                ft891_dsp_board_finalize_profile(b);
                return st;
            }
            if (b->cpu.in_idle) {
                break;
            }
        } else if (st != C674X_OK) {
            ft891_dsp_board_finalize_profile(b);
            return st;
        }
    }
    if (b->cpu.watch_pc_hit && !b->reached_main) {
        b->reached_main = 1u;
        b->reached_main_cycle = b->cpu.watch_pc_cycle;
    }
    return (b->cpu.status == C674X_IDLE) ? C674X_OK : (int)b->cpu.status;
}

int ft891_dsp_board_run(struct ft891_dsp_board *b)
{
    b->cpu.stop_on_breakpoint = b->stop_on_breakpoint;
    b->cpu.breakpoint_pc = b->breakpoint_pc;

    while (b->cpu.cycle < b->max_cycles) {
        uint64_t next_evt, limit;
        int st;

        ft891_dsp_board_service_peripherals(b);

        if (board_stop_conditions_met(b)) {
            break;
        }
        if (b->stop_on_breakpoint && b->cpu.pc == b->breakpoint_pc
            && b->cpu.nop_remaining == 0u && !b->cpu.loop.active) {
            c674x_commit_writebacks(&b->cpu);
            break;
        }

        /* Start UART0 script on the first non-stalled, non-IRQ cycle after INT5 >= 3 & GIE=1 */
        if (b->next_uart_cmd == 0u && b->uart_cmd_count > 0u
            && b->next_uart_cmd_inject_cycle == UINT64_MAX
            && b->active_uart_cmd < 0
            && b->cpu.gie_enabled_cycle != UINT64_MAX
            && b->int5_frames >= 3u) {
            if (!b->cpu.loop.active && b->cpu.nop_remaining == 0u
                && !(b->cpu.br_count == 0u && (b->cpu.ctrl[C674X_CTRL_CSR] & 1u) != 0u
                     && (b->cpu.ctrl[C674X_CTRL_IFR] & b->cpu.ctrl[C674X_CTRL_IER] & 0xfff0u) != 0u)) {
                b->next_uart_cmd_inject_cycle = b->cpu.cycle + 10000ULL;
            } else {
                st = c674x_step_cycle(&b->cpu);
                if (b->cpu.watch_pc_hit && !b->reached_main) {
                    b->reached_main = 1u;
                    b->reached_main_cycle = b->cpu.watch_pc_cycle;
                }
                if (st == C674X_IDLE) {
                    st = handle_board_idle(b);
                    if (st != C674X_OK) { ft891_dsp_board_finalize_profile(b); return st; }
                } else if (st != C674X_OK) {
                    ft891_dsp_board_finalize_profile(b);
                    return st;
                }
                continue;
            }
        }

        next_evt = earliest_pending_event_cycle(b);
        limit = (next_evt < b->max_cycles) ? next_evt : b->max_cycles;
        if (b->timed_cmd_count > 0u
            && b->timed_cmd_settle_until_cycle > b->cpu.cycle
            && b->timed_cmd_settle_until_cycle < limit) {
            limit = b->timed_cmd_settle_until_cycle;
        }
        if (limit <= b->cpu.cycle) {
            limit = b->cpu.cycle + 1ULL;
        }

        st = c674x_run_cycles(&b->cpu, limit);
        if (b->cpu.watch_pc_hit && !b->reached_main) {
            b->reached_main = 1u;
            b->reached_main_cycle = b->cpu.watch_pc_cycle;
        }
        if (st == C674X_IDLE) {
            st = handle_board_idle(b);
            if (st != C674X_OK) { ft891_dsp_board_finalize_profile(b); return st; }
        } else if (st != C674X_OK) {
            ft891_dsp_board_finalize_profile(b);
            return st;
        }
    }
    if (b->cpu.watch_pc_hit && !b->reached_main) {
        b->reached_main = 1u;
        b->reached_main_cycle = b->cpu.watch_pc_cycle;
    }
    ft891_dsp_board_finalize_profile(b);
    return b->cpu.status;
}
