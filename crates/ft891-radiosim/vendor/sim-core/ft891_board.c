/*
 * Dual-MCU virtual Yaesu FT-891 board (MAIN 01-10 + PANEL 01-01).
 * Clean-room freestanding MIT C99 implementation.
 */
#include "ft891_board.h"

/* H8SX/1653 I/O register addresses */
#define IO_SCKCR_HI    0xfffdc4u
#define IO_SCKCR_LO    0xfffdc5u
#define IO_MSTPCRA_HI  0xfffdc8u
#define IO_MSTPCRA_LO  0xfffdc9u
#define IO_MSTPCRB_HI  0xfffdcau
#define IO_MSTPCRB_LO  0xfffdcbu
#define IO_MSTPCRC_HI  0xfffdccu
#define IO_MSTPCRC_LO  0xfffdcdu
#define IO_INTCR       0xffff32u
#define IO_PORT1       0xffff40u
#define IO_PORT2       0xffff41u
#define IO_PORTA       0xffff49u
#define IO_PORTB       0xffff4au
#define IO_PORTF       0xffff4eu
#define IO_PFDR        0xffff5eu
#define IO_PORTI       0xfffba1u
#define IO_PIDR        0xfffba5u
#define IO_ADDRA       0xffff90u
#define IO_ADDRH_LO    0xffff9fu
#define IO_ADCSR       0xffffa0u
#define IO_WDT_WRITE   0xffffa4u
#define IO_WDT_TCSR    0xffffa4u
#define IO_WDT_TCNT    0xffffa5u
#define IO_WDT_RSTCSR  0xffffa6u
#define IO_WDT_RSTCSR_R 0xffffa7u
#define IO_TSTR        0xffffbcu
#define IO_TIER_0      0xffffc4u
#define IO_TPU_TCNT_1  0xffffd6u
#define IO_TPU_TCNT_2  0xffffe6u
#define IO_TIER_3      0xfffff4u

/* Module stop control register (MSTPCR*) bit masks (H8SX/1658R REJ09B0413-0200 §27) */
#define MSTPA_HI_TMR23 0x02u /* MSTPA9: TMR_2, TMR_3 (0xfffec0..0xfffecb) */
#define MSTPA_HI_TMR01 0x01u /* MSTPA8: TMR_0, TMR_1 (0xffffb0..0xffffbb) */
#define MSTPA_LO_DAC   0x20u /* MSTPA5: D/A ch 0, 1  (0xffff68..0xffff6a) */
#define MSTPA_LO_ADC   0x08u /* MSTPA3: A/D          (0xffff90..0xffffa1) */
#define MSTPA_LO_TPU   0x01u /* MSTPA0: TPU ch 0..5  (0xffffbc..0xffffff, 0xfffee0..0xfffefb) */
#define MSTPB_HI_SCI4  0x10u /* MSTPB12: SCI_4       (0xfffe90..0xfffe96) */
#define MSTPB_HI_SCI2  0x04u /* MSTPB10: SCI_2       (0xffff60..0xffff66, 0xfffe84) */
#define MSTPC_HI_SCI5  0x80u /* MSTPC15: SCI_5       (0xfff600..0xfff60c) */
#define MSTPC_HI_SCI6  0x40u /* MSTPC14: SCI_6       (0xfff610..0xfff618) */
#define MSTPC_HI_TMR45 0x20u /* MSTPC13: TMR_4, TMR_5 (0xffea40..0xffea4b) */
#define MSTPC_HI_TMR67 0x10u /* MSTPC12: TMR_6, TMR_7 (0xffea50..0xffea5b) */

#define IO_PANEL_ENC3  0xfffb26u
#define IO_PANEL_P2    0xfffba2u
#define IO_PANEL_KEYS0 0xfffba3u
#define IO_PANEL_LEDS  0xfffba6u

/* Interrupt vectors & IPR offsets (relative to 0xfff000) */
#define VEC_TGI0A      88u
#define VEC_TGI3A      101u
#define VEC_ERI2       152u
#define VEC_RXI2       153u
#define VEC_TXI2       154u
#define VEC_ERI4       160u
#define VEC_RXI4       161u
#define VEC_TXI4       162u
#define VEC_ERI5       222u
#define VEC_RXI5       220u
#define VEC_TXI5       221u
#define VEC_RXI6       224u
#define VEC_TXI6       225u
#define VEC_ERI6       226u

#define IPR_OFF_TPU0   0x0d4bu /* 0xfffd4b high nibble */
#define IPR_OFF_TPU3   0x0d4cu /* 0xfffd4c low nibble */
#define IPR_OFF_SCI2   0x0d56u /* 0xfffd56 high nibble */
#define IPR_OFF_SCI4   0x0d57u /* 0xfffd57 high nibble */
#define IPR_OFF_SCI5   0x0d61u /* 0xfffd61 low nibble */
#define IPR_OFF_SCI6   0x0d62u /* 0xfffd62 high nibble */

/* SCI register offsets from base */
#define SCI_SMR        0u
#define SCI_BRR        1u
#define SCI_SCR        2u
#define SCI_TDR        3u
#define SCI_SSR        4u
#define SCI_RDR        5u
#define SCI_SCMR       6u

#define SCI_SCR_TIE    0x80u
#define SCI_SCR_RIE    0x40u
#define SCI_SCR_TE     0x20u
#define SCI_SCR_RE     0x10u

#define SCI_SSR_TDRE   0x80u
#define SCI_SSR_RDRF   0x40u
#define SCI_SSR_TEND   0x04u

static void zero_mem(void *p, size_t n)
{
    uint8_t *b = (uint8_t *)p;
    size_t i;
    for (i = 0; i < n; ++i) {
        b[i] = 0u;
    }
}

/*
 * H8SX/1658R SCKCR (0xfffdc4..0xfffdc5) clock divider decoding (REJ09B0413-0200 §26.1.1).
 * Codes: 0=x4, 1=x2, 2=x1, 3=x1/2, 4=x1/4 (5..7 reserved -> clamp to 4).
 * Hardware enforces Iphi >= Pphi and Iphi >= Bphi, so a faster PCK/BCK code
 * (smaller numeric value) clamps to ICK.
 */
static uint8_t sckcr_clamp_code(uint8_t code)
{
    return (code <= 4u) ? code : 4u;
}

uint8_t ft891_mcu_eff_ick(const struct ft891_mcu *m)
{
    return sckcr_clamp_code((uint8_t)(m->io[IO_SCKCR_HI - FT891_IO_BASE] & 0x07u));
}

uint8_t ft891_mcu_eff_pck(const struct ft891_mcu *m)
{
    uint8_t ick = ft891_mcu_eff_ick(m);
    uint8_t pck = sckcr_clamp_code((uint8_t)((m->io[IO_SCKCR_LO - FT891_IO_BASE] >> 4) & 0x07u));
    return (pck < ick) ? ick : pck;
}

uint8_t ft891_mcu_eff_bck(const struct ft891_mcu *m)
{
    uint8_t ick = ft891_mcu_eff_ick(m);
    uint8_t bck = sckcr_clamp_code((uint8_t)(m->io[IO_SCKCR_LO - FT891_IO_BASE] & 0x07u));
    return (bck < ick) ? ick : bck;
}

static uint32_t mcu_slice_insns(const struct ft891_mcu *m, uint32_t base_insns)
{
    uint8_t ick = ft891_mcu_eff_ick(m);
    uint32_t scaled = base_insns >> ick;
    return scaled ? scaled : 1u;
}

static uint32_t mcu_wdt_units_for_slice(const struct ft891_mcu *m, uint32_t s, uint32_t slices)
{
    /* 110592 = 5 * 22118.4 (exact fifths of Pphi at stock x2 = 22.1184 MHz).
     * 110592 is divisible by 8, so every valid PCK code (0..4) is exact. */
    uint8_t pck = ft891_mcu_eff_pck(m);
    uint32_t per_ms = (pck == 0u) ? (110592u << 1) : (110592u >> (pck - 1u));
    return per_ms / slices + (s < per_ms % slices ? 1u : 0u);
}

static void mcu_init_clock_defaults(struct ft891_mcu *m)
{
    /* Default to FT-891 operating clock SCKCR = 0x0010 (Iphi=x4, Pphi=x2, Bphi=x4)
     * so synthetic tests that skip early clock init keep stock 44.24/22.12 MHz timing.
     * MSTPCR* stay 0x0000 at reset for the same reason; stock firmware writes SCKCR
     * and MSTPCRA/B/C before configuring peripherals. */
    m->io[IO_SCKCR_HI - FT891_IO_BASE] = 0x00u;
    m->io[IO_SCKCR_LO - FT891_IO_BASE] = 0x10u;
    m->tpu_phase = 0u;
}

/* MSTPCR* module-stop helpers (1 = clock stopped, reads return 0, writes ignored) */
static int mcu_mstp_tpu(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRA_LO - FT891_IO_BASE] & MSTPA_LO_TPU) != 0u;
}

static int mcu_mstp_adc(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRA_LO - FT891_IO_BASE] & MSTPA_LO_ADC) != 0u;
}

static int mcu_mstp_dac(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRA_LO - FT891_IO_BASE] & MSTPA_LO_DAC) != 0u;
}

static int mcu_mstp_tmr01(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRA_HI - FT891_IO_BASE] & MSTPA_HI_TMR01) != 0u;
}

static int mcu_mstp_tmr23(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRA_HI - FT891_IO_BASE] & MSTPA_HI_TMR23) != 0u;
}

static int mcu_mstp_tmr45(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRC_HI - FT891_IO_BASE] & MSTPC_HI_TMR45) != 0u;
}

static int mcu_mstp_tmr67(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRC_HI - FT891_IO_BASE] & MSTPC_HI_TMR67) != 0u;
}

static int mcu_mstp_sci2(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRB_HI - FT891_IO_BASE] & MSTPB_HI_SCI2) != 0u;
}

static int mcu_mstp_sci4(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRB_HI - FT891_IO_BASE] & MSTPB_HI_SCI4) != 0u;
}

static int mcu_mstp_sci5(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRC_HI - FT891_IO_BASE] & MSTPC_HI_SCI5) != 0u;
}

static int mcu_mstp_sci6(const struct ft891_mcu *m)
{
    return (m->io[IO_MSTPCRC_HI - FT891_IO_BASE] & MSTPC_HI_SCI6) != 0u;
}

static int mcu_sci_stopped(const struct ft891_mcu *m, const struct ft891_sci *s)
{
    switch (s->base_addr) {
    case 0xffff60u: return mcu_mstp_sci2(m);
    case 0xfffe90u: return mcu_mstp_sci4(m);
    case 0xfff600u: return mcu_mstp_sci5(m);
    case 0xfff610u: return mcu_mstp_sci6(m);
    default:        return 0;
    }
}

static int mcu_addr_stopped(const struct ft891_mcu *m, uint32_t addr)
{
    /* Extended I/O bank (0xffe000..0xffefff): TMR_4/5 and TMR_6/7 */
    if (addr >= 0xffea40u && addr <= 0xffea4bu) {
        return mcu_mstp_tmr45(m);
    }
    if (addr >= 0xffea50u && addr <= 0xffea5bu) {
        return mcu_mstp_tmr67(m);
    }
    /* SCI_5 (0xfff600..0xfff606, SEMR_5 0xfff608, IRCR 0xfff60c) */
    if ((addr >= 0xfff600u && addr <= 0xfff606u) || addr == 0xfff608u || addr == 0xfff60cu) {
        return mcu_mstp_sci5(m);
    }
    /* SCI_6 (0xfff610..0xfff616, SEMR_6 0xfff618) */
    if ((addr >= 0xfff610u && addr <= 0xfff616u) || addr == 0xfff618u) {
        return mcu_mstp_sci6(m);
    }
    /* SCI_2 (0xffff60..0xffff66, SEMR_2 0xfffe84) */
    if ((addr >= 0xffff60u && addr <= 0xffff66u) || addr == 0xfffe84u) {
        return mcu_mstp_sci2(m);
    }
    /* SCI_4 (0xfffe90..0xfffe96) */
    if (addr >= 0xfffe90u && addr <= 0xfffe96u) {
        return mcu_mstp_sci4(m);
    }
    /* TMR_2, TMR_3 (0xfffec0..0xfffecb) */
    if (addr >= 0xfffec0u && addr <= 0xfffecbu) {
        return mcu_mstp_tmr23(m);
    }
    /* TMR_0, TMR_1 (0xffffb0..0xffffbb) */
    if (addr >= 0xffffb0u && addr <= 0xffffbbu) {
        return mcu_mstp_tmr01(m);
    }
    /* D/A ch 0, 1 (0xffff68..0xffff6a) */
    if (addr >= 0xffff68u && addr <= 0xffff6au) {
        return mcu_mstp_dac(m);
    }
    /* A/D (ADDRA..ADDRH, ADCSR, ADCR: 0xffff90..0xffffa1) */
    if (addr >= 0xffff90u && addr <= 0xffffa1u) {
        return mcu_mstp_adc(m);
    }
    /* TPU ch 0..5 (TSTR/TSYR, TPU_0..TPU_3, TPU_4..TPU_5) */
    if ((addr >= 0xffffbcu && addr <= 0xffffbdu)
        || (addr >= 0xffffc0u && addr <= 0xffffcfu)
        || (addr >= 0xffffd0u && addr <= 0xffffdbu)
        || (addr >= 0xffffe0u && addr <= 0xffffebu)
        || (addr >= 0xfffff0u && addr <= 0xffffffu)
        || (addr >= 0xfffee0u && addr <= 0xfffeebu)
        || (addr >= 0xfffef0u && addr <= 0xfffefbu)) {
        return mcu_mstp_tpu(m);
    }
    return 0;
}

static void wdt_reset_runtime(struct ft891_wdt *w)
{
    uint32_t timeout = w->timeout_ms;
    zero_mem(w, sizeof(*w));
    w->timeout_ms = timeout;
}

static int wdt_advance(struct ft891_mcu *m, uint32_t units);

/* Charge elapsed time before a reload, not an entire ms after it. */
static int wdt_sync(struct ft891_mcu *m)
{
    struct ft891_wdt *w = &m->wdt;
    if (!w->slice_insns) return 0;
    uint64_t elapsed = m->cpu.insns - w->slice_start;
    uint32_t now = elapsed >= w->slice_insns ? w->slice_units :
        (uint32_t)(elapsed * w->slice_units / w->slice_insns);
    uint32_t delta = now - w->charged;
    w->charged = now;
    return wdt_advance(m, delta);
}

static int wdt_write16(struct ft891_mcu *m, uint32_t addr, uint16_t val)
{
    uint8_t hi = (uint8_t)(val >> 8);
    uint8_t lo = (uint8_t)(val & 0xffu);
    struct ft891_wdt *w = &m->wdt;

    if (addr == IO_WDT_WRITE) {
        if (wdt_sync(m)) return 1;
        if (hi == 0xa5u) {
            if ((lo & 0x20u) != 0u && (w->tcsr & 0x20u) == 0u) {
                w->ms_since_kick = 0u;
            }
            if ((lo & 0x20u) == 0u) {
                w->tcnt = 0u;
                m->io[IO_WDT_TCNT - FT891_IO_BASE] = 0u;
            }
            if (((lo ^ w->tcsr) & 0x27u) != 0u) w->phase = 0u;
            w->tcsr = lo;
            m->io[IO_WDT_TCSR - FT891_IO_BASE] = lo;
        } else if (hi == 0x5au) {
            w->tcnt = lo;
            w->phase = 0u;
            w->kick_count++;
            w->ms_since_kick = 0u;
            m->io[IO_WDT_TCNT - FT891_IO_BASE] = lo;
        }
        return 1;
    }
    if (addr == IO_WDT_RSTCSR) {
        if (hi == 0xa5u) {
            if ((lo & 0x80u) == 0u) {
                w->rstcsr &= 0x7fu;
            }
        } else if (hi == 0x5au) {
            w->rstcsr = (uint8_t)((w->rstcsr & 0x80u) | (lo & 0x60u));
        }
        m->io[IO_WDT_RSTCSR_R - FT891_IO_BASE] = w->rstcsr;
        return 1;
    }
    return 0;
}

static int wdt_advance(struct ft891_mcu *m, uint32_t units)
{
    struct ft891_wdt *w = &m->wdt;
    if ((w->tcsr & 0x20u) == 0u) {
        return 0;
    }
    /* H8SX/1653 TCSR.CKS. Accumulate fifths of a P-clock cycle so
     * 22.1184 MHz advances exactly 110592 units per millisecond. */
    static const uint32_t divisors[] = {2, 64, 128, 512, 2048, 8192, 32768, 131072};
    uint32_t period = 5u * divisors[w->tcsr & 7u];
    w->phase += units;
    uint32_t ticks = w->tcnt + w->phase / period;
    w->phase %= period;
    w->tcnt = (uint8_t)ticks;
    m->io[IO_WDT_TCNT - FT891_IO_BASE] = w->tcnt;
    if (w->timeout_ms ? w->ms_since_kick >= w->timeout_ms : ticks >= 256u) {
        w->tcsr |= 0x80u;
        m->io[IO_WDT_TCSR - FT891_IO_BASE] = w->tcsr;
        w->overflow_count++;
        m->cpu.status = H8SX_FAULT_WDT;
        m->cpu.fault_pc = m->cpu.pc;
        m->cpu.fault_word = 0u;
        return -1;
    }
    return 0;
}
static void wdt_begin_slice(struct ft891_mcu *m, uint32_t insns, uint32_t units)
{
    m->wdt.slice_start = m->cpu.insns;
    m->wdt.slice_insns = insns;
    m->wdt.slice_units = units;
    m->wdt.charged = 0u;
}

static int wdt_end_slice(struct ft891_mcu *m, int last)
{
    struct ft891_wdt *w = &m->wdt;
    w->slice_insns = 0u;
    if (last && (w->tcsr & 0x20u)) {
        w->ms_since_kick++;
        if (w->ms_since_kick > w->max_gap_ms) w->max_gap_ms = w->ms_since_kick;
    }
    /* A sleeping CPU still consumes the full slice of wall time. */
    return wdt_advance(m, w->slice_units - w->charged);
}


static void fc50_update_swr(struct ft891_fc50 *f)
{
    if (f->antenna_swr10 < 10u) {
        f->swr10 = 0u;
        return;
    }
    if (f->bypassed) {
        f->swr10 = f->antenna_swr10;
        return;
    }
    if (f->tuning && f->tune_ms > 0u) {
        uint32_t elapsed = (f->pending_done_ms <= f->tune_ms)
                               ? (f->tune_ms - f->pending_done_ms)
                               : 0u;
        uint32_t hi = f->antenna_swr10;
        uint32_t lo = (f->matched_swr10 >= 10u && f->matched_swr10 < hi) ? f->matched_swr10 : hi;
        if (hi < 50u) {
            uint32_t cur = hi - ((hi - lo) * elapsed) / f->tune_ms;
            f->swr10 = (uint8_t)cur;
        } else {
            f->swr10 = f->antenna_swr10;
        }
        return;
    }
    if (f->matched && f->matched_swr10 >= 10u) {
        f->swr10 = f->matched_swr10;
    } else {
        f->swr10 = f->antenna_swr10;
    }
}

static int fc50_mem_contains(const struct ft891_fc50 *f, uint16_t key)
{
    uint8_t i;
    for (i = 0u; i < f->mem_count; ++i) {
        if (f->mem_keys[i] == key) {
            return 1;
        }
    }
    return 0;
}

static void fc50_mem_store(struct ft891_fc50 *f, uint16_t key)
{
    if (fc50_mem_contains(f, key)) {
        return;
    }
    f->mem_keys[f->mem_write_idx] = key;
    f->mem_write_idx = (uint8_t)((f->mem_write_idx + 1u) % FT891_FC50_MEM_SLOTS);
    if (f->mem_count < FT891_FC50_MEM_SLOTS) {
        f->mem_count++;
    }
}

static void fc50_reset_runtime(struct ft891_fc50 *f)
{
    uint8_t attached = f->attached;
    uint8_t antenna_swr10 = f->antenna_swr10;
    uint8_t matched_swr10 = f->matched_swr10;
    uint8_t mem_count = f->mem_count;
    uint8_t mem_write_idx = f->mem_write_idx;
    uint32_t wait_ms = f->wait_ms;
    uint32_t tune_ms = f->tune_ms;
    uint32_t tune_count = f->tune_count;
    uint16_t saved_keys[FT891_FC50_MEM_SLOTS];
    uint8_t i;
    for (i = 0u; i < FT891_FC50_MEM_SLOTS; ++i) {
        saved_keys[i] = f->mem_keys[i];
    }
    zero_mem(f, sizeof(*f));
    f->attached = attached;
    f->antenna_swr10 = antenna_swr10;
    f->matched_swr10 = matched_swr10;
    f->mem_count = mem_count;
    f->mem_write_idx = mem_write_idx;
    f->wait_ms = wait_ms;
    f->tune_ms = tune_ms;
    f->tune_count = tune_count;
    for (i = 0u; i < FT891_FC50_MEM_SLOTS; ++i) {
        f->mem_keys[i] = saved_keys[i];
    }
    fc50_update_swr(f);
}

static void fc50_push_tx(struct ft891_fc50 *f, uint8_t b)
{
    if (f->tx_count >= FT891_FC50_FIFO_SIZE) {
        return;
    }
    f->tx_fifo[f->tx_tail] = b;
    f->tx_tail = (uint16_t)((f->tx_tail + 1u) % FT891_FC50_FIFO_SIZE);
    f->tx_count++;
}

static int fc50_pop_tx(struct ft891_fc50 *f, uint8_t *out)
{
    if (f->tx_count == 0u) {
        return 0;
    }
    *out = f->tx_fifo[f->tx_head];
    f->tx_head = (uint16_t)((f->tx_head + 1u) % FT891_FC50_FIFO_SIZE);
    f->tx_count--;
    return 1;
}

static void fc50_rx_byte(struct ft891_fc50 *f, uint8_t b)
{
    uint16_t freq_key;
    uint32_t delay_ms;
    if (!f->attached) {
        return;
    }
    if (f->rx_len == 0u) {
        if (b == 0xffu) {
            return; /* wake byte */
        }
        if (b != 0xe0u && (b & 0xf0u) != 0xf0u) {
            return;
        }
    }
    f->rx_buf[f->rx_len++] = b;
    if (f->rx_len < 3u) {
        return;
    }

    f->rx_len = 0u;
    f->last_cmd = f->rx_buf[0];
    f->cmd_count++;
    freq_key = (uint16_t)(((uint16_t)f->rx_buf[1] << 8) | (uint16_t)f->rx_buf[2]);

    switch (f->last_cmd) {
    case 0xf2u:
        /* Full relay tune cycle for freq_key */
        f->cur_freq_key = freq_key;
        f->bypassed = 0u;
        f->tuning = 1u;
        delay_ms = (f->antenna_swr10 >= 10u && f->tune_ms > 0u) ? f->tune_ms : f->wait_ms;
        fc50_push_tx(f, 0xa0u);
        if (delay_ms == 0u) {
            f->wait_active = 0u;
            f->tuning = 0u;
            f->pending_done_ms = 0u;
            if (f->antenna_swr10 == 0u || f->antenna_swr10 < 50u) {
                f->matched = 1u;
                fc50_mem_store(f, f->cur_freq_key);
                f->tune_count++;
            } else {
                f->matched = 0u;
            }
            fc50_push_tx(f, 0xa1u);
        } else {
            f->wait_active = 1u;
            f->pending_done_ms = delay_ms;
        }
        fc50_update_swr(f);
        break;
    case 0xf0u:
    case 0xf4u:
    case 0xf5u:
        /* Memory recall / band sync (0xa0 busy -> wait_ms -> 0xa1 ready) */
        f->cur_freq_key = freq_key;
        f->bypassed = 0u;
        f->tuning = 0u;
        f->matched = fc50_mem_contains(f, freq_key) ? 1u : 0u;
        fc50_push_tx(f, 0xa0u);
        if (f->wait_ms == 0u) {
            f->wait_active = 0u;
            f->pending_done_ms = 0u;
            fc50_push_tx(f, 0xa1u);
        } else {
            f->wait_active = 1u;
            f->pending_done_ms = f->wait_ms;
        }
        fc50_update_swr(f);
        break;
    case 0xf1u:
        /* Bypass / thru relays */
        f->wait_active = 0u;
        f->tuning = 0u;
        f->bypassed = 1u;
        f->matched = 0u;
        if (f->wait_ms == 0u) {
            f->pending_done_ms = 0u;
            fc50_push_tx(f, 0xa1u);
        } else {
            /* Brief turnaround delay so MAIN finishes TX-complete & arms SCI6 RX. */
            f->pending_done_ms = 10u;
        }
        fc50_update_swr(f);
        break;
    case 0xf3u:
        /* Abort active tune */
        f->wait_active = 0u;
        f->tuning = 0u;
        if (f->wait_ms == 0u) {
            f->pending_done_ms = 0u;
            fc50_push_tx(f, 0xa1u);
        } else {
            f->pending_done_ms = 10u;
        }
        fc50_update_swr(f);
        break;
    case 0xe0u:
        /* Boot handshake config frame (MAIN state 6 does not expect a reply) */
        break;
    default:
        break;
    }
}

static void fc50_tick_ms(struct ft891_fc50 *f)
{
    if (!f->attached || f->pending_done_ms == 0u) {
        return;
    }
    f->pending_done_ms--;
    if (f->pending_done_ms == 0u) {
        f->wait_active = 0u;
        if (f->tuning) {
            f->tuning = 0u;
            if (f->antenna_swr10 == 0u || f->antenna_swr10 < 50u) {
                f->matched = 1u;
                fc50_mem_store(f, f->cur_freq_key);
                f->tune_count++;
            } else {
                f->matched = 0u;
            }
        }
        fc50_push_tx(f, 0xa1u);
    }
    fc50_update_swr(f);
}

/*
 * Virtual ATAS-120A physical resonance & motor model.
 * Maps TX frequency (7..54 MHz) monotonically to whip extension in micrometers
 * (0 = 6 m retracted stop, 500,000 um = 40 m extended stop), with band-dependent
 * Lorentzian valley half-width (sharp ~600 um null on 40 m vs. broad ~3,500 um on 20 m).
 */
int32_t ft891_atas_resonant_pos_um(uint32_t freq_hz)
{
    static const uint32_t freq_pts[9] = {
        7000000u, 7300000u, 10100000u, 14200000u,
        18100000u, 21200000u, 24900000u, 28400000u, 50100000u
    };
    static const int32_t pos_pts[9] = {
        475000, 457000, 380000, 290000,
        230000, 185000, 140000, 100000, 25000
    };
    unsigned i;
    if (freq_hz <= freq_pts[0]) {
        return pos_pts[0];
    }
    if (freq_hz >= freq_pts[8]) {
        return pos_pts[8];
    }
    for (i = 0u; i < 8u; ++i) {
        if (freq_hz <= freq_pts[i + 1u]) {
            uint64_t span_f = (uint64_t)(freq_pts[i + 1u] - freq_pts[i]);
            uint64_t df = (uint64_t)(freq_hz - freq_pts[i]);
            int64_t dp = (int64_t)(pos_pts[i + 1u] - pos_pts[i]);
            return pos_pts[i] + (int32_t)((dp * (int64_t)df) / (int64_t)span_f);
        }
    }
    return pos_pts[8];
}

static uint32_t atas_valley_halfwidth_um(uint32_t freq_hz)
{
    if (freq_hz < 9000000u) {
        return 600u;  /* 40 m: razor-sharp ~15-30 kHz high-Q null */
    }
    if (freq_hz < 12000000u) {
        return 1500u; /* 30 m */
    }
    if (freq_hz < 16000000u) {
        return 3500u; /* 20 m: broad, forgiving */
    }
    return 5500u;     /* 17 m - 6 m: very broad */
}

uint8_t ft891_atas_compute_swr10(int32_t pos_um, uint32_t freq_hz, uint8_t min_swr10)
{
    int32_t target = ft891_atas_resonant_pos_um(freq_hz);
    int64_t diff = (int64_t)pos_um - (int64_t)target;
    uint64_t adiff = (diff < 0) ? (uint64_t)(-diff) : (uint64_t)diff;
    uint64_t hw = (uint64_t)atas_valley_halfwidth_um(freq_hz);
    uint64_t floor_swr = (min_swr10 >= 10u) ? (uint64_t)min_swr10 : 12u;
    uint64_t add;
    if (adiff > hw * 10u) {
        return 99u;
    }
    add = (10u * adiff * adiff) / (hw * hw);
    if (floor_swr + add > 99u) {
        return 99u;
    }
    return (uint8_t)(floor_swr + add);
}

static uint32_t board_active_tx_freq_hz(const struct ft891_board *b)
{
    const uint8_t *ram = b->main_mcu.ram;
    uint32_t f = ((uint32_t)ram[0xff23a6u - FT891_RAM_BASE] << 24)
                 | ((uint32_t)ram[0xff23a7u - FT891_RAM_BASE] << 16)
                 | ((uint32_t)ram[0xff23a8u - FT891_RAM_BASE] << 8)
                 | (uint32_t)ram[0xff23a9u - FT891_RAM_BASE];
    if (f >= 100000u && f <= 60000000u) {
        return f;
    }
    f = ((uint32_t)ram[0xff8b82u - FT891_RAM_BASE] << 24)
        | ((uint32_t)ram[0xff8b83u - FT891_RAM_BASE] << 16)
        | ((uint32_t)ram[0xff8b84u - FT891_RAM_BASE] << 8)
        | (uint32_t)ram[0xff8b85u - FT891_RAM_BASE];
    if (f >= 100000u && f <= 60000000u) {
        return f;
    }
    return 14200000u;
}

static void atas_reset_runtime(struct ft891_atas *a)
{
    a->motor_dir = FT891_ATAS_MOTOR_STOP;
    a->vel_nm_ms = 0;
    a->move_ms = 0u;
}

static void atas_tick_ms(struct ft891_board *b)
{
    struct ft891_atas *a = &b->atas;
    uint8_t dac;
    int32_t target_vel_nm;
    uint32_t freq_hz;

    if (!a->attached) {
        return;
    }

    dac = b->main_mcu.ram[0xff245fu - FT891_RAM_BASE]; /* rf_dac_ch10_cache */
    if ((b->main_mcu.ram[0xff2054u - FT891_RAM_BASE] & 0x01u) == 0u) {
        /* Coax bias-T motor drive is unpowered (also ignores early boot 0xff cache fill). */
        a->motor_dir = FT891_ATAS_MOTOR_STOP;
        target_vel_nm = 0;
    } else if (dac >= 0xb0u) {
        /* 0xff (~12 V): extend whip (lowers resonant frequency). */
        a->motor_dir = FT891_ATAS_MOTOR_UP;
        target_vel_nm = FT891_ATAS_SPEED_UM_MS * 1000;
    } else if (dac >= 0x38u && dac <= 0x58u) {
        /* 0x51 (~8 V): retract whip (raises resonant frequency). */
        a->motor_dir = FT891_ATAS_MOTOR_DOWN;
        target_vel_nm = -(FT891_ATAS_SPEED_UM_MS * 1000);
    } else {
        /* 0x60 (idle stop voltage) or 0x00 (off): brake/stop. */
        a->motor_dir = FT891_ATAS_MOTOR_STOP;
        target_vel_nm = 0;
    }

    if (a->coast_ms == 0u) {
        a->vel_nm_ms = target_vel_nm;
    } else {
        int32_t step = (int32_t)(((uint32_t)(FT891_ATAS_SPEED_UM_MS * 1000) + a->coast_ms / 2u)
                                 / a->coast_ms);
        if (step < 1) {
            step = 1;
        }
        if (a->vel_nm_ms < target_vel_nm) {
            a->vel_nm_ms += step;
            if (a->vel_nm_ms > target_vel_nm) {
                a->vel_nm_ms = target_vel_nm;
            }
        } else if (a->vel_nm_ms > target_vel_nm) {
            a->vel_nm_ms -= step;
            if (a->vel_nm_ms < target_vel_nm) {
                a->vel_nm_ms = target_vel_nm;
            }
        }
    }

    if (a->vel_nm_ms != 0) {
        int32_t next_pos = a->pos_um + (a->vel_nm_ms / 1000);
        if (next_pos < 0) {
            next_pos = 0;
            a->vel_nm_ms = 0;
        } else if (next_pos > FT891_ATAS_POS_MAX_UM) {
            next_pos = FT891_ATAS_POS_MAX_UM;
            a->vel_nm_ms = 0;
        }
        a->pos_um = next_pos;
        a->move_ms++;
    }

    freq_hz = board_active_tx_freq_hz(b);
    a->target_um = ft891_atas_resonant_pos_um(freq_hz);
    a->swr10 = ft891_atas_compute_swr10(a->pos_um, freq_hz, a->min_swr10);
}

/* Invert MAIN's meter_update_rev_power scaling so tx_rev_power_cal matches swr10. */
static uint8_t rev_adc_for_swr10(const struct ft891_mcu *m, uint8_t fwd_adc, uint8_t swr10)
{
    uint32_t s = (swr10 >= 10u) ? (uint32_t)swr10 : 10u;
    uint32_t r_cal;
    uint8_t grp = m->ram[0xff23afu - FT891_RAM_BASE]; /* synth_tx_pwr_band_group */
    uint32_t scale;
    uint32_t raw;

    if (s <= 10u || fwd_adc == 0u) {
        return 0u;
    }
    r_cal = ((uint32_t)fwd_adc * (s - 10u) + ((s + 10u) / 2u)) / (s + 10u);
    if (r_cal >= (uint32_t)fwd_adc) {
        r_cal = (uint32_t)fwd_adc - 1u;
    }
    /* Matches meter_update_rev_power (0x02ba44): tx_rev_power_cal = (scale * adc_raw) / 128,
     * selecting 0xff8c77 (grp == 0), 0xff8c7b (grp 1..3), or 0xff8c7f (grp > 3). */
    if (grp == 0u) {
        scale = m->ram[0xff8c77u - FT891_RAM_BASE];
    } else if (grp <= 3u) {
        scale = m->ram[0xff8c7bu - FT891_RAM_BASE];
    } else {
        scale = m->ram[0xff8c7fu - FT891_RAM_BASE];
    }
    if (scale == 0u) {
        scale = 128u;
    }
    raw = (r_cal * 128u + scale / 2u) / scale;
    return (raw > 255u) ? 255u : (uint8_t)raw;
}

static void sci_init(struct ft891_sci *s, uint32_t base_addr,
                     uint8_t vec_eri, uint8_t vec_rxi, uint8_t vec_txi,
                     uint16_t ipr_offset, uint8_t ipr_shift)
{
    zero_mem(s, sizeof(*s));
    s->base_addr = base_addr;
    s->vec_eri = vec_eri;
    s->vec_rxi = vec_rxi;
    s->vec_txi = vec_txi;
    s->ipr_offset = ipr_offset;
    s->ipr_shift = ipr_shift;
    s->ssr = (uint8_t)(SCI_SSR_TDRE | SCI_SSR_TEND);
    s->tdr = 0xffu;
    s->scmr = 0xf2u;
}

static void sci_reset(struct ft891_sci *s)
{
    uint32_t base = s->base_addr;
    uint8_t ve = s->vec_eri, vr = s->vec_rxi, vt = s->vec_txi;
    uint16_t ioff = s->ipr_offset;
    uint8_t ishift = s->ipr_shift;
    sci_init(s, base, ve, vr, vt, ioff, ishift);
}

static int sci_push_rx(struct ft891_sci *s, uint8_t b)
{
    if (s->rx_count >= FT891_SCI_FIFO_SIZE) {
        return 0;
    }
    s->rx_fifo[s->rx_tail] = b;
    s->rx_tail = (uint16_t)((s->rx_tail + 1u) % FT891_SCI_FIFO_SIZE);
    s->rx_count++;
    return 1;
}

static int sci_pop_tx(struct ft891_sci *s, uint8_t *out)
{
    if (s->tx_count == 0u) {
        return 0;
    }
    *out = s->tx_fifo[s->tx_head];
    s->tx_head = (uint16_t)((s->tx_head + 1u) % FT891_SCI_FIFO_SIZE);
    s->tx_count--;
    return 1;
}

static void sci_push_tx(struct ft891_sci *s, uint8_t b)
{
    if (s->tx_count >= FT891_SCI_FIFO_SIZE) {
        return;
    }
    s->tx_fifo[s->tx_tail] = b;
    s->tx_tail = (uint16_t)((s->tx_tail + 1u) % FT891_SCI_FIFO_SIZE);
    s->tx_count++;
    s->tx_total++;
}

static uint8_t sci_read(struct ft891_sci *s, uint32_t off)
{
    switch (off) {
    case SCI_SMR:  return s->smr;
    case SCI_BRR:  return s->brr;
    case SCI_SCR:  return s->scr;
    case SCI_TDR:  return s->tdr;
    case SCI_SSR:  return s->ssr;
    case SCI_RDR:  return s->rdr;
    case SCI_SCMR: return s->scmr;
    default:       return 0u;
    }
}

static void sci_write(struct ft891_sci *s, uint32_t off, uint8_t val)
{
    switch (off) {
    case SCI_SMR:
        s->smr = val;
        break;
    case SCI_BRR:
        s->brr = val;
        break;
    case SCI_SCR:
        s->scr = val;
        if ((val & SCI_SCR_TE) == 0u) {
            s->ssr |= (uint8_t)(SCI_SSR_TDRE | SCI_SSR_TEND);
            s->tdr_written = 0u;
            s->tx_busy = 0u;
        }
        break;
    case SCI_TDR:
        s->tdr = val;
        s->tdr_written = 1u;
        break;
    case SCI_SSR:
        /* H8SX hardware rules:
         * - TDRE (bit 7) is only cleared to 0 after TDR was written; an init
         *   write of `io_ssr = 0` leaves TDRE=1 so enabling TIE triggers TXI.
         * - RDRF (bit 6) and error flags (bits 5..3) clear when written as 0.
         */
        if ((val & SCI_SSR_TDRE) == 0u && s->tdr_written != 0u) {
            s->tdr_written = 0u;
            s->ssr &= (uint8_t)~(SCI_SSR_TDRE | SCI_SSR_TEND);
            s->tx_busy = 1u;
            if ((s->scr & SCI_SCR_TE) != 0u) {
                sci_push_tx(s, s->tdr);
            }
        }
        if ((val & SCI_SSR_RDRF) == 0u) {
            s->ssr &= (uint8_t)~SCI_SSR_RDRF;
        }
        /* Clear ORER/FER/PER (bits 5..3) if written 0 */
        s->ssr &= (uint8_t)(val | 0xc7u);
        break;
    case SCI_SCMR:
        s->scmr = val;
        break;
    default:
        break;
    }
}

static uint8_t mcu_irq_prio(const struct ft891_mcu *m, uint16_t ipr_off, uint8_t shift)
{
    uint8_t p = (uint8_t)((m->io[ipr_off & 0x0fffu] >> shift) & 0x07u);
    if (m->cpu.intm != 2u) {
        return 1u;
    }
    return p;
}

/* Step a few instructions if a slice boundary landed inside a short atomic
 * critical section (e.g., PANEL's `ldc #0x7f, exr; mov.l @tick, er0; ldc #0x78, exr`),
 * preventing a fixed slice length from stroboscopically phase-locking on the
 * masked instruction and starving timers/SCI indefinitely. */
#define IRQ_UNMASK_RETRY_STEPS 8u

static int cpu_faulted(const struct h8sx_cpu *c)
{
    return (c->status != H8SX_OK && c->status != H8SX_SLEEP) ? 1 : 0;
}

static void sci_advance_hw(struct ft891_sci *s)
{
    /* Complete in-flight TX byte shift-out -> set TDRE=1 and TEND=1 */
    if (s->tx_busy != 0u) {
        s->tx_busy = 0u;
        s->ssr |= (uint8_t)(SCI_SSR_TDRE | SCI_SSR_TEND);
    }

    /* Pull next incoming byte into RDR if RDRF is clear and RE is enabled */
    if ((s->scr & SCI_SCR_RE) != 0u
        && (s->ssr & SCI_SSR_RDRF) == 0u
        && s->rx_count > 0u) {
        s->rdr = s->rx_fifo[s->rx_head];
        s->rx_head = (uint16_t)((s->rx_head + 1u) % FT891_SCI_FIFO_SIZE);
        s->rx_count--;
        s->rx_total++;
        s->ssr |= SCI_SSR_RDRF;
    }
}

static int sci_try_irq(struct ft891_mcu *m, struct ft891_sci *s)
{
    uint8_t prio;
    if (cpu_faulted(&m->cpu)) {
        return 0;
    }
    prio = mcu_irq_prio(m, s->ipr_offset, s->ipr_shift);

    /* Raise RXI if enabled and RDRF is set */
    if ((s->scr & SCI_SCR_RIE) != 0u && (s->ssr & SCI_SSR_RDRF) != 0u) {
        if (h8sx_irq(&m->cpu, s->vec_rxi, prio)) {
            return 1;
        }
        if (m->cpu.status == H8SX_OK) {
            uint32_t i;
            for (i = 0u; i < IRQ_UNMASK_RETRY_STEPS; ++i) {
                if (h8sx_step(&m->cpu) != H8SX_OK) {
                    return 0;
                }
                if ((s->scr & SCI_SCR_RIE) == 0u || (s->ssr & SCI_SSR_RDRF) == 0u) {
                    break;
                }
                prio = mcu_irq_prio(m, s->ipr_offset, s->ipr_shift);
                if (h8sx_irq(&m->cpu, s->vec_rxi, prio)) {
                    return 1;
                }
            }
        }
    }

    /* Raise TXI if enabled and TDRE is set */
    if ((s->scr & SCI_SCR_TIE) != 0u && (s->ssr & SCI_SSR_TDRE) != 0u) {
        prio = mcu_irq_prio(m, s->ipr_offset, s->ipr_shift);
        if (h8sx_irq(&m->cpu, s->vec_txi, prio)) {
            return 1;
        }
        if (m->cpu.status == H8SX_OK) {
            uint32_t i;
            for (i = 0u; i < IRQ_UNMASK_RETRY_STEPS; ++i) {
                if (h8sx_step(&m->cpu) != H8SX_OK) {
                    return 0;
                }
                if ((s->scr & SCI_SCR_TIE) == 0u || (s->ssr & SCI_SSR_TDRE) == 0u) {
                    break;
                }
                prio = mcu_irq_prio(m, s->ipr_offset, s->ipr_shift);
                if (h8sx_irq(&m->cpu, s->vec_txi, prio)) {
                    return 1;
                }
            }
        }
    }
    return 0;
}

static void sci_service(struct ft891_mcu *m, struct ft891_sci *s)
{
    if (cpu_faulted(&m->cpu)) {
        return;
    }
    sci_advance_hw(s);
    (void)sci_try_irq(m, s);
}

static struct ft891_sci *find_main_sci(struct ft891_board *b, uint32_t addr, uint32_t *off)
{
    if (addr >= b->main_sci5.base_addr && addr < b->main_sci5.base_addr + 7u) {
        *off = addr - b->main_sci5.base_addr;
        return &b->main_sci5;
    }
    if (addr >= b->main_sci2.base_addr && addr < b->main_sci2.base_addr + 7u) {
        *off = addr - b->main_sci2.base_addr;
        return &b->main_sci2;
    }
    if (addr >= b->main_sci4.base_addr && addr < b->main_sci4.base_addr + 7u) {
        *off = addr - b->main_sci4.base_addr;
        return &b->main_sci4;
    }
    if (addr >= b->main_sci6.base_addr && addr < b->main_sci6.base_addr + 7u) {
        *off = addr - b->main_sci6.base_addr;
        return &b->main_sci6;
    }
    return NULL;
}

static struct ft891_sci *find_panel_sci(struct ft891_board *b, uint32_t addr, uint32_t *off)
{
    if (addr >= b->panel_sci4.base_addr && addr < b->panel_sci4.base_addr + 7u) {
        *off = addr - b->panel_sci4.base_addr;
        return &b->panel_sci4;
    }
    return NULL;
}

struct rf_beacon {
    uint32_t freq_hz;
    uint32_t half_width_hz;
    uint8_t strength;
};

static uint8_t smeter_strength_to_dsp_raw(uint8_t strength)
{
    /* MAIN meter_interp_smeter uses a descending curve (254=S0 .. 4=S9+60). */
    return (uint8_t)(254u - ((uint32_t)strength * 250u) / 255u);
}

static uint8_t synthetic_rf_scope_adc(uint32_t freq_hz, uint64_t sim_ms)
{
    static const struct rf_beacon beacons[] = {
        /* 80m */
        {  3530000u,  800u, 150u },
        {  3573000u, 2200u, 195u },
        {  3850000u, 2600u, 145u },
        /* 40m */
        {  7000000u,  900u, 165u },
        {  7028000u,  700u, 185u },
        {  7040000u,  650u, 140u },
        {  7074000u, 2400u, 215u },
        {  7185000u, 2800u, 175u },
        {  7200000u, 2600u, 160u },
        /* 30m */
        { 10106000u,  700u, 155u },
        { 10136000u, 2200u, 200u },
        /* 20m */
        { 14028000u,  700u, 180u },
        { 14060000u,  650u, 190u },
        { 14074000u, 2500u, 225u },
        { 14200000u, 2800u, 175u },
        { 14230000u, 2600u, 155u },
        { 14285000u, 2800u, 195u },
        /* 17m */
        { 18080000u,  700u, 150u },
        { 18100000u, 2200u, 185u },
        { 18130000u, 2500u, 145u },
        /* 15m */
        { 21028000u,  700u, 165u },
        { 21074000u, 2400u, 205u },
        { 21300000u, 2800u, 165u },
        /* 10m & 6m */
        { 28028000u,  700u, 155u },
        { 28074000u, 2400u, 195u },
        { 28400000u, 2800u, 180u },
        { 50125000u, 2600u, 150u },
        { 50313000u, 2400u, 200u },
    };
    uint32_t hash = (freq_hz >> 7) ^ (uint32_t)(sim_ms >> 6);
    uint32_t level;
    size_t i;

    hash ^= hash >> 16;
    hash *= 0x45d9f3bu;
    hash ^= hash >> 16;
    level = 26u + (hash & 0x0fu);

    for (i = 0; i < sizeof(beacons) / sizeof(beacons[0]); ++i) {
        uint32_t dist = (freq_hz >= beacons[i].freq_hz)
                            ? (freq_hz - beacons[i].freq_hz)
                            : (beacons[i].freq_hz - freq_hz);
        uint32_t w = beacons[i].half_width_hz;
        if (dist < w) {
            /* Smooth triangular peak + subtle QSB shimmer */
            uint32_t sig = ((uint32_t)beacons[i].strength * (w - dist)) / w;
            uint32_t qsb = ((uint32_t)(sim_ms >> 7) + (uint32_t)i * 7u) & 0x0fu;
            if (sig > qsb) {
                sig -= qsb;
            }
            if (sig > level) {
                level = sig;
            }
        }
    }
    return (level > 255u) ? 255u : (uint8_t)level;
}

static void handle_adc_start(struct ft891_board *b, struct ft891_mcu *m, uint8_t adcsr)
{
    /* Instant conversion: populate ADDRA..ADDRH (high byte = 8-bit sample),
     * clear ADST (bit 5), and set ADF (bit 7). */
    uint8_t ch[8];
    unsigned i;
    for (i = 0; i < 8u; ++i) {
        ch[i] = 0u;
    }
    if (m->is_panel) {
        ch[0] = b->panel_adc_an0;
    } else {
        uint8_t tx_active = (m->ram[0xff2011u - FT891_RAM_BASE] & 0x80u) ? 1u : 0u; /* wait_display_flags */
        uint8_t scope_active = m->ram[0xff8a57u - FT891_RAM_BASE];                  /* scope_sweep_state */
        ch[0] = b->adc_alc;
        if (tx_active && b->atas.attached) {
            uint8_t fwd = b->adc_fwd_power;
            ch[2] = fwd;
            ch[1] = rev_adc_for_swr10(m, fwd, b->atas.swr10);
        } else if (tx_active && b->fc50.attached && b->fc50.antenna_swr10 >= 10u) {
            uint8_t fwd = b->adc_fwd_power;
            ch[2] = fwd;
            ch[1] = rev_adc_for_swr10(m, fwd, b->fc50.swr10);
        } else {
            ch[1] = b->adc_rev_power;
            ch[2] = tx_active ? b->adc_fwd_power : b->adc_fm_smeter;
        }
        if (b->rf_scope_enabled && !tx_active && scope_active != 0u) {
            uint32_t freq_hz = ((uint32_t)m->ram[0xff8a3cu - FT891_RAM_BASE] << 24)
                               | ((uint32_t)m->ram[0xff8a3du - FT891_RAM_BASE] << 16)
                               | ((uint32_t)m->ram[0xff8a3eu - FT891_RAM_BASE] << 8)
                               | (uint32_t)m->ram[0xff8a3fu - FT891_RAM_BASE];
            ch[3] = synthetic_rf_scope_adc(freq_hz, b->sim_ms);
        } else {
            ch[3] = b->adc_id_current;
        }
        ch[4] = b->adc_vdd;
    }
    for (i = 0; i < 8u; ++i) {
        uint32_t reg_off = (IO_ADDRA - FT891_IO_BASE) + i * 2u;
        m->io[reg_off] = ch[i];
        m->io[reg_off + 1u] = 0u;
    }
    m->io[IO_ADCSR - FT891_IO_BASE] = (uint8_t)((adcsr & 0xdfu) | 0x80u);
}

static uint8_t main_read8(void *ctx, uint32_t addr)
{
    struct ft891_board *b = (struct ft891_board *)ctx;
    struct ft891_mcu *m = &b->main_mcu;
    addr &= 0x00ffffffu;

    if (addr < FT891_FLASH_SIZE) {
        return m->flash[addr];
    }
    if (addr >= FT891_RAM_BASE && addr < FT891_RAM_BASE + FT891_RAM_SIZE) {
        return m->ram[addr - FT891_RAM_BASE];
    }
    if (addr >= FT891_IO_EXT_BASE && addr < FT891_IO_EXT_BASE + FT891_IO_EXT_SIZE) {
        if (mcu_addr_stopped(m, addr)) {
            return 0u;
        }
        return m->io_ext[addr - FT891_IO_EXT_BASE];
    }
    if (addr >= FT891_IO_BASE) {
        uint32_t sci_off = 0;
        struct ft891_sci *sci;
        if (mcu_addr_stopped(m, addr)) {
            return 0u;
        }
        sci = find_main_sci(b, addr, &sci_off);
        if (sci != NULL) {
            return sci_read(sci, sci_off);
        }
        switch (addr) {
        case IO_PORT1: {
            /* Bit 7 = CAT RTS input (active-low: 0 = host ready to receive),
             * Bit 2 = DC power good (1), bit 3 = PWR/LOCK button (active-low). */
            uint8_t v = 0x7fu;
            if (!b->dc_power_good) {
                v &= (uint8_t)~0x04u;
            }
            if ((b->key_mask & (1u << FT891_KEY_POWER)) != 0u) {
                v &= (uint8_t)~0x08u;
            }
            return v;
        }
        case IO_PORT2: {
            /* Active-low MIC PTT (bit 7), TX-REQ (bit 6), DATA PTT (bit 4),
             * CW dot / straight key (bit 3), CW dash (bit 2). */
            uint8_t v = 0xffu;
            if (b->mic_ptt) {
                v &= (uint8_t)~0x80u;
            }
            if (b->tx_req) {
                v &= (uint8_t)~0x40u;
            }
            if (b->data_ptt) {
                v &= (uint8_t)~0x10u;
            }
            if (b->cw_dot) {
                v &= (uint8_t)~0x08u;
            }
            if (b->cw_dash) {
                v &= (uint8_t)~0x04u;
            }
            return v;
        }
        case IO_PORTA:
            /* Bit 7 = ATAS-120A overcurrent / fault input (1 = fault, 0 = normal). */
            return (b->atas.attached && b->atas.overcurrent) ? 0x80u : 0x00u;
        case IO_PORTB:
            return 0xffu; /* active-low keypad/strap bits idle high */
        case IO_PORTI:
            /* Bit 0=1 (no SWR/thermal fault), bit 1=0 (VOX idle),
             * bit 2=0 when external FC-50 tuner is attached (1 = none). */
            return b->fc50.attached ? 0xf9u : 0xfdu;
        case IO_PORTF: {
            uint8_t pfdr = m->io[IO_PFDR - FT891_IO_BASE];
            uint8_t v = (uint8_t)((pfdr & (uint8_t)~FT891_FRAM_PIN_MISO)
                                  | (b->fram.miso ? FT891_FRAM_PIN_MISO : 0u));
            return v;
        }
        default:
            return m->io[addr - FT891_IO_BASE];
        }
    }
    return 0xffu;
}

static void dsp_reset_attached(struct ft891_board *b)
{
    struct ft891_dsp_board *d = b->dsp;
    uint8_t guard_enabled;
    uint8_t cfi_enabled;
    uint32_t guard_pcs[FT891_DSP_MAX_GUARD_PCS];
    uint8_t guard_pc_count;
    void *audio_ctx;
    ft891_dsp_audio_rx_cb audio_rx;
    ft891_dsp_audio_tx_cb audio_tx;
    uint32_t mock_adc;
    uint64_t t2_presc;
    uint8_t tx_tog;
    int64_t tx_s, tx_e;
    int (*saved_aot_run)(struct c674x_cpu *, uint64_t);
    void *saved_aot_ctx;
    void (*saved_aot_invalidate)(struct c674x_cpu *);
    void (*saved_aot_check_l2_write)(struct c674x_cpu *, uint32_t, uint32_t);
    const uint64_t *saved_aot_pkt_hw_mask;
    uint64_t saved_aot_code_page_mask[C674X_CODE_PG_WORDS];
    unsigned i;

    if (d == NULL) {
        return;
    }
    guard_enabled = d->dvs_flash_guard;
    cfi_enabled = d->dvs_cfi_enabled;
    guard_pc_count = d->dvs_writer_pc_count;
    for (i = 0u; i < guard_pc_count && i < FT891_DSP_MAX_GUARD_PCS; ++i) {
        guard_pcs[i] = d->dvs_writer_pcs[i];
    }
    audio_ctx = d->audio_cb_ctx;
    audio_rx = d->audio_rx_cb;
    audio_tx = d->audio_tx_cb;
    mock_adc = d->mock_adc_sample;
    t2_presc = d->timer2_prescale;
    tx_tog = d->tx_toggle_enabled;
    tx_s = d->tx_toggle_start_int5;
    tx_e = d->tx_toggle_end_int5;

    /* Preserve attached AOT/JIT hooks across CPU reset (L2 code did not change;
     * loading a new DSP image invalidates AOT via ft891_dsp_board_load_* first). */
    saved_aot_run = d->cpu.aot_run;
    saved_aot_ctx = d->cpu.aot_ctx;
    saved_aot_invalidate = d->cpu.aot_invalidate;
    saved_aot_check_l2_write = d->cpu.aot_check_l2_write;
    saved_aot_pkt_hw_mask = d->cpu.aot_pkt_hw_mask;
    for (i = 0u; i < C674X_CODE_PG_WORDS; ++i) {
        saved_aot_code_page_mask[i] = d->cpu.aot_code_page_mask[i];
    }
    d->cpu.aot_invalidate = NULL;

    ft891_dsp_board_reset(d);

    d->cpu.aot_run = saved_aot_run;
    d->cpu.aot_ctx = saved_aot_ctx;
    d->cpu.aot_invalidate = saved_aot_invalidate;
    d->cpu.aot_check_l2_write = saved_aot_check_l2_write;
    d->cpu.aot_pkt_hw_mask = saved_aot_pkt_hw_mask;
    for (i = 0u; i < C674X_CODE_PG_WORDS; ++i) {
        d->cpu.aot_code_page_mask[i] = saved_aot_code_page_mask[i];
    }

    d->cpu.pc = b->dsp_entry_pc ? b->dsp_entry_pc : FT891_DSP_ADDR_ENTRY;
    ft891_dsp_board_set_dvs_writer_pcs(d, guard_pcs, guard_pc_count);
    ft891_dsp_board_set_dvs_flash_guard(d, guard_enabled ? 1 : 0);
    ft891_dsp_board_set_dvs_cfi(d, cfi_enabled ? 1 : 0);
    ft891_dsp_board_set_audio_callbacks(d, audio_ctx, audio_rx, audio_tx);
    ft891_dsp_board_set_rx_unmuted(d, b->dsp_rx_unmuted ? 1 : 0);
    d->mock_adc_sample = mock_adc;
    d->timer2_prescale = t2_presc ? t2_presc : 1ULL;
    if (tx_tog) {
        ft891_dsp_board_set_tx_toggle(d, tx_s, tx_e);
    }
    b->dsp_target_cycles = 0ULL;
    b->dsp_f0_pending = 0u;
    b->dsp_sync_slices = 0u;
}

static void main_write8(void *ctx, uint32_t addr, uint8_t val)
{
    struct ft891_board *b = (struct ft891_board *)ctx;
    struct ft891_mcu *m = &b->main_mcu;
    addr &= 0x00ffffffu;

    if (addr < FT891_RAM_BASE ||
        (addr >= FT891_RAM_BASE + FT891_RAM_SIZE && addr < FT891_IO_EXT_BASE)) {
        m->invalid_writes++;
        return;
    }
    if (addr >= FT891_RAM_BASE && addr < FT891_RAM_BASE + FT891_RAM_SIZE) {
        m->ram[addr - FT891_RAM_BASE] = val;
        return;
    }
    if (addr >= FT891_IO_EXT_BASE && addr < FT891_IO_EXT_BASE + FT891_IO_EXT_SIZE) {
        if (mcu_addr_stopped(m, addr)) {
            return;
        }
        m->io_ext[addr - FT891_IO_EXT_BASE] = val;
        return;
    }
    if (addr >= FT891_IO_BASE) {
        uint32_t sci_off = 0;
        struct ft891_sci *sci;
        uint8_t prev_io;
        if (mcu_addr_stopped(m, addr)) {
            return;
        }
        sci = find_main_sci(b, addr, &sci_off);
        if (sci != NULL) {
            sci_write(sci, sci_off, val);
            return;
        }
        if (addr == IO_SCKCR_HI) {
            val &= 0x07u;
        } else if (addr == IO_SCKCR_LO) {
            val &= 0x77u;
        }
        prev_io = m->io[addr - FT891_IO_BASE];
        m->io[addr - FT891_IO_BASE] = val;
        switch (addr) {
        case IO_INTCR:
            m->cpu.intm = (uint8_t)((val >> 4) & 0x03u);
            break;
        case IO_PIDR:
            if (b->dsp != NULL) {
                uint8_t prev_drst = (uint8_t)((prev_io & 0x80u) != 0u);
                uint8_t next_drst = (uint8_t)((val & 0x80u) != 0u);
                if (prev_drst && !next_drst) {
                    if (b->dsp->cpu.cycle < b->dsp_target_cycles) {
                        (void)ft891_dsp_board_step_cycles(
                            b->dsp, b->dsp_target_cycles - b->dsp->cpu.cycle);
                    }
                    b->dsp_in_reset = 1u;
                    b->dsp_sync_slices = 0u;
                } else if (!prev_drst && next_drst && b->dsp_in_reset) {
                    b->dsp_in_reset = 0u;
                    dsp_reset_attached(b);
                }
            }
            break;
        case IO_PFDR:
#if !defined(__wasm__)
            b->fram.obs_pc = m->cpu.exec_pc;
            b->fram.obs_insn = m->cpu.insns;
            b->fram.obs_fg_insn = m->cpu.fg_insns;
            b->fram.obs_irq_depth = m->cpu.irq_depth;
#endif
            (void)ft891_fram_update_pins(
                &b->fram,
                (uint8_t)((val & FT891_FRAM_PIN_CS) != 0u),
                (uint8_t)((val & FT891_FRAM_PIN_SCK) != 0u),
                (uint8_t)((val & FT891_FRAM_PIN_MOSI) != 0u),
                (uint8_t)((val & FT891_FRAM_PIN_WP) != 0u));
            break;
        case IO_ADCSR:
            if ((val & 0x20u) != 0u) {
                handle_adc_start(b, m, val);
            }
            break;
        default:
            break;
        }
    }
}

static void main_write16(void *ctx, uint32_t addr, uint16_t val)
{
    struct ft891_board *b = (struct ft891_board *)ctx;
    addr &= 0x00ffffffu;
    if (wdt_write16(&b->main_mcu, addr, val)) {
        return;
    }
    main_write8(ctx, addr, (uint8_t)(val >> 8));
    main_write8(ctx, (addr + 1u) & 0x00ffffffu, (uint8_t)(val & 0xffu));
}

static uint8_t panel_read8(void *ctx, uint32_t addr)
{
    struct ft891_board *b = (struct ft891_board *)ctx;
    struct ft891_mcu *m = &b->panel_mcu;
    addr &= 0x00ffffffu;

    if (addr < FT891_FLASH_SIZE) {
        return m->flash[addr];
    }
    if (addr >= FT891_RAM_BASE && addr < FT891_RAM_BASE + FT891_RAM_SIZE) {
        return m->ram[addr - FT891_RAM_BASE];
    }
    if (addr >= FT891_IO_EXT_BASE && addr < FT891_IO_EXT_BASE + FT891_IO_EXT_SIZE) {
        if (mcu_addr_stopped(m, addr)) {
            return 0u;
        }
        return m->io_ext[addr - FT891_IO_EXT_BASE];
    }
    if (addr >= FT891_IO_BASE) {
        uint32_t sci_off = 0;
        struct ft891_sci *sci;
        if (mcu_addr_stopped(m, addr)) {
            return 0u;
        }
        sci = find_panel_sci(b, addr, &sci_off);
        if (sci != NULL) {
            return sci_read(sci, sci_off);
        }
        switch (addr) {
        case IO_PORT1:
            /* Bit 0 = power-good (high = powered; low triggers IRQ0 shutdown) */
            return b->dc_power_good ? 0xffu : 0xfeu;
        case IO_PANEL_KEYS0:
            /* Active-low keys 0..7 */
            return (uint8_t)(~(b->key_mask & 0xffu));
        case IO_PORTF:
            /* Active-low keys 8..12 in bits 0..4; bits 5..7 idle high */
            return (uint8_t)(~((b->key_mask >> 8) & 0x1fu));
        case IO_PANEL_P2:
            return 0xffu; /* bit 4 idle high */
        case IO_TPU_TCNT_1:
            return (uint8_t)(b->enc1_count >> 8);
        case IO_TPU_TCNT_1 + 1u:
            return (uint8_t)(b->enc1_count & 0xffu);
        case IO_TPU_TCNT_2:
            return (uint8_t)(b->enc2_count >> 8);
        case IO_TPU_TCNT_2 + 1u:
            return (uint8_t)(b->enc2_count & 0xffu);
        case IO_PANEL_ENC3:
            return (uint8_t)(b->enc3_count >> 8);
        case IO_PANEL_ENC3 + 1u:
            return (uint8_t)(b->enc3_count & 0xffu);
        default:
            return m->io[addr - FT891_IO_BASE];
        }
    }
    return 0xffu;
}

static void panel_write8(void *ctx, uint32_t addr, uint8_t val)
{
    struct ft891_board *b = (struct ft891_board *)ctx;
    struct ft891_mcu *m = &b->panel_mcu;
    addr &= 0x00ffffffu;

    if (addr < FT891_RAM_BASE ||
        (addr >= FT891_RAM_BASE + FT891_RAM_SIZE && addr < FT891_IO_EXT_BASE)) {
        m->invalid_writes++;
        return;
    }
    if (addr >= FT891_RAM_BASE && addr < FT891_RAM_BASE + FT891_RAM_SIZE) {
        m->ram[addr - FT891_RAM_BASE] = val;
        if (addr >= FT891_LCD_FB_ADDR && addr < FT891_LCD_FB_ADDR + FT891_LCD_FB_SIZE) {
            b->lcd_write_count++;
        }
        return;
    }
    if (addr >= FT891_IO_EXT_BASE && addr < FT891_IO_EXT_BASE + FT891_IO_EXT_SIZE) {
        if (mcu_addr_stopped(m, addr)) {
            return;
        }
        m->io_ext[addr - FT891_IO_EXT_BASE] = val;
        return;
    }
    if (addr >= FT891_IO_BASE) {
        uint32_t sci_off = 0;
        struct ft891_sci *sci;
        if (mcu_addr_stopped(m, addr)) {
            return;
        }
        sci = find_panel_sci(b, addr, &sci_off);
        if (sci != NULL) {
            sci_write(sci, sci_off, val);
            return;
        }
        if (addr == IO_SCKCR_HI) {
            val &= 0x07u;
        } else if (addr == IO_SCKCR_LO) {
            val &= 0x77u;
        }
        m->io[addr - FT891_IO_BASE] = val;
        switch (addr) {
        case IO_INTCR:
            m->cpu.intm = (uint8_t)((val >> 4) & 0x03u);
            break;
        case IO_ADCSR:
            if ((val & 0x20u) != 0u) {
                handle_adc_start(b, m, val);
            }
            break;
        case IO_TPU_TCNT_1:
            b->enc1_count = (uint16_t)((b->enc1_count & 0x00ffu) | ((uint16_t)val << 8));
            break;
        case IO_TPU_TCNT_1 + 1u:
            b->enc1_count = (uint16_t)((b->enc1_count & 0xff00u) | val);
            break;
        case IO_TPU_TCNT_2:
            b->enc2_count = (uint16_t)((b->enc2_count & 0x00ffu) | ((uint16_t)val << 8));
            break;
        case IO_TPU_TCNT_2 + 1u:
            b->enc2_count = (uint16_t)((b->enc2_count & 0xff00u) | val);
            break;
        case IO_PANEL_ENC3:
            b->enc3_count = (uint16_t)((b->enc3_count & 0x00ffu) | ((uint16_t)val << 8));
            break;
        case IO_PANEL_ENC3 + 1u:
            b->enc3_count = (uint16_t)((b->enc3_count & 0xff00u) | val);
            break;
        default:
            break;
        }
    }
}

static void panel_write16(void *ctx, uint32_t addr, uint16_t val)
{
    struct ft891_board *b = (struct ft891_board *)ctx;
    addr &= 0x00ffffffu;
    if (wdt_write16(&b->panel_mcu, addr, val)) {
        return;
    }
    panel_write8(ctx, addr, (uint8_t)(val >> 8));
    panel_write8(ctx, (addr + 1u) & 0x00ffffffu, (uint8_t)(val & 0xffu));
}

static void build_mcu_buses(struct ft891_board *b,
                            struct h8sx_bus *mbus,
                            struct h8sx_bus *pbus)
{
    zero_mem(mbus, sizeof(*mbus));
    zero_mem(pbus, sizeof(*pbus));
    mbus->ctx = b;
    mbus->read8 = main_read8;
    mbus->write8 = main_write8;
    mbus->write16 = main_write16;
    mbus->fast_flash = b->main_mcu.flash;
    mbus->fast_flash_size = FT891_FLASH_SIZE;
    mbus->fast_ram = b->main_mcu.ram;
    mbus->fast_ram_base = FT891_RAM_BASE;
    mbus->fast_ram_size = FT891_RAM_SIZE;

    pbus->ctx = b;
    pbus->read8 = panel_read8;
    pbus->write8 = panel_write8;
    pbus->write16 = panel_write16;
    pbus->fast_flash = b->panel_mcu.flash;
    pbus->fast_flash_size = FT891_FLASH_SIZE;
    pbus->fast_ram = b->panel_mcu.ram;
    pbus->fast_ram_base = FT891_RAM_BASE;
    pbus->fast_ram_size = FT891_RAM_SIZE;
    pbus->fast_ram_watch_lo = FT891_LCD_FB_ADDR;
    pbus->fast_ram_watch_hi = FT891_LCD_FB_ADDR + FT891_LCD_FB_SIZE;
}

void ft891_board_init(struct ft891_board *b)
{
    size_t i;
    zero_mem(b, sizeof(*b));

    for (i = 0; i < FT891_FLASH_SIZE; ++i) {
        b->main_mcu.flash[i] = 0xffu;
        b->panel_mcu.flash[i] = 0xffu;
    }
    b->main_mcu.is_panel = 0u;
    b->panel_mcu.is_panel = 1u;

    ft891_fram_init(&b->fram);
    ft891_fram_seed_power_on(&b->fram);
    ft891_dsp_init(&b->dsp_mock);
    b->dsp = NULL;
    b->dsp_entry_pc = FT891_DSP_ADDR_ENTRY;
    b->dsp_in_reset = 0u;
    b->dsp_f0_pending = 0u;
    b->dsp_rx_unmuted = 1u;
    b->dsp_sync_slices = 0u;
    b->dsp_target_cycles = 0ULL;

    sci_init(&b->main_sci5, 0xfff600u, VEC_ERI5, VEC_RXI5, VEC_TXI5, IPR_OFF_SCI5, 0u);
    sci_init(&b->panel_sci4, 0xfffe90u, VEC_ERI4, VEC_RXI4, VEC_TXI4, IPR_OFF_SCI4, 4u);
    sci_init(&b->main_sci2, 0xffff60u, VEC_ERI2, VEC_RXI2, VEC_TXI2, IPR_OFF_SCI2, 4u);
    sci_init(&b->main_sci4, 0xfffe90u, VEC_ERI4, VEC_RXI4, VEC_TXI4, IPR_OFF_SCI4, 4u);
    sci_init(&b->main_sci6, 0xfff610u, VEC_ERI6, VEC_RXI6, VEC_TXI6, IPR_OFF_SCI6, 4u);

    b->fc50.attached = 0u;
    b->fc50.wait_ms = 250u;
    b->fc50.tune_ms = 800u;
    b->fc50.antenna_swr10 = 0u;
    b->fc50.matched_swr10 = 11u;

    b->atas.attached = 0u;
    b->atas.pos_um = 290000; /* ~20 m default extension */
    b->atas.target_um = 290000;
    b->atas.min_swr10 = 12u; /* 1.2:1 ideal match */
    b->atas.swr10 = 12u;
    b->atas.coast_ms = 45u;
    b->atas.overcurrent = 0u;
    b->rf_scope_enabled = 1u;

    b->dc_power_good = 1u;
    b->adc_vdd = 0x8au;       /* ~13.8V with factory default calibration */
    b->adc_fwd_power = 0x80u; /* moderate TX forward power */
    b->adc_rev_power = 0x08u; /* low reflected power (~1.1:1 SWR) */
    b->adc_alc = 0x40u;
    b->adc_id_current = 0x50u;
    b->adc_fm_smeter = 53u; /* ~S3 idle noise floor */
    b->dsp_mock.state.smeter_raw = smeter_strength_to_dsp_raw(53u);
    b->panel_adc_an0 = 0x80u;

    b->slices_per_ms = 16u;
    b->main_insns_per_slice = FT891_SLICE_INSNS;
    b->panel_insns_per_slice = FT891_SLICE_INSNS;
    mcu_init_clock_defaults(&b->main_mcu);
    mcu_init_clock_defaults(&b->panel_mcu);

    {
        struct h8sx_bus mbus;
        struct h8sx_bus pbus;
        build_mcu_buses(b, &mbus, &pbus);
        h8sx_init(&b->main_mcu.cpu, mbus);
        h8sx_init(&b->panel_mcu.cpu, pbus);
    }
}

void ft891_board_rewire_bus(struct ft891_board *b)
{
    if (b == NULL) {
        return;
    }
    build_mcu_buses(b, &b->main_mcu.cpu.bus, &b->panel_mcu.cpu.bus);
}

void ft891_board_load_main_flash(struct ft891_board *b, const uint8_t *buf, size_t len)
{
    size_t i;
    size_t n = (buf != NULL && len < FT891_FLASH_SIZE) ? len : (buf != NULL ? FT891_FLASH_SIZE : 0u);
    for (i = 0; i < n; ++i) {
        b->main_mcu.flash[i] = buf[i];
    }
    for (; i < FT891_FLASH_SIZE; ++i) {
        b->main_mcu.flash[i] = 0xffu;
    }
}

void ft891_board_load_panel_flash(struct ft891_board *b, const uint8_t *buf, size_t len)
{
    size_t i;
    size_t n = (buf != NULL && len < FT891_FLASH_SIZE) ? len : (buf != NULL ? FT891_FLASH_SIZE : 0u);
    for (i = 0; i < n; ++i) {
        b->panel_mcu.flash[i] = buf[i];
    }
    for (; i < FT891_FLASH_SIZE; ++i) {
        b->panel_mcu.flash[i] = 0xffu;
    }
}

void ft891_board_attach_dsp(struct ft891_board *b, struct ft891_dsp_board *dsp)
{
    if (b == NULL) {
        return;
    }
    b->dsp = dsp;
    b->dsp_in_reset = 0u;
    b->dsp_f0_pending = 0u;
    b->dsp_sync_slices = 0u;
    b->dsp_target_cycles = 0ULL;
    if (dsp != NULL) {
        if (dsp->cpu.bus.l2_ram != dsp->l2_ram) {
            ft891_dsp_board_init(dsp);
        }
        ft891_dsp_board_set_rx_unmuted(dsp, b->dsp_rx_unmuted ? 1 : 0);
    }
}

void ft891_board_detach_dsp(struct ft891_board *b)
{
    if (b == NULL) {
        return;
    }
    b->dsp = NULL;
    b->dsp_in_reset = 0u;
    b->dsp_f0_pending = 0u;
    b->dsp_sync_slices = 0u;
    b->dsp_target_cycles = 0ULL;
}

int ft891_board_load_dsp_bin(struct ft891_board *b, const uint8_t *buf, size_t len, uint32_t entry_pc)
{
    if (b == NULL || b->dsp == NULL || buf == NULL || len == 0u) {
        return 0;
    }
    ft891_dsp_board_load_l2(b->dsp, buf, len);
    b->dsp_entry_pc = entry_pc ? entry_pc : FT891_DSP_ADDR_ENTRY;
    b->dsp_in_reset = 0u;
    dsp_reset_attached(b);
    return 1;
}

int ft891_board_load_dsp_dat(struct ft891_board *b, const uint8_t *dat, size_t len)
{
    uint32_t entry_pc = FT891_DSP_ADDR_ENTRY;
    if (b == NULL || b->dsp == NULL || dat == NULL || len == 0u) {
        return 0;
    }
    if (!ft891_dsp_board_load_dat(b->dsp, dat, len, &entry_pc)) {
        return 0;
    }
    b->dsp_entry_pc = entry_pc;
    b->dsp_in_reset = 0u;
    dsp_reset_attached(b);
    return 1;
}

void ft891_board_reset(struct ft891_board *b)
{
    b->main_mcu.invalid_writes = b->panel_mcu.invalid_writes = 0u;
    zero_mem(b->main_mcu.ram, sizeof(b->main_mcu.ram));
    zero_mem(b->main_mcu.io_ext, sizeof(b->main_mcu.io_ext));
    zero_mem(b->main_mcu.io, sizeof(b->main_mcu.io));
    zero_mem(b->panel_mcu.ram, sizeof(b->panel_mcu.ram));
    zero_mem(b->panel_mcu.io_ext, sizeof(b->panel_mcu.io_ext));
    zero_mem(b->panel_mcu.io, sizeof(b->panel_mcu.io));

    /* Idle SPI Port F lines high (CS=1, SCK=1) */
    b->main_mcu.io[IO_PFDR - FT891_IO_BASE] = (uint8_t)(FT891_FRAM_PIN_CS | FT891_FRAM_PIN_SCK);
    mcu_init_clock_defaults(&b->main_mcu);
    mcu_init_clock_defaults(&b->panel_mcu);
    ft891_fram_reset_bus(&b->fram);
    ft891_dsp_reset_runtime(&b->dsp_mock);
    b->dsp_in_reset = 0u;
    b->dsp_f0_pending = 0u;
    b->dsp_sync_slices = 0u;
    b->dsp_target_cycles = 0ULL;
    if (b->dsp != NULL) {
        dsp_reset_attached(b);
    }

    sci_reset(&b->main_sci5);
    sci_reset(&b->panel_sci4);
    sci_reset(&b->main_sci2);
    sci_reset(&b->main_sci4);
    sci_reset(&b->main_sci6);
    wdt_reset_runtime(&b->main_mcu.wdt);
    wdt_reset_runtime(&b->panel_mcu.wdt);
    fc50_reset_runtime(&b->fc50);
    atas_reset_runtime(&b->atas);

    b->cat_out_head = 0u;
    b->cat_out_tail = 0u;
    b->cat_out_count = 0u;
    b->sim_ms = 0u;
    b->lcd_write_count = 0u;
    b->main_tpu0_pending = 0u;
    b->panel_tpu3_pending = 0u;

    {
        struct h8sx_bus mbus;
        struct h8sx_bus pbus;
        build_mcu_buses(b, &mbus, &pbus);
        h8sx_init(&b->main_mcu.cpu, mbus);
        h8sx_init(&b->panel_mcu.cpu, pbus);
    }
    h8sx_reset(&b->main_mcu.cpu);
    h8sx_reset(&b->panel_mcu.cpu);
}

static void pump_wires(struct ft891_board *b)
{
    uint8_t byte_val = 0u;
    int m_sci5_run = !mcu_mstp_sci5(&b->main_mcu);
    int p_sci4_run = !mcu_mstp_sci4(&b->panel_mcu);
    int m_sci2_run = !mcu_mstp_sci2(&b->main_mcu);
    int m_sci4_run = !mcu_mstp_sci4(&b->main_mcu);
    int m_sci6_run = !mcu_mstp_sci6(&b->main_mcu);

    /* MAIN SCI5 -> PANEL SCI4 */
    if (m_sci5_run) {
        while (sci_pop_tx(&b->main_sci5, &byte_val)) {
            if (p_sci4_run) {
                (void)sci_push_rx(&b->panel_sci4, byte_val);
            }
        }
    }
    /* PANEL SCI4 -> MAIN SCI5 */
    if (p_sci4_run) {
        while (sci_pop_tx(&b->panel_sci4, &byte_val)) {
            if (m_sci5_run) {
                (void)sci_push_rx(&b->main_sci5, byte_val);
            }
        }
    }
    /* MAIN SCI2 <-> DSP (always-on real C6746 DSP when attached, else dsp_mock) */
    if (b->dsp != NULL) {
        if (!b->dsp->tx_toggle_enabled) {
            uint8_t tx_active = ((b->main_mcu.ram[0xff2011u - FT891_RAM_BASE] & 0x80u) != 0u
                                 || b->dsp_mock.state.tx_active != 0u) ? 1u : 0u;
            if (tx_active) {
                b->dsp->gpio_in01 &= ~(1u << 28); /* GP1[12] low = TX */
            } else {
                b->dsp->gpio_in01 |= (1u << 28);  /* GP1[12] high = RX */
            }
        }
        {
            int cw_keyed = (b->cw_dot || b->cw_dash || b->tx_req) ? 1 : 0;
            ft891_dsp_board_set_rx_unmuted(b->dsp, (b->dsp_rx_unmuted && !cw_keyed) ? 1 : 0);
        }
        if (m_sci2_run) {
            while (sci_pop_tx(&b->main_sci2, &byte_val)) {
                uint8_t was_link_ready = b->dsp_mock.state.link_ready;
                uint8_t was_rx_pos = b->dsp_mock.rx_pos;
                uint8_t discard = 0u;
                if (!b->dsp_in_reset) {
                    ft891_dsp_board_uart_push_rx(b->dsp, byte_val);
                }
                /* Passive wire-tap into dsp_mock for telemetry/assertions; discard mock TX */
                ft891_dsp_rx_byte(&b->dsp_mock, byte_val);
                b->dsp_mock.state.link_ready = was_link_ready;
                if (was_rx_pos == 0u) {
                    b->dsp_f0_pending = (byte_val == 0xf0u) ? 2u : 0u;
                }
                while (ft891_dsp_pop_tx(&b->dsp_mock, &discard)) {
                }
            }
        }
        while (!b->dsp_in_reset && ft891_dsp_board_uart_pop_tx(b->dsp, &byte_val)) {
            if (b->dsp_f0_pending == 2u) {
                b->dsp_mock.state.version_minor = byte_val;
                b->dsp_f0_pending = 1u;
            } else if (b->dsp_f0_pending == 1u) {
                b->dsp_mock.state.version_major = byte_val;
                b->dsp_mock.state.link_ready = 1u;
                b->dsp_f0_pending = 0u;
            }
            if (m_sci2_run) {
                (void)sci_push_rx(&b->main_sci2, byte_val);
            }
        }
    } else {
        if (m_sci2_run) {
            while (sci_pop_tx(&b->main_sci2, &byte_val)) {
                ft891_dsp_rx_byte(&b->dsp_mock, byte_val);
            }
        }
        if (m_sci2_run
            && b->dsp_mock.dvs_pending_valid
            && (b->main_sci2.scr & SCI_SCR_RE) != 0u
            && b->main_sci2.tx_count == 0u
            && !b->main_sci2.tx_busy
            && !b->main_sci2.tdr_written
            && b->main_sci2.rx_count == 0u
            && (b->main_sci2.ssr & SCI_SSR_RDRF) == 0u) {
            /* Avoid colliding with MAIN's expected 1-byte poll replies (0xff2d43)
             * or in-flight ACK / 2-byte receive state (0xff202c bits 4..3). */
            uint8_t expect_mode = b->main_mcu.ram[0xff2d43u - FT891_RAM_BASE];
            uint8_t link_flags = b->main_mcu.ram[0xff202cu - FT891_RAM_BASE];
            if (expect_mode == 0u && (link_flags & 0x18u) == 0u) {
                (void)ft891_dsp_try_emit_async(&b->dsp_mock);
            }
        }
        while (ft891_dsp_pop_tx(&b->dsp_mock, &byte_val)) {
            if (m_sci2_run) {
                (void)sci_push_rx(&b->main_sci2, byte_val);
            }
        }
    }
    /* MAIN SCI4 -> Host CAT ring */
    if (m_sci4_run) {
        while (sci_pop_tx(&b->main_sci4, &byte_val)) {
            if (b->cat_out_count < FT891_CAT_FIFO_SIZE) {
                b->cat_out[b->cat_out_tail] = byte_val;
                b->cat_out_tail = (uint16_t)((b->cat_out_tail + 1u) % FT891_CAT_FIFO_SIZE);
                b->cat_out_count++;
            }
        }
    }
    /* MAIN SCI6 <-> Virtual FC-50 external tuner */
    if (m_sci6_run && b->fc50.attached && !b->fc50.announced && (b->main_sci6.scr & SCI_SCR_RE) != 0u) {
        b->fc50.announced = 1u;
        fc50_push_tx(&b->fc50, 0xa1u);
    }
    if (m_sci6_run) {
        while (sci_pop_tx(&b->main_sci6, &byte_val)) {
            fc50_rx_byte(&b->fc50, byte_val);
        }
    }
    while (fc50_pop_tx(&b->fc50, &byte_val)) {
        if (m_sci6_run) {
            (void)sci_push_rx(&b->main_sci6, byte_val);
        }
    }
}

static void latch_mcu_tpu_tick(struct ft891_mcu *m, uint8_t tstr_mask, uint32_t tier_addr,
                               uint32_t s, uint32_t slices, uint8_t *pending)
{
    uint8_t pck;
    uint8_t step;
    if (mcu_mstp_tpu(m) || (m->io[IO_TSTR - FT891_IO_BASE] & tstr_mask) == 0u) {
        *pending = 0u;
        m->tpu_phase = 0u;
        return;
    }
    pck = ft891_mcu_eff_pck(m);
    if (s != 0u && !(pck == 0u && slices >= 2u && s == slices / 2u)) {
        return;
    }
    step = (pck == 0u) ? 8u : (uint8_t)(16u >> pck);
    m->tpu_phase = (uint8_t)(m->tpu_phase + step);
    if (m->tpu_phase >= 8u) {
        m->tpu_phase = (uint8_t)(m->tpu_phase - 8u);
        if ((m->io[tier_addr - FT891_IO_BASE] & 0x01u) != 0u) {
            *pending = 1u;
        } else {
            *pending = 0u;
        }
    }
}

static void latch_1ms_timers(struct ft891_board *b, uint32_t s, uint32_t slices)
{
    /* MAIN TPU0 TGI0A (vector 88) */
    latch_mcu_tpu_tick(&b->main_mcu, 0x01u, IO_TIER_0, s, slices, &b->main_tpu0_pending);

    /* PANEL TPU3 TGI3A (vector 101) */
    latch_mcu_tpu_tick(&b->panel_mcu, 0x08u, IO_TIER_3, s, slices, &b->panel_tpu3_pending);
}

static void service_pending_timers(struct ft891_board *b)
{
    if (b->main_tpu0_pending != 0u) {
        if (mcu_mstp_tpu(&b->main_mcu)
            || (b->main_mcu.io[IO_TSTR - FT891_IO_BASE] & 0x01u) == 0u
            || (b->main_mcu.io[IO_TIER_0 - FT891_IO_BASE] & 0x01u) == 0u) {
            b->main_tpu0_pending = 0u;
        } else {
            uint8_t prio = mcu_irq_prio(&b->main_mcu, IPR_OFF_TPU0, 4u);
            if (h8sx_irq(&b->main_mcu.cpu, VEC_TGI0A, prio)) {
                b->main_tpu0_pending = 0u;
            } else if (b->main_mcu.cpu.status == H8SX_OK) {
                uint32_t i;
                for (i = 0u; i < IRQ_UNMASK_RETRY_STEPS; ++i) {
                    if (h8sx_step(&b->main_mcu.cpu) != H8SX_OK) {
                        break;
                    }
                    if (mcu_mstp_tpu(&b->main_mcu)
                        || (b->main_mcu.io[IO_TSTR - FT891_IO_BASE] & 0x01u) == 0u
                        || (b->main_mcu.io[IO_TIER_0 - FT891_IO_BASE] & 0x01u) == 0u) {
                        b->main_tpu0_pending = 0u;
                        break;
                    }
                    prio = mcu_irq_prio(&b->main_mcu, IPR_OFF_TPU0, 4u);
                    if (h8sx_irq(&b->main_mcu.cpu, VEC_TGI0A, prio)) {
                        b->main_tpu0_pending = 0u;
                        break;
                    }
                }
            }
        }
    }

    if (b->panel_tpu3_pending != 0u) {
        if (mcu_mstp_tpu(&b->panel_mcu)
            || (b->panel_mcu.io[IO_TSTR - FT891_IO_BASE] & 0x08u) == 0u
            || (b->panel_mcu.io[IO_TIER_3 - FT891_IO_BASE] & 0x01u) == 0u) {
            b->panel_tpu3_pending = 0u;
        } else {
            uint8_t prio = mcu_irq_prio(&b->panel_mcu, IPR_OFF_TPU3, 0u);
            if (h8sx_irq(&b->panel_mcu.cpu, VEC_TGI3A, prio)) {
                b->panel_tpu3_pending = 0u;
            } else if (b->panel_mcu.cpu.status == H8SX_OK) {
                uint32_t i;
                for (i = 0u; i < IRQ_UNMASK_RETRY_STEPS; ++i) {
                    if (h8sx_step(&b->panel_mcu.cpu) != H8SX_OK) {
                        break;
                    }
                    if (mcu_mstp_tpu(&b->panel_mcu)
                        || (b->panel_mcu.io[IO_TSTR - FT891_IO_BASE] & 0x08u) == 0u
                        || (b->panel_mcu.io[IO_TIER_3 - FT891_IO_BASE] & 0x01u) == 0u) {
                        b->panel_tpu3_pending = 0u;
                        break;
                    }
                    prio = mcu_irq_prio(&b->panel_mcu, IPR_OFF_TPU3, 0u);
                    if (h8sx_irq(&b->panel_mcu.cpu, VEC_TGI3A, prio)) {
                        b->panel_tpu3_pending = 0u;
                        break;
                    }
                }
            }
        }
    }
}

int ft891_board_step_ms(struct ft891_board *b, uint32_t ms)
{
    uint32_t t;
    uint32_t base_slices = b->slices_per_ms ? b->slices_per_ms : 16u;
    uint32_t m_insns = b->main_insns_per_slice ? b->main_insns_per_slice : FT891_SLICE_INSNS;
    uint32_t p_insns = b->panel_insns_per_slice ? b->panel_insns_per_slice : FT891_SLICE_INSNS;

    for (t = 0; t < ms; ++t) {
        uint32_t slices = base_slices;
        uint32_t split_single = 0u;
        uint32_t s;
        if (slices == 1u
            && (ft891_mcu_eff_pck(&b->main_mcu) == 0u
                || ft891_mcu_eff_pck(&b->panel_mcu) == 0u)) {
            /* Double-rate Pphi (PCK=0) needs two timer windows per millisecond. */
            slices = 2u;
            split_single = 1u;
        }

        for (s = 0; s < slices; ++s) {
            uint32_t m_base = split_single
                                  ? ((s == 0u) ? (m_insns - (m_insns >> 1)) : (m_insns >> 1))
                                  : m_insns;
            uint32_t p_base = split_single
                                  ? ((s == 0u) ? (p_insns - (p_insns >> 1)) : (p_insns >> 1))
                                  : p_insns;
            uint32_t m_slice = mcu_slice_insns(&b->main_mcu, m_base ? m_base : 1u);
            uint32_t p_slice = mcu_slice_insns(&b->panel_mcu, p_base ? p_base : 1u);
            uint32_t m_units = mcu_wdt_units_for_slice(&b->main_mcu, s, slices);
            uint32_t p_units = mcu_wdt_units_for_slice(&b->panel_mcu, s, slices);
            latch_1ms_timers(b, s, slices);
            wdt_begin_slice(&b->main_mcu, m_slice, m_units);
            wdt_begin_slice(&b->panel_mcu, p_slice, p_units);
            service_pending_timers(b);
            if (cpu_faulted(&b->main_mcu.cpu) || cpu_faulted(&b->panel_mcu.cpu)) {
                return -1;
            }
            (void)h8sx_run(&b->main_mcu.cpu, m_slice);
            (void)h8sx_run(&b->panel_mcu.cpu, p_slice);
            if (cpu_faulted(&b->main_mcu.cpu) || cpu_faulted(&b->panel_mcu.cpu)) {
                return -1;
            }
            if (b->dsp != NULL && !b->dsp_in_reset) {
                uint64_t dsp_per_ms = FT891_DSP_CPU_HZ / 1000ULL; /* 368,640 cycles/ms */
                uint64_t dsp_slice = dsp_per_ms / (uint64_t)slices
                                     + ((s < (uint32_t)(dsp_per_ms % (uint64_t)slices)) ? 1ULL : 0ULL);
                int need_sync = (s + 1u == slices)
                                || (b->dsp_sync_slices > 0u)
                                || (!b->dsp->reached_main)
                                || (b->dsp->stop_on_breakpoint != 0u)
                                || (b->dsp_f0_pending > 0u)
                                || (b->dsp->uart_rx.count > 0u)
                                || (b->dsp->uart_tx.count > 0u)
                                || (b->dsp->uart_tx_busy != 0u);
                if (!mcu_mstp_sci2(&b->main_mcu)
                    && (b->main_sci2.tx_count > 0u || b->main_sci2.tx_busy || b->main_sci2.tdr_written)) {
                    need_sync = 1;
                    b->dsp_sync_slices = (uint8_t)((slices > 255u) ? 255u : slices);
                }
                if (!b->dsp->tx_toggle_enabled) {
                    uint8_t tx_active = ((b->main_mcu.ram[0xff2011u - FT891_RAM_BASE] & 0x80u) != 0u
                                         || b->dsp_mock.state.tx_active != 0u) ? 1u : 0u;
                    uint32_t want_gp12 = tx_active ? 0u : (1u << 28);
                    if ((b->dsp->gpio_in01 & (1u << 28)) != want_gp12) {
                        need_sync = 1;
                    }
                }
                {
                    int cw_keyed = (b->cw_dot || b->cw_dash || b->tx_req) ? 1 : 0;
                    uint32_t want_gp09 = (b->dsp_rx_unmuted && !cw_keyed) ? (1u << 9) : 0u;
                    if ((b->dsp->gpio_in01 & (1u << 9)) != want_gp09) {
                        need_sync = 1;
                    }
                }
                b->dsp_target_cycles += dsp_slice;
                if (need_sync && b->dsp->cpu.cycle < b->dsp_target_cycles) {
                    int dsp_st = ft891_dsp_board_step_cycles(
                        b->dsp, b->dsp_target_cycles - b->dsp->cpu.cycle);
                    if (dsp_st != C674X_OK && dsp_st != C674X_IDLE) {
                        return -1;
                    }
                }
                if (b->dsp_sync_slices > 0u) {
                    b->dsp_sync_slices--;
                }
            }

            pump_wires(b);
            {
                /* Advance all active MAIN UARTs first, then rotate IRQ arbitration
                 * across slices so a multi-byte SCI5 PANEL burst (e.g. 184 B
                 * 0x20 frame) cannot starve SCI4 CAT RX past the 10 ms TOT. */
                struct ft891_sci *const main_scis[4] = {
                    &b->main_sci5, &b->main_sci2, &b->main_sci4, &b->main_sci6
                };
                uint32_t k;
                if (!cpu_faulted(&b->main_mcu.cpu)) {
                    for (k = 0u; k < 4u; ++k) {
                        if (!mcu_sci_stopped(&b->main_mcu, main_scis[k])) {
                            sci_advance_hw(main_scis[k]);
                        }
                    }
                    for (k = 0u; k < 4u; ++k) {
                        struct ft891_sci *sci = main_scis[(b->sim_ms + s + k) & 3u];
                        if (!mcu_sci_stopped(&b->main_mcu, sci)
                            && sci_try_irq(&b->main_mcu, sci)) {
                            break;
                        }
                    }
                }
            }
            if (!mcu_mstp_sci4(&b->panel_mcu)) {
                sci_service(&b->panel_mcu, &b->panel_sci4);
            }
            if (cpu_faulted(&b->main_mcu.cpu) || cpu_faulted(&b->panel_mcu.cpu)) {
                return -1;
            }
            int main_fault = wdt_end_slice(&b->main_mcu, s + 1u == slices);
            int panel_fault = wdt_end_slice(&b->panel_mcu, s + 1u == slices);
            if (main_fault || panel_fault) return -1;
        }

        b->sim_ms++;
        fc50_tick_ms(&b->fc50);
        if (b->dsp == NULL) {
            ft891_dsp_tick_ms(&b->dsp_mock);
        }
        atas_tick_ms(b);
    }

    return 0;
}

void ft891_board_set_key(struct ft891_board *b, uint32_t key_id, int pressed)
{
    if (key_id >= FT891_KEY_COUNT) {
        return;
    }
    if (pressed) {
        b->key_mask |= (1u << key_id);
    } else {
        b->key_mask &= ~(1u << key_id);
    }
}

void ft891_board_turn_main_dial(struct ft891_board *b, int32_t delta)
{
    if (mcu_mstp_tpu(&b->panel_mcu)) {
        return;
    }
    b->enc1_count = (uint16_t)(b->enc1_count + (uint16_t)(uint32_t)delta);
}

void ft891_board_turn_multi(struct ft891_board *b, int32_t delta)
{
    if (mcu_mstp_tpu(&b->panel_mcu)) {
        return;
    }
    /* On PANEL 01-01, clockwise MULTI rotation decrements TPU2 TCNT (4 counts/detent);
     * expose positive delta = clockwise / increment / scroll-down. */
    b->enc2_count = (uint16_t)(b->enc2_count - (uint16_t)((uint32_t)delta * 4u));
}

void ft891_board_turn_enc3(struct ft891_board *b, int32_t delta)
{
    b->enc3_count = (uint16_t)(b->enc3_count + (uint16_t)(uint32_t)delta);
}

void ft891_board_set_af_pot(struct ft891_board *b, uint8_t val)
{
    b->panel_adc_an0 = val;
}

void ft891_board_set_ptt(struct ft891_board *b, int mic_ptt, int data_ptt)
{
    b->mic_ptt = mic_ptt ? 1u : 0u;
    b->data_ptt = data_ptt ? 1u : 0u;
}

void ft891_board_set_cw_key(struct ft891_board *b, int dot, int dash, int tx_req)
{
    b->cw_dot = dot ? 1u : 0u;
    b->cw_dash = dash ? 1u : 0u;
    b->tx_req = tx_req ? 1u : 0u;
}

void ft891_board_set_fc50(struct ft891_board *b, int attached, uint32_t wait_ms)
{
    uint8_t prev = b->fc50.attached;
    b->fc50.attached = attached ? 1u : 0u;
    b->fc50.wait_ms = wait_ms;
    if (!b->fc50.attached) {
        b->fc50.rx_len = 0u;
        b->fc50.wait_active = 0u;
        b->fc50.tuning = 0u;
        b->fc50.announced = 0u;
        b->fc50.pending_done_ms = 0u;
        b->fc50.tx_head = 0u;
        b->fc50.tx_tail = 0u;
        b->fc50.tx_count = 0u;
    } else if (!prev) {
        b->fc50.announced = 0u;
    }
    fc50_update_swr(&b->fc50);
}

void ft891_board_set_fc50_load(struct ft891_board *b,
                               uint8_t antenna_swr10,
                               uint8_t matched_swr10,
                               uint32_t tune_ms)
{
    b->fc50.antenna_swr10 = antenna_swr10;
    b->fc50.matched_swr10 = (matched_swr10 >= 10u) ? matched_swr10 : 11u;
    b->fc50.tune_ms = tune_ms;
    fc50_update_swr(&b->fc50);
}

void ft891_board_set_atas(struct ft891_board *b,
                          int attached,
                          int32_t pos_um,
                          uint8_t min_swr10,
                          uint32_t coast_ms,
                          int overcurrent)
{
    uint32_t freq_hz;
    b->atas.attached = attached ? 1u : 0u;
    if (pos_um >= 0) {
        if (pos_um > FT891_ATAS_POS_MAX_UM) {
            pos_um = FT891_ATAS_POS_MAX_UM;
        }
        b->atas.pos_um = pos_um;
    }
    if (min_swr10 >= 10u) {
        b->atas.min_swr10 = (min_swr10 > 99u) ? 99u : min_swr10;
    }
    b->atas.coast_ms = coast_ms;
    b->atas.overcurrent = overcurrent ? 1u : 0u;
    if (!b->atas.attached) {
        b->atas.motor_dir = FT891_ATAS_MOTOR_STOP;
        b->atas.vel_nm_ms = 0;
    }
    freq_hz = board_active_tx_freq_hz(b);
    b->atas.target_um = ft891_atas_resonant_pos_um(freq_hz);
    b->atas.swr10 = ft891_atas_compute_swr10(b->atas.pos_um, freq_hz, b->atas.min_swr10);
}

void ft891_board_set_rf_scope(struct ft891_board *b, int enabled)
{
    b->rf_scope_enabled = enabled ? 1u : 0u;
}

void ft891_board_set_wdt_timeout(struct ft891_board *b,
                                 uint32_t main_timeout_ms,
                                 uint32_t panel_timeout_ms)
{
    b->main_mcu.wdt.timeout_ms = main_timeout_ms;
    b->panel_mcu.wdt.timeout_ms = panel_timeout_ms;
}

void ft891_board_set_meters(struct ft891_board *b,
                            uint8_t smeter_raw,
                            uint8_t vdd_adc,
                            uint8_t fwd_power_adc,
                            uint8_t rev_power_adc,
                            uint8_t alc_adc,
                            uint8_t id_adc,
                            uint8_t tx_comp_raw)
{
    b->dsp_mock.state.smeter_raw = smeter_strength_to_dsp_raw(smeter_raw);
    b->dsp_mock.state.tx_comp_raw = tx_comp_raw;
    if (b->dsp != NULL) {
        b->dsp->mock_adc_sample = (uint32_t)smeter_raw << 2;
    }
    b->adc_fm_smeter = smeter_raw;
    b->adc_vdd = vdd_adc;
    b->adc_fwd_power = fwd_power_adc;
    b->adc_rev_power = rev_power_adc;
    b->adc_alc = alc_adc;
    b->adc_id_current = id_adc;
}

void ft891_board_set_dvs_playback(struct ft891_board *b,
                                  uint32_t duration_ms,
                                  uint8_t empty_mask)
{
    ft891_dsp_set_dvs_playback(&b->dsp_mock, duration_ms, empty_mask);
}

void ft891_board_set_dvs_channel(struct ft891_board *b,
                                 uint8_t ch,
                                 uint32_t duration_ms,
                                 int empty)
{
    ft891_dsp_set_dvs_channel(&b->dsp_mock, ch, duration_ms, empty);
}

size_t ft891_board_cat_write(struct ft891_board *b, const uint8_t *data, size_t len)
{
    size_t i;
    if (data == NULL) {
        return 0u;
    }
    if (mcu_mstp_sci4(&b->main_mcu)) {
        return len;
    }
    for (i = 0; i < len; ++i) {
        if (!sci_push_rx(&b->main_sci4, data[i])) {
            break;
        }
    }
    return i;
}

size_t ft891_board_cat_read(struct ft891_board *b, uint8_t *out, size_t max_len)
{
    size_t n = 0;
    if (out == NULL) {
        return 0u;
    }
    while (n < max_len && b->cat_out_count > 0u) {
        out[n++] = b->cat_out[b->cat_out_head];
        b->cat_out_head = (uint16_t)((b->cat_out_head + 1u) % FT891_CAT_FIFO_SIZE);
        b->cat_out_count--;
    }
    return n;
}

const uint8_t *ft891_board_lcd_framebuffer(const struct ft891_board *b)
{
    return &b->panel_mcu.ram[FT891_LCD_FB_ADDR - FT891_RAM_BASE];
}

uint8_t ft891_board_panel_leds(const struct ft891_board *b)
{
    return b->panel_mcu.io[IO_PANEL_LEDS - FT891_IO_BASE];
}

uint16_t ft891_board_sidetone_hz(const struct ft891_board *b)
{
    const struct ft891_mcu *m = &b->main_mcu;
    uint16_t step;
    uint8_t pck;
    uint32_t sample_hz;
    if (mcu_mstp_tpu(m)) {
        return 0u;
    }
    if ((m->io[IO_TSTR - FT891_IO_BASE] & 0x08u) == 0u) {
        return 0u;
    }
    if ((m->io[IO_TIER_3 - FT891_IO_BASE] & 0x01u) == 0u) {
        return 0u;
    }
    if (m->ram[0xff2471u - FT891_RAM_BASE] == 2u) { /* sidetone_env_state == decay/stopped */
        return 0u;
    }
    step = (uint16_t)(((uint16_t)m->ram[0xff2462u - FT891_RAM_BASE] << 8) | m->ram[0xff2463u - FT891_RAM_BASE]);
    if (step == 0u) {
        return 0u;
    }
    pck = ft891_mcu_eff_pck(m);
    sample_hz = (pck == 0u) ? (10840u << 1) : (10840u >> (pck - 1u));
    return (uint16_t)(((uint32_t)step * sample_hz + 32768u) >> 16);
}

uint8_t ft891_board_read_main_ram(const struct ft891_board *b, uint32_t addr)
{
    if (addr < FT891_RAM_BASE || addr >= FT891_RAM_BASE + FT891_RAM_SIZE) {
        return 0u;
    }
    return b->main_mcu.ram[addr - FT891_RAM_BASE];
}

uint8_t ft891_board_read_panel_ram(const struct ft891_board *b, uint32_t addr)
{
    if (addr < FT891_RAM_BASE || addr >= FT891_RAM_BASE + FT891_RAM_SIZE) {
        return 0u;
    }
    return b->panel_mcu.ram[addr - FT891_RAM_BASE];
}

uint8_t ft891_board_read_dsp_l2(const struct ft891_board *b, uint32_t addr)
{
    if (b == NULL || b->dsp == NULL) {
        return 0u;
    }
    return ft891_dsp_board_read_l2(b->dsp, addr);
}
