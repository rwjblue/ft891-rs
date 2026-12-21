/*
 * Virtual 32 KiB SPI FRAM (Mode 3) for MAIN 01-10 Port F bit-bang driver.
 * Clean-room freestanding MIT C99 implementation.
 */
#include "fram.h"

#define FRAM_CMD_WRSR  0x01u
#define FRAM_CMD_WRITE 0x02u
#define FRAM_CMD_READ  0x03u
#define FRAM_CMD_WRDI  0x04u
#define FRAM_CMD_RDSR  0x05u
#define FRAM_CMD_WREN  0x06u

#define FRAM_SR_WEL    0x02u

#if !defined(__wasm__)
static void fram_emit(struct ft891_fram *f,
                      uint8_t kind,
                      uint16_t fram_addr,
                      uint8_t value,
                      uint8_t old_value,
                      uint8_t flags)
{
    struct ft891_fram_event ev;
    if (f->observer == NULL || f->observer->on_event == NULL) {
        return;
    }
    if (f->obs_tx_ambiguous) {
        flags |= FT891_FRAM_FLAG_AMBIGUOUS;
    }
    if (f->obs_init_irq_depth > 0u || f->obs_irq_depth > 0u) {
        flags |= FT891_FRAM_FLAG_IN_IRQ;
    }
    ev.tx_id = f->obs_tx_id;
    ev.initiator_pc = f->obs_init_pc;
    ev.pc = f->obs_pc;
    ev.insn = f->obs_insn;
    ev.fg_insn = f->obs_fg_insn;
    ev.fram_addr = fram_addr;
    ev.irq_depth = f->obs_irq_depth;
    ev.kind = kind;
    ev.value = value;
    ev.old_value = old_value;
    ev.flags = flags;
    f->observer->on_event(f->observer->ctx, &ev);
}

static void fram_check_incomplete_on_end(struct ft891_fram *f, int forced_reset)
{
    int partial = 0;
    if (!f->obs_tx_active) {
        return;
    }
    if (forced_reset || f->bit_cnt != 0u) {
        partial = 1;
    } else if (f->state == FT891_FRAM_ADDR_HI || f->state == FT891_FRAM_ADDR_LO
               || f->state == FT891_FRAM_WRSR_DATA) {
        partial = 1;
    } else if ((f->state == FT891_FRAM_READ_DATA || f->state == FT891_FRAM_WRITE_DATA
                || f->state == FT891_FRAM_RDSR_DATA)
               && !f->obs_tx_data_seen) {
        partial = 1;
    } else if (f->state == FT891_FRAM_CMD && f->obs_tx_cmd == 0u) {
        partial = 1;
    }
    if (partial || f->obs_tx_ambiguous) {
        uint8_t flags = (partial ? FT891_FRAM_FLAG_PARTIAL : 0u);
        fram_emit(f, FT891_FRAM_EV_INCOMPLETE, f->addr & 0x7fffu,
                  f->obs_tx_cmd, f->bit_cnt, flags);
    }
    f->obs_tx_active = 0u;
    f->obs_tx_cmd = 0u;
    f->obs_tx_data_seen = 0u;
    f->obs_tx_ambiguous = 0u;
}
#endif

void ft891_fram_reset_bus(struct ft891_fram *f)
{
#if !defined(__wasm__)
    fram_check_incomplete_on_end(f, 1);
#endif
    f->status_reg &= (uint8_t)~FRAM_SR_WEL;
    f->state = FT891_FRAM_IDLE;
    f->prev_cs = 1u;
    f->prev_sck = 1u;
    f->miso = 1u;
    f->shift_in = 0u;
    f->shift_out = 0u;
    f->bit_cnt = 0u;
    f->addr = 0u;
}

void ft891_fram_init(struct ft891_fram *f)
{
    size_t i;
    for (i = 0; i < FT891_FRAM_SIZE; ++i) {
        f->data[i] = 0xffu;
    }
    f->status_reg = 0x0cu; /* BP1=1, BP0=1, WEL=0 */
    f->read_count = 0u;
    f->write_count = 0u;
#if !defined(__wasm__)
    f->obs_tx_id = 0u;
    f->obs_init_pc = 0u;
    f->obs_pc = 0u;
    f->obs_insn = 0u;
    f->obs_fg_insn = 0u;
    f->obs_init_irq_depth = 0u;
    f->obs_irq_depth = 0u;
    f->obs_tx_active = 0u;
    f->obs_tx_cmd = 0u;
    f->obs_tx_data_seen = 0u;
    f->obs_tx_ambiguous = 0u;
    f->observer = NULL;
#endif
    ft891_fram_reset_bus(f);
}

static int fram_range_is_erased(const struct ft891_fram *f, uint16_t addr, size_t len)
{
    size_t i;
    for (i = 0; i < len; ++i) {
        if (f->data[addr + i] != 0xffu) {
            return 0;
        }
    }
    return 1;
}

void ft891_fram_seed_power_on(struct ft891_fram *f)
{
    static const uint8_t default_rx_smeter_curve[11] = {
        254u, 229u, 204u, 179u, 154u, 129u, 104u, 79u, 54u, 29u, 4u
    };
    static const uint8_t default_fm_smeter_curve[3] = { 0x08u, 0x80u, 0xf8u };
    static const uint8_t default_fm_smeter_out[3]   = { 0x00u, 0x80u, 0xffu };
    size_t i;

    f->data[FT891_FRAM_ADDR_POWER_STATE] = FT891_FRAM_POWER_ON_MAGIC;
    if (f->data[FT891_FRAM_ADDR_ALIGN_SIG_HI] == 0xffu &&
        f->data[FT891_FRAM_ADDR_ALIGN_SIG_LO] == 0xffu) {
        f->data[FT891_FRAM_ADDR_ALIGN_SIG_HI] = FT891_FRAM_ALIGN_SIG_HI;
        f->data[FT891_FRAM_ADDR_ALIGN_SIG_LO] = FT891_FRAM_ALIGN_SIG_LO;
    }
    if (f->data[FT891_FRAM_ADDR_CAL_TX_READY] == 0xffu) {
        f->data[FT891_FRAM_ADDR_CAL_TX_READY] = 0x00u;
    }
    if (fram_range_is_erased(f, FT891_FRAM_ADDR_CAL_RX_SMETER, sizeof(default_rx_smeter_curve))) {
        for (i = 0; i < sizeof(default_rx_smeter_curve); ++i) {
            f->data[FT891_FRAM_ADDR_CAL_RX_SMETER + i] = default_rx_smeter_curve[i];
        }
    }
    if (fram_range_is_erased(f, FT891_FRAM_ADDR_CAL_FM_SMETER, sizeof(default_fm_smeter_curve))) {
        for (i = 0; i < sizeof(default_fm_smeter_curve); ++i) {
            f->data[FT891_FRAM_ADDR_CAL_FM_SMETER + i] = default_fm_smeter_curve[i];
        }
    }
    if (fram_range_is_erased(f, FT891_FRAM_ADDR_CAL_FM_SMETER_OUT, sizeof(default_fm_smeter_out))) {
        for (i = 0; i < sizeof(default_fm_smeter_out); ++i) {
            f->data[FT891_FRAM_ADDR_CAL_FM_SMETER_OUT + i] = default_fm_smeter_out[i];
        }
    }
}

void ft891_fram_load(struct ft891_fram *f, const uint8_t *buf, size_t len)
{
    size_t i;
    size_t n = (len < FT891_FRAM_SIZE) ? len : FT891_FRAM_SIZE;
    if (buf == NULL) {
        n = 0u;
    }
    for (i = 0; i < n; ++i) {
        f->data[i] = buf[i];
    }
    ft891_fram_reset_bus(f);
}

void ft891_fram_save(const struct ft891_fram *f, uint8_t *buf, size_t len)
{
    size_t i;
    size_t n = (len < FT891_FRAM_SIZE) ? len : FT891_FRAM_SIZE;
    if (buf == NULL) {
        return;
    }
    for (i = 0; i < n; ++i) {
        buf[i] = f->data[i];
    }
}

static void handle_rx_byte(struct ft891_fram *f, uint8_t b, uint8_t wp)
{
    switch (f->state) {
    case FT891_FRAM_CMD:
#if !defined(__wasm__)
        f->obs_tx_cmd = b;
        f->obs_tx_data_seen = 0u;
#endif
        switch (b) {
        case FRAM_CMD_WREN:
            f->status_reg |= FRAM_SR_WEL;
            /* Stay in CMD so back-to-back WREN + WRSR without /CS toggle works. */
            f->state = FT891_FRAM_CMD;
#if !defined(__wasm__)
            fram_emit(f, FT891_FRAM_EV_WREN, 0u, f->status_reg, 0u,
                      (uint8_t)(FT891_FRAM_FLAG_COMMITTED
                                | (wp ? FT891_FRAM_FLAG_WP_HIGH : 0u)
                                | FT891_FRAM_FLAG_WEL_SET));
#endif
            break;
        case FRAM_CMD_WRDI:
            f->status_reg &= (uint8_t)~FRAM_SR_WEL;
            f->state = FT891_FRAM_CMD;
#if !defined(__wasm__)
            fram_emit(f, FT891_FRAM_EV_WRDI, 0u, f->status_reg, 0u,
                      (uint8_t)(FT891_FRAM_FLAG_COMMITTED
                                | (wp ? FT891_FRAM_FLAG_WP_HIGH : 0u)));
#endif
            break;
        case FRAM_CMD_RDSR:
            f->state = FT891_FRAM_RDSR_DATA;
            f->shift_out = f->status_reg;
            break;
        case FRAM_CMD_WRSR:
            f->state = FT891_FRAM_WRSR_DATA;
            break;
        case FRAM_CMD_READ:
            f->state = FT891_FRAM_ADDR_HI;
            f->addr = 0u;
            /* Use bit 15 of addr temporarily as write=0 / read=1 marker. */
            f->addr = 0x8000u;
            break;
        case FRAM_CMD_WRITE:
            f->state = FT891_FRAM_ADDR_HI;
            f->addr = 0u;
            break;
        default:
            f->state = FT891_FRAM_IDLE;
#if !defined(__wasm__)
            fram_emit(f, FT891_FRAM_EV_UNKNOWN_CMD, 0u, b, 0u, FT891_FRAM_FLAG_PARTIAL);
#endif
            break;
        }
        break;

    case FT891_FRAM_ADDR_HI:
        f->addr = (uint16_t)((f->addr & 0x8000u) | ((uint16_t)(b & 0x7fu) << 8));
        f->state = FT891_FRAM_ADDR_LO;
        break;

    case FT891_FRAM_ADDR_LO: {
        uint8_t is_read = (f->addr & 0x8000u) ? 1u : 0u;
        f->addr = (uint16_t)((f->addr & 0x7f00u) | b);
        if (is_read) {
            f->state = FT891_FRAM_READ_DATA;
            f->shift_out = f->data[f->addr];
        } else {
            f->state = FT891_FRAM_WRITE_DATA;
        }
        break;
    }

    case FT891_FRAM_WRITE_DATA: {
        /* BP protects none, top quarter, top half, or the whole array.
         * Recheck on every byte, including sequential writes across a boundary. */
        static const uint16_t limit[] = {0x8000u, 0x6000u, 0x4000u, 0u};
        uint16_t cur_addr = f->addr;
#if !defined(__wasm__)
        uint8_t old_val = f->data[cur_addr];
#endif
        uint16_t bp_lim = limit[(f->status_reg >> 2) & 3u];
        int wel_set = (f->status_reg & FRAM_SR_WEL) != 0u;
        int bp_ok = cur_addr < bp_lim;
        int committed = (wp && wel_set && bp_ok) ? 1 : 0;
        if (committed) {
            f->data[cur_addr] = b;
            f->write_count++;
        }
#if !defined(__wasm__)
        f->obs_tx_data_seen = 1u;
        fram_emit(f, FT891_FRAM_EV_WRITE, cur_addr, b, old_val,
                  (uint8_t)((committed ? FT891_FRAM_FLAG_COMMITTED : 0u)
                            | (wp ? FT891_FRAM_FLAG_WP_HIGH : 0u)
                            | (wel_set ? FT891_FRAM_FLAG_WEL_SET : 0u)
                            | (!bp_ok ? FT891_FRAM_FLAG_BP_BLOCKED : 0u)));
#endif
        f->addr = (uint16_t)((cur_addr + 1u) & (FT891_FRAM_SIZE - 1u));
        break;
    }
    case FT891_FRAM_WRSR_DATA: {
        /* MAIN combines WREN + unlock, then relocks after WRITE has
         * consumed WEL. Allow that lock-all operation, never an unlock. */
        uint8_t old_sr = f->status_reg;
        int wel_set = (old_sr & FRAM_SR_WEL) != 0u;
        int committed = (wp && (wel_set || b == 0x0eu)) ? 1 : 0;
        if (committed) {
            f->status_reg = (uint8_t)((b & 0x0cu) | (old_sr & FRAM_SR_WEL));
        }
#if !defined(__wasm__)
        f->obs_tx_data_seen = 1u;
        fram_emit(f, FT891_FRAM_EV_WRSR, 0u, b, old_sr,
                  (uint8_t)((committed ? FT891_FRAM_FLAG_COMMITTED : 0u)
                            | (wp ? FT891_FRAM_FLAG_WP_HIGH : 0u)
                            | (wel_set ? FT891_FRAM_FLAG_WEL_SET : 0u)));
#endif
        f->state = FT891_FRAM_CMD;
        break;
    }

    case FT891_FRAM_READ_DATA: {
        uint16_t cur_addr = f->addr;
#if !defined(__wasm__)
        uint8_t val = f->data[cur_addr];
#endif
        f->read_count++;
#if !defined(__wasm__)
        f->obs_tx_data_seen = 1u;
        fram_emit(f, FT891_FRAM_EV_READ, cur_addr, val, val,
                  (uint8_t)(FT891_FRAM_FLAG_COMMITTED
                            | (wp ? FT891_FRAM_FLAG_WP_HIGH : 0u)
                            | ((f->status_reg & FRAM_SR_WEL) ? FT891_FRAM_FLAG_WEL_SET : 0u)));
#endif
        f->addr = (uint16_t)((cur_addr + 1u) & (FT891_FRAM_SIZE - 1u));
        f->shift_out = f->data[f->addr];
        break;
    }

    case FT891_FRAM_RDSR_DATA:
#if !defined(__wasm__)
        f->obs_tx_data_seen = 1u;
        fram_emit(f, FT891_FRAM_EV_RDSR, 0u, f->status_reg, f->status_reg,
                  (uint8_t)(FT891_FRAM_FLAG_COMMITTED
                            | (wp ? FT891_FRAM_FLAG_WP_HIGH : 0u)
                            | ((f->status_reg & FRAM_SR_WEL) ? FT891_FRAM_FLAG_WEL_SET : 0u)));
#endif
        f->shift_out = f->status_reg;
        break;

    default:
        break;
    }
}

uint8_t ft891_fram_update_pins(struct ft891_fram *f,
                               uint8_t cs, uint8_t sck,
                               uint8_t mosi, uint8_t wp)
{
    cs = cs ? 1u : 0u;
    sck = sck ? 1u : 0u;
    mosi = mosi ? 1u : 0u;
    wp = wp ? 1u : 0u;

    /* Chip select rising or high: end transaction. */
    if (cs != 0u) {
#if !defined(__wasm__)
        if (f->prev_cs == 0u) {
            fram_check_incomplete_on_end(f, 0);
        }
#endif
        if (f->state == FT891_FRAM_WRITE_DATA) {
            f->status_reg &= (uint8_t)~FRAM_SR_WEL;
        }
        f->state = FT891_FRAM_IDLE;
        f->bit_cnt = 0u;
        f->shift_in = 0u;
        f->miso = 1u;
        f->prev_cs = 1u;
        f->prev_sck = sck;
        return f->miso;
    }

    /* Chip select falling edge: begin command phase. */
    if (f->prev_cs != 0u && cs == 0u) {
        f->state = FT891_FRAM_CMD;
        f->bit_cnt = 0u;
        f->shift_in = 0u;
#if !defined(__wasm__)
        f->obs_tx_id++;
        f->obs_init_pc = f->obs_pc;
        f->obs_init_irq_depth = f->obs_irq_depth;
        f->obs_tx_active = 1u;
        f->obs_tx_cmd = 0u;
        f->obs_tx_data_seen = 0u;
        f->obs_tx_ambiguous = 0u;
#endif
    }

    /* Mode 3 (CPOL=1, CPHA=1):
     * - Falling SCK edge (1 -> 0): drive next MISO bit so master can read it
     *   while SCK is low (matches MAIN fram_spi_read_byte).
     * - Rising SCK edge (0 -> 1): sample MOSI bit and advance byte machine.
     */
    if (f->prev_sck != 0u && sck == 0u) {
        if (f->state == FT891_FRAM_READ_DATA || f->state == FT891_FRAM_RDSR_DATA) {
            f->miso = (f->shift_out & 0x80u) ? 1u : 0u;
            f->shift_out = (uint8_t)(f->shift_out << 1);
        } else {
            f->miso = 1u;
        }
    } else if (f->prev_sck == 0u && sck != 0u) {
#if !defined(__wasm__)
        if (f->obs_tx_active && f->obs_irq_depth != f->obs_init_irq_depth) {
            f->obs_tx_ambiguous = 1u;
        }
#endif
        f->shift_in = (uint8_t)((f->shift_in << 1) | mosi);
        f->bit_cnt++;
        if (f->bit_cnt == 8u) {
            uint8_t byte_val = f->shift_in;
            f->bit_cnt = 0u;
            f->shift_in = 0u;
            handle_rx_byte(f, byte_val, wp);
        }
    }

    f->prev_cs = cs;
    f->prev_sck = sck;
    return f->miso;
}
