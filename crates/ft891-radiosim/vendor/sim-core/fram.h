/*
 * Virtual 32 KiB SPI FRAM (Mode 3, bit-banged on MAIN Port F) for the FT-891
 * virtual radio simulator.
 *
 * Clean-room MIT freestanding C99 implementation (no libc runtime dependencies;
 * compiles natively and to WebAssembly).
 */
#ifndef FT891_SIM_FRAM_H
#define FT891_SIM_FRAM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FT891_FRAM_SIZE 32768u

/* MAIN Port F pin bit assignments (io_pfdr = 0xffff5e, io_portf = 0xffff4e) */
#define FT891_FRAM_PIN_CS   0x01u /* PF0: active-low chip select */
#define FT891_FRAM_PIN_MOSI 0x02u /* PF1: master out, slave in */
#define FT891_FRAM_PIN_WP   0x04u /* PF2: active-low write protect */
#define FT891_FRAM_PIN_SCK  0x08u /* PF3: SPI clock (idle high, Mode 3) */
#define FT891_FRAM_PIN_MISO 0x10u /* PF4: master in, slave out */

/* Factory alignment validity signature checked by MAIN fram_verify_boot_sig (0x00249a). */
#define FT891_FRAM_ADDR_ALIGN_SIG_HI 0x0002u
#define FT891_FRAM_ADDR_ALIGN_SIG_LO 0x0003u
#define FT891_FRAM_ALIGN_SIG_HI      0xa5u
#define FT891_FRAM_ALIGN_SIG_LO      0x5au
/* Well-known power-state marker checked by MAIN boot_power_state_check (0x000928). */
#define FT891_FRAM_ADDR_POWER_STATE  0x0008u
#define FT891_FRAM_POWER_ON_MAGIC    0xa5u
/* Alignment flag loaded into cal_tx_led_and_misc (0xff8ba5); 0xff inhibits TX carrier/meters. */
#define FT891_FRAM_ADDR_CAL_TX_READY    0x000du
/* FM S-meter output breakpoints loaded into cal_fm_smeter_s1/s9/full (0xff8bc3..0xff8bc5). */
#define FT891_FRAM_ADDR_CAL_FM_SMETER_OUT 0x002bu
/* 11-byte descending RX S-meter curve loaded into 0xff8c84..0xff8c8e (floor + 10 points). */
#define FT891_FRAM_ADDR_CAL_RX_SMETER   0x00ecu
/* 3-byte ascending FM S-meter curve loaded into cal_fm_smeter_curve (0xff8c8f..0xff8c91). */
#define FT891_FRAM_ADDR_CAL_FM_SMETER   0x00f7u

enum ft891_fram_state {
    FT891_FRAM_IDLE = 0,
    FT891_FRAM_CMD,
    FT891_FRAM_ADDR_HI,
    FT891_FRAM_ADDR_LO,
    FT891_FRAM_READ_DATA,
    FT891_FRAM_WRITE_DATA,
    FT891_FRAM_RDSR_DATA,
    FT891_FRAM_WRSR_DATA
};

#if !defined(__wasm__)

enum ft891_fram_event_kind {
    FT891_FRAM_EV_WREN = 1,
    FT891_FRAM_EV_WRDI = 2,
    FT891_FRAM_EV_RDSR = 3,
    FT891_FRAM_EV_WRSR = 4,
    FT891_FRAM_EV_READ = 5,
    FT891_FRAM_EV_WRITE = 6,
    FT891_FRAM_EV_UNKNOWN_CMD = 7,
    FT891_FRAM_EV_INCOMPLETE = 8
};

#define FT891_FRAM_FLAG_COMMITTED  0x01u
#define FT891_FRAM_FLAG_WP_HIGH    0x02u
#define FT891_FRAM_FLAG_WEL_SET    0x04u
#define FT891_FRAM_FLAG_BP_BLOCKED 0x08u
#define FT891_FRAM_FLAG_PARTIAL    0x10u
#define FT891_FRAM_FLAG_AMBIGUOUS  0x20u
#define FT891_FRAM_FLAG_IN_IRQ     0x40u

struct ft891_fram_event {
    uint32_t tx_id;
    uint32_t initiator_pc;
    uint32_t pc;
    uint64_t insn;
    uint64_t fg_insn;
    uint16_t fram_addr;
    uint16_t irq_depth;
    uint8_t kind;
    uint8_t value;
    uint8_t old_value;
    uint8_t flags;
};

struct ft891_fram_observer {
    void (*on_event)(void *ctx, const struct ft891_fram_event *ev);
    void *ctx;
};

#endif /* !defined(__wasm__) */

struct ft891_fram {
    uint8_t data[FT891_FRAM_SIZE];
    uint8_t status_reg; /* bit 1 = WEL, bits 3..2 = BP1..BP0 */
    uint8_t state;
    uint8_t prev_cs;
    uint8_t prev_sck;
    uint8_t miso;
    uint8_t shift_in;
    uint8_t shift_out;
    uint8_t bit_cnt;
    uint16_t addr;
    uint32_t read_count;
    uint32_t write_count;
#if !defined(__wasm__)
    uint32_t obs_tx_id;
    uint32_t obs_init_pc;
    uint32_t obs_pc;
    uint64_t obs_insn;
    uint64_t obs_fg_insn;
    uint16_t obs_init_irq_depth;
    uint16_t obs_irq_depth;
    uint8_t obs_tx_active;
    uint8_t obs_tx_cmd;
    uint8_t obs_tx_data_seen;
    uint8_t obs_tx_ambiguous;
    struct ft891_fram_observer *observer;
#endif
};

/* Initialize to erased 0xff state and idle SPI lines. */
void ft891_fram_init(struct ft891_fram *f);

/* Reset only the SPI bus state machine, preserving FRAM array contents. */
void ft891_fram_reset_bus(struct ft891_fram *f);

/*
 * Seed the power-on marker at 0x0008 = 0xa5 so MAIN boots straight to power-on,
 * and seed erased (0xff) factory alignment markers (0x0002..0x0003 = 0xa5 0x5a,
 * 0x000d = 0x00) so a fresh virtual radio boots without ADJ Err or TX inhibit.
 */
void ft891_fram_seed_power_on(struct ft891_fram *f);

/* Copy external buffer into/out of FRAM storage (clamped to FT891_FRAM_SIZE). */
void ft891_fram_load(struct ft891_fram *f, const uint8_t *buf, size_t len);
void ft891_fram_save(const struct ft891_fram *f, uint8_t *buf, size_t len);

/*
 * Update SPI pins from MAIN io_pfdr (cs/sck/mosi/wp are 0 or 1).
 * Returns current MISO logic level (0 or 1).
 */
uint8_t ft891_fram_update_pins(struct ft891_fram *f,
                               uint8_t cs, uint8_t sck,
                               uint8_t mosi, uint8_t wp);

#ifdef __cplusplus
}
#endif

#endif /* FT891_SIM_FRAM_H */
