/* Clean-room MIT C99 TMS320C6746 / FT-891 DSP peripheral board emulator.
 *
 * Ports the exact peripheral, DMA, interrupt, power-down (PDCCMD), dynamic SPI1,
 * UART0, Timer64P2, GPIO, ePWM1, McASP0+EDMA3CC 3 kHz audio, and EMIFA CS2
 * write-guard semantics from tests/ghidra/C674xSysEmu.java.
 *
 * Zero OS/libc runtime dependencies (freestanding C99).
 */
#ifndef FT891SIM_DSP_BOARD_H
#define FT891SIM_DSP_BOARD_H

#include <stddef.h>
#include <stdint.h>

#include "c674x.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Architectural memory map (TMS320C6746 / FT-891 DSP 02-05) */
#define FT891_DSP_L2_BASE        0x11800000u
#define FT891_DSP_L2_SIZE        (256u * 1024u)
#define FT891_DSP_L2_END         (FT891_DSP_L2_BASE + FT891_DSP_L2_SIZE)

#define FT891_DSP_INTC_BASE      0x01800000u
#define FT891_DSP_PDCCMD_ADDR    0x01810000u
#define FT891_DSP_EDMA_BASE      0x01c00000u
#define FT891_DSP_PSC0_BASE      0x01c10000u
#define FT891_DSP_PLLC0_BASE     0x01c11000u
#define FT891_DSP_SYSCFG0_BASE   0x01c14000u
#define FT891_DSP_UART0_BASE     0x01c42000u
#define FT891_DSP_MCASP0_BASE    0x01d00000u
#define FT891_DSP_GPIO_BASE      0x01e26000u
#define FT891_DSP_PSC1_BASE      0x01e27000u
#define FT891_DSP_EPWM1_BASE     0x01f02000u
#define FT891_DSP_TIMER2_BASE    0x01f0c000u
#define FT891_DSP_SPI1_BASE      0x01f0e000u
#define FT891_DSP_EMIFA_CS2_BASE 0x60000000u
#define FT891_DSP_EMIFA_SBL_END  0x60180000u
#define FT891_DSP_EMIFA_CS2_END  0x60400000u
#define FT891_DSP_DVS_NOR_SIZE   (FT891_DSP_EMIFA_CS2_END - FT891_DSP_EMIFA_SBL_END)
#define FT891_DSP_CFI_SECTOR_SIZE 0x10000u
#define FT891_DSP_CFI_WBUF_PAGE_SIZE 32u /* MX29GL640E 16-word (32-byte) write-buffer page */
#define FT891_DSP_CFI_WBUF_MAX   16u     /* MX29GL640E 16-halfword write-buffer limit */
#define FT891_DSP_EMIFA_NOR_END  0x68000000u
#define FT891_DSP_EMIFA_CFG_END  0x68008000u
#define FT891_DSP_EMIFA_GUARD_END 0x69000000u

#define FT891_DSP_CPU_HZ         UINT64_C(368640000)
#define FT891_DSP_SYSCLK2_HZ     (FT891_DSP_CPU_HZ / UINT64_C(2))
#define FT891_DSP_AUDIO_PERIOD   UINT64_C(122880) /* 3 kHz @ 368.64 MHz */
#define FT891_DSP_AUDIO_SAMPLE_RATE 96000u /* 32 stereo frames per 3 kHz INT5 */
#define FT891_DSP_INT5_BUDGET_CYCLES    FT891_DSP_AUDIO_PERIOD
#define FT891_DSP_FRAME4MS_INT5_TICKS   12u
#define FT891_DSP_FRAME4MS_BUDGET_CYCLES (UINT64_C(12) * FT891_DSP_AUDIO_PERIOD) /* 1,474,560 cycles */

/* Public FT-891 DSP 02-05 RAM & DVS guard addresses (data/map/DSP-02-05/) */
#define FT891_DSP_ADDR_TX_ACTIVE         0x11825c86u
#define FT891_DSP_ADDR_AUDIO_FRAME_READY 0x11825c9cu
#define FT891_DSP_ADDR_MAIN              0x11815000u
#define FT891_DSP_ADDR_ENTRY             0x11816f00u
#define FT891_DSP_ADDR_DVS_STATE_LO      0x11833300u
#define FT891_DSP_ADDR_DVS_STATE_HI      0x11833328u
#define FT891_DSP_ADDR_DVS_INIT_LO       0x1180af44u
#define FT891_DSP_ADDR_DVS_INIT_HI       0x1180afc0u
#define FT891_DSP_ADDR_DVS_FLASH_ERASE   0x1180ac34u
#define FT891_DSP_ADDR_DVS_RECORD_APPEND 0x1180ab28u
#define FT891_DSP_ADDR_DVS_RECORD_FLUSH  0x1180aa78u

#define FT891_DSP_UART_FIFO_CAP  16u
#define FT891_DSP_UART_MAX_CMDS  16u
#define FT891_DSP_UART_CMD_BYTES 16u
#define FT891_DSP_TIMED_CMD_MAX  64u
#define FT891_DSP_DVS_STORE_CAP  256u
#define FT891_DSP_MAX_GUARD_PCS  C674X_MAX_GUARD_PCS

enum ft891_dsp_guard_trip {
    FT891_DSP_GUARD_NONE = 0,
    FT891_DSP_GUARD_EMIFA_SBL = 1,
    FT891_DSP_GUARD_EMIFA_NOR = 2,
    FT891_DSP_GUARD_DVS_WRITER_PC = 3,
    FT891_DSP_GUARD_DVS_STATE_WRITE = 4
};

enum ft891_dsp_cfi_state {
    FT891_DSP_CFI_IDLE = 0,
    FT891_DSP_CFI_UNLOCK1 = 1,
    FT891_DSP_CFI_UNLOCK2 = 2,
    FT891_DSP_CFI_ERASE_SETUP = 3,
    FT891_DSP_CFI_ERASE_UNLOCK1 = 4,
    FT891_DSP_CFI_ERASE_UNLOCK2 = 5,
    FT891_DSP_CFI_WBUF_COUNT = 6,
    FT891_DSP_CFI_WBUF_DATA = 7,
    FT891_DSP_CFI_WBUF_CONFIRM = 8
};

/* Freestanding audio injection / capture callbacks (96 kHz stereo 24-bit PCM in 32-bit slots:
 * slot0 = RX 3rd-IF in / RX AF out, slot1 = TX mic in / TX IF out). */
typedef void (*ft891_dsp_audio_rx_cb)(void *ctx, int32_t *slot0, int32_t *slot1);
typedef void (*ft891_dsp_audio_tx_cb)(void *ctx, int32_t slot0, int32_t slot1);

struct ft891_dsp_timed_cmd {
    uint64_t trigger_cycle;
    uint8_t bytes[FT891_DSP_UART_CMD_BYTES];
    uint8_t len;
    uint8_t injected;
};

struct ft891_dsp_profile {
    /* Per-INT5 ISR cycles (entry -> B.S2 IRP landing) vs. 122,880 cycle budget */
    uint64_t int5_count;
    uint64_t int5_cycles_min;
    uint64_t int5_cycles_max;
    uint64_t int5_cycles_sum;
    uint64_t int5_overruns;

    /* Per-4 ms AF-frame (12 INT5 DMA ticks) active cycles vs. 1,474,560 cycle budget */
    uint64_t frame4ms_count;
    uint64_t frame4ms_active_min;
    uint64_t frame4ms_active_max;
    uint64_t frame4ms_active_sum;
    uint64_t frame4ms_overruns;

    /* Hardware load-pin tracking: GP1[0] (gpio_out01 bit 16) and GP1[1] (bit 17) */
    uint64_t gp1_0_high_cycles;
    uint64_t gp1_1_high_cycles;
    uint64_t gp1_0_pulse_count;
    uint64_t gp1_0_cycles_min;
    uint64_t gp1_0_cycles_max;
    uint64_t gp1_0_cycles_sum;
    uint64_t gp1_1_pulse_count;
    uint64_t gp1_1_cycles_min;
    uint64_t gp1_1_cycles_max;
    uint64_t gp1_1_cycles_sum;

    /* Internal live state */
    uint8_t in_int5;
    uint8_t irq_depth;
    uint8_t int5_depth;
    uint8_t gp1_0_active;
    uint8_t gp1_1_active;
    uint8_t finalized;
    uint64_t int5_start_cycle;
    uint64_t dma_tick_count;
    uint64_t frame4ms_window_cycle_start;
    uint64_t frame4ms_window_active_start;
    uint64_t frame4ms_window_audio_overruns_start;
    uint64_t gp1_last_cycle;
    uint64_t gp1_0_rise_cycle;
    uint64_t gp1_1_rise_cycle;
};

struct ft891_dsp_fifo {
    uint8_t buf[FT891_DSP_UART_FIFO_CAP];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
};

struct ft891_dsp_uart_cmd {
    char label[32];
    uint8_t tx[FT891_DSP_UART_CMD_BYTES];
    uint8_t tx_len;
    uint8_t expected_reply;
    uint8_t reply[FT891_DSP_UART_CMD_BYTES];
    uint8_t reply_len;
    int64_t sent_cycle;
    int64_t first_reply_cycle;
    int64_t last_reply_cycle;
};

struct ft891_dsp_dvs_byte {
    uint32_t addr;
    uint8_t val;
    uint8_t valid;
};

struct ft891_dsp_board {
    struct c674x_cpu cpu;

    /* Pre-decoded halfword-indexed execute-packet cache (zero-malloc freestanding) */
    struct c674x_pkt_cache pkt_cache;

    /* 256 KiB L2 RAM (0x11800000..0x1183ffff) */
    uint8_t l2_ram[FT891_DSP_L2_SIZE];

    /* C64x+ INTC (0x01800000) */
    uint32_t intc_evtflag[4];
    uint32_t intc_evtmask[4];
    uint32_t intc_mux[4];
    uint64_t wakeups[16];

    /* PDC (0x01810000) */
    uint32_t pdccmd;
    uint64_t megpd_sleep_cycles;
    uint64_t idle_entries;
    uint64_t megpd_idle_entries;
    uint8_t idle_megpd_armed;

    /* EDMA3CC (0x01c00000) */
    uint32_t edma_regs[0x1000];
    uint32_t edma_param[128u * 8u];
    uint32_t edma_eer;
    uint32_t edma_ier;
    uint32_t edma_ipr;
    uint32_t edma_emr;

    /* PSC0 / PSC1 / PLLC0 / SYSCFG0 */
    uint32_t psc0_mdctl[32];
    uint32_t psc0_mdstat[32];
    uint32_t psc1_mdctl[32];
    uint32_t psc1_mdstat[32];
    uint32_t pllc0_regs[128];
    uint32_t syscfg0_regs[128];

    /* UART0 (0x01c42000) */
    struct ft891_dsp_fifo uart_rx;
    struct ft891_dsp_fifo uart_tx;
    uint32_t uart_ier;
    uint32_t uart_fcr;
    uint32_t uart_lcr;
    uint32_t uart_mcr;
    uint32_t uart_dll;
    uint32_t uart_dlh;
    uint32_t uart_pwremu;
    uint32_t uart_mdr;
    uint8_t uart_tx_busy;
    uint8_t uart_tx_int_pending;
    uint64_t next_uart_tx_done_cycle;
    uint64_t uart_tx_count;
    uint64_t uart_rx_count;
    struct ft891_dsp_uart_cmd uart_cmds[FT891_DSP_UART_MAX_CMDS];
    uint8_t uart_cmd_count;
    int8_t active_uart_cmd;
    uint8_t next_uart_cmd;
    uint64_t next_uart_cmd_inject_cycle;
    uint64_t uart_max_reply_latency_cycles;

    /* Timed UART0 command injection (--cmd <ms>:<hex>) */
    struct ft891_dsp_timed_cmd timed_cmds[FT891_DSP_TIMED_CMD_MAX];
    uint8_t timed_cmd_count;
    uint8_t timed_cmd_next;
    uint64_t timed_cmds_injected;
    uint64_t next_timed_cmd_cycle;
    uint64_t timed_cmd_settle_until_cycle;
    uint64_t timed_cmd_settle_until_int5;

    /* McASP0 (0x01d00000) + 3 kHz ping-pong audio */
    uint32_t mcasp_regs[0x500];
    uint32_t mcasp_gblctl;
    uint32_t mcasp_rstat;
    uint32_t mcasp_xstat;
    uint8_t audio_stream_started;
    uint64_t next_audio_cycle;
    uint64_t int5_frames;
    uint64_t audio_frames_published;
    uint64_t audio_frames_consumed;
    uint64_t audio_frame_overruns;
    uint64_t tx_audio_blocks;
    uint64_t tx_audio_checksum;
    uint64_t rx_sample_counter;
    void *audio_cb_ctx;
    ft891_dsp_audio_rx_cb audio_rx_cb;
    ft891_dsp_audio_tx_cb audio_tx_cb;

    /* GPIO (0x01e26000) */
    uint32_t gpio_regs[64];
    uint32_t gpio_out01;
    uint32_t gpio_in01;
    uint32_t gpio_out67;
    uint32_t gpio_in67;
    uint8_t tx_toggle_enabled;
    int64_t tx_toggle_start_int5;
    int64_t tx_toggle_end_int5;
    uint8_t tx_active_observed;
    uint8_t rx_return_observed;

    /* ePWM1 (0x01f02000) */
    uint16_t epwm_regs[64];
    uint64_t epwm_cmpb_writes;
    uint16_t epwm_cmpb_last;

    /* Timer64P2 (0x01f0c000) */
    uint32_t timer2_regs[32];
    uint64_t timer2_prescale;
    uint64_t next_timer2_cycle;

    /* SPI1 (0x01f0e000) + ADC101S021 */
    uint32_t spi1_regs[32];
    uint32_t spi1_buf;
    uint32_t spi1_intvec1;
    uint64_t next_spi1_cycle;
    uint64_t spi1_transfers;
    uint64_t spi1_steady_transfers;
    int64_t spi1_first_steady_cycle;
    int64_t spi1_last_steady_cycle;
    uint64_t int7_wakeups;
    uint32_t mock_adc_sample;

    /* EMIFA CS2 (0x60000000..0x603fffff) write-guard & DVS backing */
    struct ft891_dsp_dvs_byte dvs_store[FT891_DSP_DVS_STORE_CAP];
    uint32_t dvs_store_count;
    uint8_t *dvs_nor_buf;
    uint32_t dvs_nor_size;
    uint8_t dvs_cfi_enabled;
    uint8_t dvs_cfi_state;
    uint8_t dvs_cfi_wbuf_expected;
    uint8_t dvs_cfi_wbuf_loaded;
    uint32_t dvs_cfi_sector_base;
    uint32_t dvs_cfi_wbuf_page_base;
    uint32_t dvs_cfi_wbuf_addr[FT891_DSP_CFI_WBUF_MAX];
    uint16_t dvs_cfi_wbuf_data[FT891_DSP_CFI_WBUF_MAX];
    uint64_t dvs_cfi_sectors_erased;
    uint64_t dvs_cfi_wbuf_programs;
    uint64_t emifa_writes;
    uint64_t emifa_sbl_faults;

    /* Fail-loudly DVS flash safety guards (enabled by default; opt-out via --allow-dvs-flash) */
    uint8_t dvs_flash_guard;
    uint8_t dvs_guard_trip;
    uint32_t dvs_guard_pc;
    uint32_t dvs_guard_addr;
    uint32_t dvs_writer_pcs[FT891_DSP_MAX_GUARD_PCS];
    uint8_t dvs_writer_pc_count;
    uint64_t dvs_state_init_writes;
    uint64_t dvs_state_unexpected_writes;

    /* Strict 368.64 MHz C6746 CPU-budget & load-pin profiler */
    struct ft891_dsp_profile profile;

    /* Run bounds & observation */
    uint64_t max_cycles;
    int64_t target_min_int5;
    uint8_t reached_main;
    int64_t reached_main_cycle;
    uint8_t stop_on_breakpoint;
    uint32_t breakpoint_pc;
};

/* Initialize board, wire CPU bus, and set default peripheral reset state. */
void ft891_dsp_board_init(struct ft891_dsp_board *b);

/* Reset CPU & peripherals (preserving loaded L2 RAM). */
void ft891_dsp_board_reset(struct ft891_dsp_board *b);

/* Load flat decoded DSP L2 image (up to 256 KiB) into l2_ram[]. */
void ft891_dsp_board_load_l2(struct ft891_dsp_board *b, const uint8_t *buf, size_t len);

/* Decode and load a TI C674x boot-table (.dat) image into l2_ram[].
 * Validates header length, 32-bit byte checksum, alignment, L2 bounds,
 * non-overlapping sections, terminator, and entry point.
 * Returns 1 on success (writing entry PC to *entry_pc_out if non-NULL), 0 on error. */
int ft891_dsp_board_load_dat(struct ft891_dsp_board *b,
                             const uint8_t *dat,
                             size_t len,
                             uint32_t *entry_pc_out);

/* Read one byte from DSP L2 RAM (0x11800000..0x1183ffff), or 0 if out of range. */
uint8_t ft891_dsp_board_read_l2(const struct ft891_dsp_board *b, uint32_t addr);

/* Live UART0 byte streaming interface (for Tri-MCU MAIN SCI2 <-> DSP UART0 wiring). */
void ft891_dsp_board_uart_push_rx(struct ft891_dsp_board *b, uint8_t byte);
int ft891_dsp_board_uart_pop_tx(struct ft891_dsp_board *b, uint8_t *out);

/* Advance the DSP board by `delta_cycles` (preserving IDLE sleep across slice boundaries).
 * Returns C674X_OK on healthy advance (including clean IDLE), or a C674X_FAULT_* code. */
int ft891_dsp_board_step_cycles(struct ft891_dsp_board *b, uint64_t delta_cycles);

/* Add a scripted UART0 command to inject after DSP link startup. */
int ft891_dsp_board_add_uart_cmd(struct ft891_dsp_board *b,
                                 const char *label,
                                 const uint8_t *tx,
                                 uint8_t tx_len,
                                 uint8_t expected_reply);

/* Add the standard 3-command FT-891 DSP probe script (0xf0, 0x31 0x01 0x00, 0xa1). */
void ft891_dsp_board_add_default_uart_script(struct ft891_dsp_board *b);

/* Schedule a raw UART0 DSP command packet at an exact simulated CPU cycle.
 * Returns 1 on success, 0 if queue is full or len is invalid (0 or >16). */
int ft891_dsp_board_add_timed_uart_cmd(struct ft891_dsp_board *b,
                                       uint64_t trigger_cycle,
                                       const uint8_t *bytes,
                                       uint8_t len);

/* Attach freestanding McASP0 RX/TX audio callbacks (NULL restores default sine / no capture). */
void ft891_dsp_board_set_audio_callbacks(struct ft891_dsp_board *b,
                                         void *ctx,
                                         ft891_dsp_audio_rx_cb rx_cb,
                                         ft891_dsp_audio_tx_cb tx_cb);

/* Control GP0[9] (bit 9 of gpio_in01, active-low CW/TX key mute input).
 * Set unmuted=1 to pull GP0[9] high so stock DSP-02-05 unmutes RX IF audio. */
void ft891_dsp_board_set_rx_unmuted(struct ft891_dsp_board *b, int unmuted);

/* Enable or disable fail-loudly DVS flash guards (EMIFA NOR, DVS writer PCs, dsp_dvs_state).
 * Note: SBL region [0x60000000, 0x60180000) always remains protected. */
void ft891_dsp_board_set_dvs_flash_guard(struct ft891_dsp_board *b, int enabled);

/* Attach an optional caller-owned flat DVS NOR buffer covering [0x60180000, 0x60180000 + size)
 * (typically FT891_DSP_DVS_NOR_SIZE = 2.5 MiB, initialized to 0xFF). Pass NULL to detach. */
void ft891_dsp_board_attach_dvs_nor(struct ft891_dsp_board *b, uint8_t *buf, uint32_t size);

/* Enable or disable JEDEC CFI NOR command-sequence decoding for EMIFA CS2 writes.
 * Active only when dvs_flash_guard == 0; SBL region [0x60000000, 0x60180000) remains
 * permanently protected against all non-unlock writes, erases, and write-buffer commands. */
void ft891_dsp_board_set_dvs_cfi(struct ft891_dsp_board *b, int enabled);

/* Copy up to `len` bytes from the DVS NOR region [0x60180000, 0x60400000) into `out`. */
size_t ft891_dsp_board_read_dvs_nor(const struct ft891_dsp_board *b,
                                    uint32_t addr,
                                    uint8_t *out,
                                    size_t len);

/* Override the guarded DVS NOR flash writer entrypoint PCs (defaults to DSP-02-05 writers). */
void ft891_dsp_board_set_dvs_writer_pcs(struct ft891_dsp_board *b,
                                        const uint32_t *pcs,
                                        unsigned count);

/* Human-readable name for enum ft891_dsp_guard_trip. */
const char *ft891_dsp_guard_trip_name(uint8_t trip);

/* Flush final GP1[0..1] cycle accounting and check in-flight overruns. */
void ft891_dsp_board_finalize_profile(struct ft891_dsp_board *b);

/* Enable scripted GPIO bit-28 TX/RX toggle on [start_int5, end_int5). */
void ft891_dsp_board_set_tx_toggle(struct ft891_dsp_board *b, int64_t start_int5, int64_t end_int5);

/* Direct MMIO read/write (useful for unit tests & board setup). */
uint64_t ft891_dsp_board_mmio_read(struct ft891_dsp_board *b, uint32_t addr, unsigned size);
void ft891_dsp_board_mmio_write(struct ft891_dsp_board *b, uint32_t addr, unsigned size, uint64_t val);

/* Service timed peripheral events due at or before b->cpu.cycle. */
void ft891_dsp_board_service_peripherals(struct ft891_dsp_board *b);

/* Run until max_cycles, target_min_int5 + script completion, breakpoint, or fault.
 * Returns final b->cpu.status (C674X_OK on clean completion). */
int ft891_dsp_board_run(struct ft891_dsp_board *b);

/* Returns 1 if all configured run targets (INT5 count, scripted & timed UART0
 * commands including post-injection settle, and TX toggle) have been met. */
int ft891_dsp_board_target_reached(const struct ft891_dsp_board *b);

#ifdef __cplusplus
}
#endif

#endif /* FT891SIM_DSP_BOARD_H */
