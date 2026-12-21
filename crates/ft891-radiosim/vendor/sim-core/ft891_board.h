/*
 * Dual-MCU virtual Yaesu FT-891 board (MAIN 01-10 + PANEL 01-01).
 *
 * Wires two H8SX/1653 CPUs, 32 KiB Port F SPI FRAM, virtual DSP 02-05 on
 * MAIN SCI2, MAIN SCI5 <-> PANEL SCI4 wire link, virtual CAT on MAIN SCI4,
 * 1 ms TPU0/TPU3 tick interrupts, instant virtual ADC channels, front-panel
 * keys/encoders/LEDs, PTT/power pins, and PANEL's 160x48 LCD framebuffer.
 *
 * Clean-room MIT freestanding C99 implementation (no libc runtime dependencies;
 * compiles natively and to WebAssembly).
 */
#ifndef FT891_SIM_BOARD_H
#define FT891_SIM_BOARD_H

#include <stddef.h>
#include <stdint.h>

#include "dsp_mock.h"
#include "fram.h"
#include "ft891_dsp_board.h"
#include "h8sx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FT891_FLASH_SIZE      393216u /* 384 KiB per H8SX/1653 MCU */
#define FT891_RAM_BASE        0xff2000u
#define FT891_RAM_SIZE        40960u  /* 40 KiB through 0xffbfff */
#define FT891_SLICE_INSNS     691u    /* 16 slices/ms at ~2 clocks/insn */
#define FT891_IO_EXT_BASE     0xffe000u
#define FT891_IO_EXT_SIZE     4096u
#define FT891_IO_BASE         0xfff000u
#define FT891_IO_SIZE         4096u

#define FT891_LCD_WIDTH       160u
#define FT891_LCD_HEIGHT      48u
#define FT891_LCD_FB_ADDR     0xff24f6u /* PANEL 0xff24f6..0xff28b5 */
#define FT891_LCD_FB_SIZE     960u      /* 6 pages x 160 columns, LSB at top */

#define FT891_SCI_FIFO_SIZE   512u
#define FT891_CAT_FIFO_SIZE   512u
#define FT891_FC50_FIFO_SIZE  32u
#define FT891_FC50_MEM_SLOTS  32u

#define FT891_ATAS_POS_MAX_UM     500000
#define FT891_ATAS_SPEED_UM_MS    13
#define FT891_ATAS_MOTOR_STOP     0u
#define FT891_ATAS_MOTOR_UP       1u
#define FT891_ATAS_MOTOR_DOWN     2u

/* Front-panel key IDs matching PANEL 01-01 / MAIN 01-10 key matrix (0..12) */
enum ft891_key_id {
    FT891_KEY_MULTI = 0,     /* MULTI knob push (0xfffba3 bit 0) */
    FT891_KEY_F     = 1,     /* [F] (0xfffba3 bit 1) */
    FT891_KEY_A     = 2,     /* [A] (0xfffba3 bit 2) */
    FT891_KEY_B     = 3,     /* [B] (0xfffba3 bit 3) */
    FT891_KEY_CLAR  = 4,     /* [CLAR] (0xfffba3 bit 4) */
    FT891_KEY_C     = 5,     /* [C] (0xfffba3 bit 5) */
    FT891_KEY_QMB   = 6,     /* [QMB] (0xfffba3 bit 6) */
    FT891_KEY_M_TO_A = 7,    /* [M->A] (0xfffba3 bit 7) */
    FT891_KEY_A_TO_M = 8,    /* [A->M] (PANEL io_portf bit 0) */
    FT891_KEY_VM    = 9,     /* [V/M] (PANEL io_portf bit 1) */
    FT891_KEY_AB    = 10,    /* [A/B] (PANEL io_portf bit 2) */
    FT891_KEY_BAND  = 11,    /* [BAND/MODE] (PANEL io_portf bit 3) */
    FT891_KEY_FAST  = 12,    /* [FAST] (PANEL io_portf bit 4) */
    FT891_KEY_POWER = 13,    /* [PWR/LOCK] (MAIN io_port1 bit 3) */
    FT891_KEY_COUNT = 14
};

/* Virtual SCI UART channel (standard H8SX SMR/BRR/SCR/TDR/SSR/RDR/SCMR block) */
struct ft891_sci {
    uint32_t base_addr;
    uint8_t vec_eri;
    uint8_t vec_rxi;
    uint8_t vec_txi;
    uint8_t ipr_shift;  /* 0 or 4 */
    uint16_t ipr_offset; /* offset in MCU io[] (0..4095) */

    uint8_t smr;
    uint8_t brr;
    uint8_t scr;
    uint8_t tdr;
    uint8_t ssr;
    uint8_t rdr;
    uint8_t scmr;
    uint8_t tdr_written; /* 1 once TDR written; allows software clearing TDRE */
    uint8_t tx_busy;     /* 1 while shift-out is pending before TDRE returns to 1 */

    uint8_t rx_fifo[FT891_SCI_FIFO_SIZE];
    uint16_t rx_head;
    uint16_t rx_tail;
    uint16_t rx_count;

    uint8_t tx_fifo[FT891_SCI_FIFO_SIZE];
    uint16_t tx_head;
    uint16_t tx_tail;
    uint16_t tx_count;

    uint32_t tx_total;
    uint32_t rx_total;
};

/* Per-MCU H8SX/1653 Watchdog Timer (WDT: 0xffffa4..0xffffa7) */
struct ft891_wdt {
    uint8_t tcsr;            /* Bit 5 (0x20) = TME (timer enable) */
    uint8_t tcnt;            /* Counter written via 0x5axx password */
    uint8_t rstcsr;          /* Reset control/status register */
    uint8_t _pad;
    uint32_t kick_count;     /* Number of 0x5axx TCNT reload writes */
    uint32_t ms_since_kick;  /* Elapsed ms while TME=1 since last kick/enable */
    uint32_t max_gap_ms;     /* Peak ms_since_kick observed while TME=1 */
    uint32_t overflow_count;
    uint64_t slice_start;
    uint32_t slice_insns, slice_units, charged;
    uint32_t phase;          /* Fractional TCNT tick, in fifths of a clock */
    uint32_t timeout_ms;     /* 0 = hardware timing; >0 = test override */
};

/* Virtual FC-50 external antenna tuner on MAIN SCI6 (0xfff610..0xfff616) */
struct ft891_fc50 {
    uint8_t attached;        /* 1 = FC-50 present (clears MAIN IO_PORTI bit 2) */
    uint8_t wait_active;     /* 1 = WAIT/tune in progress between 0xa0 and 0xa1 */
    uint8_t rx_len;          /* Accumulated bytes in current 3-byte frame */
    uint8_t last_cmd;        /* Last completed command opcode (0xe0/0xf0..0xf5) */
    uint8_t rx_buf[3];
    uint8_t announced;       /* 1 = power-on 0xa1 ready byte queued after SCI6 RE */
    uint8_t bypassed;        /* 1 = relays bypassed (0xf1), raw antenna SWR exposed */
    uint8_t matched;         /* 1 = current frequency matched by LC relays */
    uint8_t tuning;          /* 1 = 0xf2 full relay tune cycle in progress */
    uint8_t antenna_swr10;   /* Raw untuned antenna VSWR * 10 (0 = passthrough to manual ADC) */
    uint8_t matched_swr10;   /* Post-tune matched VSWR * 10 (default 11 = 1.1:1) */
    uint8_t swr10;           /* Current effective VSWR * 10 (0 when antenna_swr10 == 0) */
    uint8_t mem_count;       /* Number of populated frequency buckets in mem_keys */
    uint8_t mem_write_idx;   /* Circular write index into mem_keys */
    uint32_t wait_ms;        /* Delay in ms between 0xa0 and 0xa1 for recall (0xf0/0xf4/0xf5) */
    uint32_t tune_ms;        /* Delay in ms between 0xa0 and 0xa1 for full 0xf2 relay tune */
    uint32_t pending_done_ms;/* Remaining ms before queuing 0xa1 */
    uint32_t cmd_count;      /* Total completed 3-byte FC-50 commands received */
    uint32_t tune_count;     /* Total completed 0xf2 full relay tune cycles */
    uint16_t cur_freq_key;   /* Last (rx_buf[1] << 8) | rx_buf[2] BCD key */
    uint16_t mem_keys[FT891_FC50_MEM_SLOTS];
    uint8_t tx_fifo[FT891_FC50_FIFO_SIZE];
    uint16_t tx_head;
    uint16_t tx_tail;
    uint16_t tx_count;
    uint16_t _pad2;
};

/* Virtual ATAS-120A motorized whip antenna driven by MAIN rf_dac_ch10 (0xff245f),
 * with overcurrent feedback on MAIN IO_PORTA (0xffff49) bit 7 and live band-Q
 * Lorentzian SWR feedback on MAIN TX ADC AN1/AN2. */
struct ft891_atas {
    uint8_t attached;        /* 1 = ATAS-120A physical model active */
    uint8_t motor_dir;       /* 0=STOP, 1=UP (extend), 2=DOWN (retract) */
    uint8_t overcurrent;     /* 1 = assert MAIN IO_PORTA bit 7 overcurrent fault */
    uint8_t min_swr10;       /* Minimum achievable VSWR * 10 at exact null (default 12 = 1.2:1) */
    uint8_t swr10;           /* Live VSWR * 10 (10..99) at current position & TX freq */
    uint8_t _pad[3];
    int32_t pos_um;          /* Current whip extension in micrometers (0..500000) */
    int32_t target_um;       /* Ideal resonant extension for current TX freq */
    int32_t vel_nm_ms;       /* Current signed velocity in nm/ms (models spin-up/coast-down) */
    uint32_t coast_ms;       /* Mechanical coast-down ramp duration in ms (default 45 ms) */
    uint32_t move_ms;        /* Total ms motor has spent moving (telemetry) */
};

struct ft891_mcu {
    struct h8sx_cpu cpu;
    struct ft891_wdt wdt;
    uint32_t invalid_writes; /* Rejected flash/unmapped byte writes */
    uint8_t flash[FT891_FLASH_SIZE];
    uint8_t ram[FT891_RAM_SIZE];
    uint8_t io_ext[FT891_IO_EXT_SIZE];
    uint8_t io[FT891_IO_SIZE];
    uint8_t is_panel;
    uint8_t tpu_phase;       /* Fractional 1 ms TPU tick accumulator (8 units/tick) */
};

struct ft891_board {
    struct ft891_mcu main_mcu;
    struct ft891_mcu panel_mcu;
    struct ft891_fram fram;
    struct ft891_dsp_mock dsp_mock;
    struct ft891_dsp_board *dsp;     /* Non-NULL => always-on Tri-MCU real C6746 DSP */
    struct ft891_fc50 fc50;
    struct ft891_atas atas;

    struct ft891_sci main_sci5;  /* MAIN <-> PANEL */
    struct ft891_sci panel_sci4; /* PANEL <-> MAIN */
    struct ft891_sci main_sci2;  /* MAIN <-> DSP */
    struct ft891_sci main_sci4;  /* MAIN <-> CAT */
    struct ft891_sci main_sci6;  /* MAIN <-> FC-50 external tuner */

    /* Host-side CAT RX/TX rings (host -> MAIN, MAIN -> host) */
    uint8_t cat_out[FT891_CAT_FIFO_SIZE];
    uint16_t cat_out_head;
    uint16_t cat_out_tail;
    uint16_t cat_out_count;

    /* Front-panel & external hardware inputs */
    uint32_t key_mask;       /* bit k = 1 when key k is pressed */
    uint8_t mic_ptt;         /* 1 = keyed (MAIN io_port2 bit 7 active-low) */
    uint8_t data_ptt;        /* 1 = keyed (MAIN io_port2 bit 4 active-low) */
    uint8_t cw_dot;          /* 1 = keyed (MAIN io_port2 bit 3 active-low) */
    uint8_t cw_dash;         /* 1 = keyed (MAIN io_port2 bit 2 active-low) */
    uint8_t tx_req;          /* 1 = keyed (MAIN io_port2 bit 6 active-low) */
    uint8_t dc_power_good;   /* 1 = 13.8V present (default 1) */

    uint16_t enc1_count;     /* Main VFO dial counter (PANEL io_tpu_tcnt_1) */
    uint16_t enc2_count;     /* MULTI knob counter (PANEL io_tpu_tcnt_2) */
    uint16_t enc3_count;     /* Secondary encoder (PANEL 0xfffb26) */

    /* Virtual 8-bit ADC inputs (stored in high byte of ADDRA..ADDRH) */
    uint8_t adc_alc;         /* MAIN AN0 */
    uint8_t adc_rev_power;   /* MAIN AN1 */
    uint8_t adc_fwd_power;   /* MAIN AN2 (TX) */
    uint8_t adc_fm_smeter;   /* MAIN AN2 (RX) */
    uint8_t adc_id_current;  /* MAIN AN3 */
    uint8_t adc_vdd;         /* MAIN AN4 (default ~13.8V calibrated) */
    uint8_t panel_adc_an0;   /* PANEL AN0 (AF/RF/SQL pot) */
    uint8_t rf_scope_enabled;/* 1 = synthesize HF band signals on AN3 during scope sweep */

    /* Telemetry & timing */
    uint64_t sim_ms;
    uint32_t main_insns_per_slice;
    uint32_t panel_insns_per_slice;
    uint32_t slices_per_ms;
    uint32_t lcd_write_count;
    uint8_t main_tpu0_pending;
    uint8_t panel_tpu3_pending;

    /* Tri-MCU DSP synchronization state (used when dsp != NULL) */
    uint32_t dsp_entry_pc;           /* Entry PC for real C6746 DSP (default 0x11816f00) */
    uint8_t dsp_in_reset;            /* 1 while MAIN PI7 (DRST) holds DSP in reset */
    uint8_t dsp_f0_pending;          /* Remaining 0xf0 version reply bytes (0..2) from real DSP */
    uint8_t dsp_rx_unmuted;          /* 1 = GP0[9] high (RX unmuted) when key up */
    uint8_t dsp_sync_slices;         /* Remaining fine-grained DSP sync slices after UART/GPIO activity */
    uint64_t dsp_target_cycles;      /* Exact cumulative 368.64 MHz DSP cycle target */
};

/* Zero-initialize board, load erased FRAM (seeded with power-on marker 0xa5),
 * wire bus callbacks, and set realistic default analog inputs (~13.8V VDD). */
void ft891_board_init(struct ft891_board *b);

/* Load raw decoded firmware binaries into MAIN and/or PANEL flash (up to 384 KiB). */
void ft891_board_load_main_flash(struct ft891_board *b, const uint8_t *buf, size_t len);
void ft891_board_load_panel_flash(struct ft891_board *b, const uint8_t *buf, size_t len);

/* Attach/detach a caller-owned real C6746 DSP board (always-on Tri-MCU when attached;
 * dual-MCU dsp_mock fallback when dsp == NULL). */
void ft891_board_attach_dsp(struct ft891_board *b, struct ft891_dsp_board *dsp);
void ft891_board_detach_dsp(struct ft891_board *b);

/* Load a decoded 256 KiB DSP L2 binary or TI boot-table (.dat) into the attached DSP.
 * If entry_pc == 0 in load_dsp_bin, uses FT891_DSP_ADDR_ENTRY (0x11816f00).
 * Returns 1 on success, 0 if no DSP is attached or .dat validation fails. */
int ft891_board_load_dsp_bin(struct ft891_board *b, const uint8_t *buf, size_t len, uint32_t entry_pc);
int ft891_board_load_dsp_dat(struct ft891_board *b, const uint8_t *dat, size_t len);

/* Reset both CPUs from their reset vectors (preserving flash & FRAM contents). */
void ft891_board_reset(struct ft891_board *b);

/* Re-bind MAIN and PANEL CPU bus callbacks/context pointers to `b` (e.g., after restoring a snapshot). */
void ft891_board_rewire_bus(struct ft891_board *b);

/* Advance the dual-MCU simulation by `ms` virtual milliseconds.
 * Returns 0 if both CPUs remained healthy (OK/SLEEP), or nonzero if either
 * CPU faulted (check main_mcu.cpu.status / panel_mcu.cpu.status). */
int ft891_board_step_ms(struct ft891_board *b, uint32_t ms);

/* Front-panel & radio control inputs */
void ft891_board_set_key(struct ft891_board *b, uint32_t key_id, int pressed);
void ft891_board_turn_main_dial(struct ft891_board *b, int32_t delta);
void ft891_board_turn_multi(struct ft891_board *b, int32_t delta);
void ft891_board_turn_enc3(struct ft891_board *b, int32_t delta);
void ft891_board_set_af_pot(struct ft891_board *b, uint8_t val);
void ft891_board_set_ptt(struct ft891_board *b, int mic_ptt, int data_ptt);
void ft891_board_set_cw_key(struct ft891_board *b, int dot, int dash, int tx_req);
void ft891_board_set_fc50(struct ft891_board *b, int attached, uint32_t wait_ms);
void ft891_board_set_fc50_load(struct ft891_board *b,
                               uint8_t antenna_swr10,
                               uint8_t matched_swr10,
                               uint32_t tune_ms);
void ft891_board_set_atas(struct ft891_board *b,
                          int attached,
                          int32_t pos_um,
                          uint8_t min_swr10,
                          uint32_t coast_ms,
                          int overcurrent);
int32_t ft891_atas_resonant_pos_um(uint32_t freq_hz);
uint8_t ft891_atas_compute_swr10(int32_t pos_um, uint32_t freq_hz, uint8_t min_swr10);
void ft891_board_set_rf_scope(struct ft891_board *b, int enabled);
void ft891_board_set_wdt_timeout(struct ft891_board *b,
                                 uint32_t main_timeout_ms,
                                 uint32_t panel_timeout_ms);
void ft891_board_set_meters(struct ft891_board *b,
                            uint8_t smeter_raw,
                            uint8_t vdd_adc,
                            uint8_t fwd_power_adc,
                            uint8_t rev_power_adc,
                            uint8_t alc_adc,
                            uint8_t id_adc,
                            uint8_t tx_comp_raw);
void ft891_board_set_dvs_playback(struct ft891_board *b,
                                  uint32_t duration_ms,
                                  uint8_t empty_mask);
void ft891_board_set_dvs_channel(struct ft891_board *b,
                                 uint8_t ch,
                                 uint32_t duration_ms,
                                 int empty);

/* Virtual CAT UART (MAIN SCI4) */
size_t ft891_board_cat_write(struct ft891_board *b, const uint8_t *data, size_t len);
size_t ft891_board_cat_read(struct ft891_board *b, uint8_t *out, size_t max_len);

/* Live PANEL outputs */
const uint8_t *ft891_board_lcd_framebuffer(const struct ft891_board *b);
uint8_t ft891_board_panel_leds(const struct ft891_board *b);
uint16_t ft891_board_sidetone_hz(const struct ft891_board *b);

/* Direct memory inspection helpers for tests / scripting */
uint8_t ft891_board_read_main_ram(const struct ft891_board *b, uint32_t addr);
uint8_t ft891_board_read_panel_ram(const struct ft891_board *b, uint32_t addr);
uint8_t ft891_board_read_dsp_l2(const struct ft891_board *b, uint32_t addr);

/* Effective H8SX/1658R clock divider codes decoded from SCKCR (0xfffdc4..0xfffdc5):
 * 0=x4, 1=x2, 2=x1, 3=x1/2, 4=x1/4, clamped to honor Iphi >= Pphi and Iphi >= Bphi. */
uint8_t ft891_mcu_eff_ick(const struct ft891_mcu *m);
uint8_t ft891_mcu_eff_pck(const struct ft891_mcu *m);
uint8_t ft891_mcu_eff_bck(const struct ft891_mcu *m);

#ifdef __cplusplus
}
#endif

#endif /* FT891_SIM_BOARD_H */
