/* Clean-room MIT C99 H8SX/1653 CPU core for FT-891 firmware simulation.
 *
 * Zero OS/libc runtime dependencies (freestanding C99) so the same core builds
 * natively for interactive TUI / scripted testing and compiles to WebAssembly.
 */
#ifndef FT891SIM_H8SX_H
#define FT891SIM_H8SX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Condition Code Register (CCR) bitmasks */
#define H8SX_CCR_C 0x01u
#define H8SX_CCR_V 0x02u
#define H8SX_CCR_Z 0x04u
#define H8SX_CCR_N 0x08u
#define H8SX_CCR_U 0x10u
#define H8SX_CCR_H 0x20u
#define H8SX_CCR_UI 0x40u
#define H8SX_CCR_I 0x80u

/* Extended Control Register (EXR) bitmasks */
#define H8SX_EXR_I_MASK 0x07u
#define H8SX_EXR_T 0x80u

/* Step / run return status codes */
enum h8sx_status {
    H8SX_OK = 0,
    H8SX_SLEEP = 1,
    H8SX_TRAPA = 2,
    H8SX_FAULT_UNIMPL = 3,
    H8SX_FAULT_BUS = 4,
    H8SX_FAULT_WDT = 5
};

struct h8sx_cpu;

#if !defined(__wasm__)

#define H8SX_OBS_PROTOCOL_VERSION 1u

enum h8sx_obs_board {
    H8SX_OBS_BOARD_ELF = 0,
    H8SX_OBS_BOARD_MAIN = 1,
    H8SX_OBS_BOARD_PANEL = 2
};

enum h8sx_obs_event_kind {
    H8SX_OBS_DATA_READ = 1,
    H8SX_OBS_DATA_WRITE = 2,
    H8SX_OBS_VECTOR_READ = 3,
    H8SX_OBS_EXC_READ = 4,
    H8SX_OBS_EXC_WRITE = 5,
    H8SX_OBS_EDGE_CALL = 6,
    H8SX_OBS_EDGE_RETURN = 7,
    H8SX_OBS_EDGE_JUMP = 8,
    H8SX_OBS_EDGE_BRA_S = 9,
    H8SX_OBS_EDGE_TRAP = 10,
    H8SX_OBS_EDGE_IRQ = 11,
    H8SX_OBS_EDGE_RTE = 12,
    H8SX_OBS_EDGE_SYSCALL = 13
};

/* Watch rule flags (bitmask) */
#define H8SX_OBS_WATCH_READ        0x01u /* match data reads */
#define H8SX_OBS_WATCH_WRITE       0x02u /* match data writes */
#define H8SX_OBS_WATCH_VECTOR      0x04u /* match vector table reads */
#define H8SX_OBS_WATCH_EXC         0x08u /* match exception frame pushes/pops */
#define H8SX_OBS_WATCH_CONTROL     0x10u /* match control edges touching [lo, hi) */
#define H8SX_OBS_WATCH_ORIGIN      0x20u /* range applies to instruction-start PC */
#define H8SX_OBS_WATCH_DEST        0x40u /* range applies to accessed bytes */
#define H8SX_OBS_WATCH_CONTROL_ALL 0x80u /* match all control edges (lo/hi ignored) */

/* Event metadata flags */
#define H8SX_OBS_FLAG_HAS_REGS     0x01u /* er[0..7], ccr, exr populated */
#define H8SX_OBS_FLAG_DELAY_SLOT   0x02u /* executed inside a BRA/S delay slot */

struct h8sx_obs_rule {
    uint32_t lo;    /* inclusive start of 24-bit half-open [lo, hi) range */
    uint32_t hi;    /* exclusive end of 24-bit half-open [lo, hi) range */
    uint32_t flags; /* H8SX_OBS_WATCH_* bitmask */
};

struct h8sx_obs_event {
    uint64_t seq;      /* 0-based monotonic sequence across matched events */
    uint64_t insn;     /* total executed instruction count at event */
    uint64_t fg_insn;  /* foreground-only instruction count (paused during IRQ/trap) */
    uint32_t pc;       /* instruction-start PC (24-bit) */
    uint32_t addr;     /* memory address OR control target PC */
    uint32_t value;    /* memory value OR aux (ret_pc / delay_pc / vector) */
    uint32_t er[8];    /* ER0..ER7 snapshot at control boundaries */
    uint8_t board;     /* enum h8sx_obs_board */
    uint8_t kind;      /* enum h8sx_obs_event_kind */
    uint8_t width;     /* 1, 2, or 4 for memory accesses; 0 for control edges */
    uint8_t ccr;       /* CCR at control boundary */
    uint8_t exr;       /* EXR at control boundary */
    uint8_t flags;     /* H8SX_OBS_FLAG_* bitmask */
    uint16_t irq_depth;/* active IRQ/trap nesting depth (0 = foreground) */
    uint16_t aux;      /* auxiliary detail (trap vector, irq priority, syscall fd) */
};

struct h8sx_observer {
    uint8_t board;
    const struct h8sx_obs_rule *rules;
    size_t rule_count;
    struct h8sx_obs_event *events;
    size_t capacity;
    size_t count;
    uint64_t max_events;
    uint64_t emitted;
    uint64_t total_matched;
    uint64_t dropped;
    uint32_t active_mask;
    void (*on_flush)(void *ctx, const struct h8sx_obs_event *events, size_t count);
    void *on_flush_ctx;
};

#endif /* !defined(__wasm__) */

struct h8sx_bus {
    void *ctx;
    uint8_t (*read8)(void *ctx, uint32_t addr);
    void (*write8)(void *ctx, uint32_t addr, uint8_t val);
    /* Optional 16-bit fast paths (NULL falls back to two big-endian 8-bit ops). */
    uint16_t (*read16)(void *ctx, uint32_t addr);
    void (*write16)(void *ctx, uint32_t addr, uint16_t val);
    /* Optional trap/sleep hooks (return 0 to proceed normally, non-zero to stop). */
    int (*on_trapa)(struct h8sx_cpu *cpu, uint8_t vec);
    int (*on_sleep)(struct h8sx_cpu *cpu);
    /* Optional direct backing pointers for side-effect-free flash reads and
     * RAM reads/writes (NULL/0 disables). RAM writes intersecting
     * [fast_ram_watch_lo, fast_ram_watch_hi) fall back to write8/write16. */
    const uint8_t *fast_flash;
    uint32_t fast_flash_size;
    uint8_t *fast_ram;
    uint32_t fast_ram_base;
    uint32_t fast_ram_size;
    uint32_t fast_ram_watch_lo;
    uint32_t fast_ram_watch_hi;
};

struct h8sx_cpu {
    uint32_t er[8];       /* ER0..ER7 (ER7 = SP) */
    uint32_t pc;          /* 24-bit Program Counter */
    uint32_t vbr;         /* Vector Base Register (default 0) */
    uint32_t sbr;         /* Short Address Base Register (default 0xffffff00) */
    uint32_t mach;        /* Multiply-Accumulate High (10-bit signed) */
    uint32_t macl;        /* Multiply-Accumulate Low */
    uint8_t ccr;          /* Condition Code Register */
    uint8_t exr;          /* Extended Control Register */
    uint8_t intm;         /* Interrupt control mode: 0 (CCR.I) or 2 (EXR.I2..0) */
    uint8_t sleeping;     /* Non-zero when halted by SLEEP awaiting IRQ */
    uint8_t status;       /* Last enum h8sx_status */
    uint8_t last_trapa;   /* Last TRAPA vector (0..3) */
    uint32_t fault_pc;    /* PC of unimplemented/faulting instruction */
    uint16_t fault_word;  /* First 16-bit word of faulting instruction */
    uint64_t cycles;      /* Approximate cycle counter */
    uint64_t insns;       /* Executed instruction counter */
    struct h8sx_bus bus;  /* 24-bit memory/IO bus */
#if !defined(__wasm__)
    uint32_t exec_pc;     /* Instruction-start PC of currently executing insn */
    uint8_t in_delay_slot;/* Non-zero while executing BRA/S delay-slot insn */
    uint16_t irq_depth;   /* Active IRQ/trap nesting depth (0 = foreground) */
    uint64_t fg_insns;    /* Executed foreground instructions (irq_depth == 0) */
    uint64_t irq_insns;   /* Executed IRQ/trap instructions (irq_depth > 0) */
    struct h8sx_observer *observer; /* Opt-in per-instance execution observer */
#endif
};

/* Register view helpers matching H8SX 4-bit register index encoding:
 *   8-bit:  0..7 = R0H..R7H, 8..15 = R0L..R7L
 *   16-bit: 0..7 = R0..R7,   8..15 = E0..E7
 */
static inline uint8_t h8sx_get_r8(const struct h8sx_cpu *c, unsigned reg)
{
    uint32_t v = c->er[reg & 7u];
    return (reg & 8u) ? (uint8_t)(v & 0xffu) : (uint8_t)((v >> 8) & 0xffu);
}

static inline void h8sx_set_r8(struct h8sx_cpu *c, unsigned reg, uint8_t val)
{
    uint32_t *p = &c->er[reg & 7u];
    if (reg & 8u) {
        *p = (*p & 0xffffff00u) | (uint32_t)val;
    } else {
        *p = (*p & 0xffff00ffu) | ((uint32_t)val << 8);
    }
}

static inline uint16_t h8sx_get_r16(const struct h8sx_cpu *c, unsigned reg)
{
    uint32_t v = c->er[reg & 7u];
    return (reg & 8u) ? (uint16_t)((v >> 16) & 0xffffu) : (uint16_t)(v & 0xffffu);
}

static inline void h8sx_set_r16(struct h8sx_cpu *c, unsigned reg, uint16_t val)
{
    uint32_t *p = &c->er[reg & 7u];
    if (reg & 8u) {
        *p = (*p & 0x0000ffffu) | ((uint32_t)val << 16);
    } else {
        *p = (*p & 0xffff0000u) | (uint32_t)val;
    }
}

static inline uint32_t h8sx_get_r32(const struct h8sx_cpu *c, unsigned reg)
{
    return c->er[reg & 7u];
}

static inline void h8sx_set_r32(struct h8sx_cpu *c, unsigned reg, uint32_t val)
{
    c->er[reg & 7u] = val;
}

/* Bus access helpers (24-bit masked, big-endian). */
uint8_t h8sx_read8(struct h8sx_cpu *c, uint32_t addr);
void h8sx_write8(struct h8sx_cpu *c, uint32_t addr, uint8_t val);
uint16_t h8sx_read16(struct h8sx_cpu *c, uint32_t addr);
void h8sx_write16(struct h8sx_cpu *c, uint32_t addr, uint16_t val);
uint32_t h8sx_read32(struct h8sx_cpu *c, uint32_t addr);
void h8sx_write32(struct h8sx_cpu *c, uint32_t addr, uint32_t val);

/* Lifecycle & execution */
void h8sx_init(struct h8sx_cpu *c, struct h8sx_bus bus);
void h8sx_reset(struct h8sx_cpu *c);
int h8sx_step(struct h8sx_cpu *c);
uint64_t h8sx_run(struct h8sx_cpu *c, uint64_t max_insns);

/* Deliver an interrupt vector (0..255) at priority (1..7, or 8 for NMI).
 * Returns 1 if accepted and dispatched, 0 if masked by CCR.I / EXR.I2..0. */
int h8sx_irq(struct h8sx_cpu *c, uint8_t vector_num, uint8_t priority);

#if !defined(__wasm__)
/* Opt-in per-instance observer management (excluded from WASM builds). */
void h8sx_obs_init(struct h8sx_observer *obs,
                   uint8_t board,
                   const struct h8sx_obs_rule *rules,
                   size_t rule_count,
                   struct h8sx_obs_event *events,
                   size_t capacity,
                   uint64_t max_events);
void h8sx_obs_flush(struct h8sx_observer *obs);
void h8sx_set_observer(struct h8sx_cpu *c, struct h8sx_observer *obs);
void h8sx_obs_record_syscall(struct h8sx_cpu *c,
                             uint32_t from_pc,
                             uint32_t to_pc,
                             uint32_t fd);
#endif

#ifdef __cplusplus
}
#endif

#endif /* FT891SIM_H8SX_H */
