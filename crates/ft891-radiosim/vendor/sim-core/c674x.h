/* Clean-room MIT C99 TMS320C674x CPU core for FT-891 DSP firmware simulation.
 *
 * Zero OS/libc runtime dependencies (freestanding C99) so the same core builds
 * natively for fast host testing and compiles cleanly to WebAssembly.
 */
#ifndef FT891SIM_C674X_H
#define FT891SIM_C674X_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Execution / fault status codes */
enum c674x_status {
    C674X_OK = 0,
    C674X_IDLE = 1,
    C674X_FAULT_UNIMPL = 2,
    C674X_FAULT_BUS = 3,
    C674X_FAULT_IDLE_DEADLOCK = 4,
    C674X_FAULT_PRIVILEGE = 5,
    C674X_FAULT_FLASH_WRITE = 6,
    C674X_FAULT_DECODE = 7,
    C674X_FAULT_PIPELINE = 8
};

/* Control register indices (stored in cpu->ctrl[0..31]; unified slot = 64 + idx) */
enum c674x_ctrl_reg {
    C674X_CTRL_AMR = 0,
    C674X_CTRL_CSR = 1,
    C674X_CTRL_GFPGFR = 2,
    C674X_CTRL_ICR = 3,
    C674X_CTRL_IER = 4,
    C674X_CTRL_IFR = 5,
    C674X_CTRL_IRP = 6,
    C674X_CTRL_ISR = 7,
    C674X_CTRL_ISTP = 8,
    C674X_CTRL_NRP = 9,
    C674X_CTRL_PCE1 = 10,
    C674X_CTRL_DIER = 11,
    C674X_CTRL_DNUM = 12,
    C674X_CTRL_ECR = 13,
    C674X_CTRL_EFR = 14,
    C674X_CTRL_GPLYA = 15,
    C674X_CTRL_GPLYB = 16,
    C674X_CTRL_IERR = 17,
    C674X_CTRL_ILC = 18,
    C674X_CTRL_ITSR = 19,
    C674X_CTRL_NTSR = 20,
    C674X_CTRL_REP = 21,
    C674X_CTRL_RILC = 22,
    C674X_CTRL_SSR = 23,
    C674X_CTRL_TSCL = 24,
    C674X_CTRL_TSCH = 25,
    C674X_CTRL_TSR = 26,
    C674X_CTRL_FADCR = 27,
    C674X_CTRL_FAUCR = 28,
    C674X_CTRL_FMCR = 29
};

/* Unified register slot numbering:
 *   0..31  : A0..A31
 *   32..63 : B0..B31
 *   64..95 : control registers (C674X_CTRL_BASE + C674X_CTRL_*)
 *   96     : pipelined ILC (updated 4 cycles after MVC -> ILC)
 *   97     : pipelined RILC (updated 4 cycles after MVC -> RILC)
 */
#define C674X_REG_A(n)      ((uint8_t)((n) & 31u))
#define C674X_REG_B(n)      ((uint8_t)(32u + ((n) & 31u)))
#define C674X_CTRL_BASE     64u
#define C674X_REG_PIPE_ILC  96u
#define C674X_REG_PIPE_RILC 97u

/* Unit bitmasks matching SPMASK/SPMASKR encoding (SPRUFE8B Figure H-8):
 *   bits 0..1: L1, L2
 *   bits 2..3: S1, S2
 *   bits 4..5: D1, D2
 *   bits 6..7: M1, M2
 */
#define C674X_UNIT_L1 0x01u
#define C674X_UNIT_L2 0x02u
#define C674X_UNIT_S1 0x04u
#define C674X_UNIT_S2 0x08u
#define C674X_UNIT_D1 0x10u
#define C674X_UNIT_D2 0x20u
#define C674X_UNIT_M1 0x40u
#define C674X_UNIT_M2 0x80u

/* Pipeline / buffer capacities */
#define C674X_WB_RING_SIZE   16u
#define C674X_WB_RING_MASK   15u
#define C674X_WB_SLOT_CAP    24u
#define C674X_BR_QUEUE_CAP   8u
#define C674X_DEFERRED_CAP   8u
#define C674X_LOOP_MAX_CYC   48u /* Keep 48 even on __wasm__ (stock SPLOOP has dynlen=36) */
#define C674X_LOOP_MAX_OPS   8u
#define C674X_LOOP_MAX_II    16u
#if defined(__wasm__)
#define C674X_LOOP_STEADY_CAP 24u
#define C674X_LOOP_COLD_CAP  32u
#define C674X_SPLOOP_CACHE_CAP 16u
#else
#define C674X_LOOP_STEADY_CAP 48u
#define C674X_LOOP_COLD_CAP  64u
#define C674X_SPLOOP_CACHE_CAP 32u
#endif

/* Halfword-indexed pre-decoded execute-packet cache capacities (256 KiB L2) */
#define C674X_L2_HW_COUNT    131072u
#if defined(__wasm__)
#define C674X_PKT_POOL_CAP   8192u
#define C674X_OP_POOL_CAP    24576u
#define C674X_COLD_POOL_CAP  2048u
#else
#define C674X_PKT_POOL_CAP   16384u
#define C674X_OP_POOL_CAP    65536u
#define C674X_COLD_POOL_CAP  8192u
#endif
#define C674X_CODE_PG_WORDS  8u /* 512 pages * 512 B = 256 KiB L2 */
#define C674X_MAX_GUARD_PCS  8u

/* Pre-decoded dense operation kinds (shared by interpreter cache & AOT transpiler) */
enum c674x_op_kind {
    C674X_OP_END = 0,
    C674X_OP_SKIP_IF_FALSE,
    C674X_OP_NOP,
    C674X_OP_COLD32,
    C674X_OP_COLD16,
    /* Moves & Immediates */
    C674X_OP_MV,
    C674X_OP_MVK,
    C674X_OP_MVKH,
    /* Integer ALU (E1 -> stack-local bypass buffer) */
    C674X_OP_ADD_RR,
    C674X_OP_ADD_RI,
    C674X_OP_SUB_RR,
    C674X_OP_SUB_IR,
    C674X_OP_AND_RR,
    C674X_OP_AND_RI,
    C674X_OP_ANDN_RR,
    C674X_OP_OR_RR,
    C674X_OP_OR_RI,
    C674X_OP_XOR_RR,
    C674X_OP_XOR_RI,
    C674X_OP_SHL_RI,
    C674X_OP_SHL_RR,
    C674X_OP_SHR_RI,
    C674X_OP_SHR_RR,
    C674X_OP_SHRU_RI,
    C674X_OP_SHRU_RR,
    C674X_OP_EXT_I,
    C674X_OP_EXTU_I,
    C674X_OP_SET_I,
    C674X_OP_CLR_I,
    C674X_OP_CMPEQ_RR,
    C674X_OP_CMPEQ_RI,
    C674X_OP_CMPLT_RR,
    C674X_OP_CMPLT_RI,
    C674X_OP_CMPGT_RR,
    C674X_OP_CMPGT_RI,
    C674X_OP_CMPLTU_RR,
    C674X_OP_CMPLTU_RI,
    C674X_OP_CMPGTU_RR,
    C674X_OP_CMPGTU_RI,
    C674X_OP_ADD2,
    C674X_OP_SUB2,
    C674X_OP_LMBD_I,
    C674X_OP_LMBD_R,
    /* Fast Loads & Stores (inline L2 RAM + MMIO fallback + optional pre/post inc/dec)
     * aux encoding for LD/ST:
     *   bits 1:0 = addr mode: 0 = base + imm (no update), 1 = *--base[imm] (pre-add imm, update),
     *                         2 = *base++[imm] (xfer=base, post-add imm, update)
     *   bit 2    = may use AMR circular addressing (base in A4..A7 or B4..B7)
     */
    C674X_OP_LDW_IMM,
    C674X_OP_LDH_IMM,
    C674X_OP_LDHU_IMM,
    C674X_OP_LDB_IMM,
    C674X_OP_LDBU_IMM,
    C674X_OP_LDDW_IMM,
    C674X_OP_STW_IMM,
    C674X_OP_STH_IMM,
    C674X_OP_STB_IMM,
    C674X_OP_STDW_IMM,
    /* Multiplies */
    C674X_OP_MPY32,
    C674X_OP_MPY,
    C674X_OP_MPYU,
    C674X_OP_MPYH,
    C674X_OP_MPYHL,
    C674X_OP_MPYLH,
    /* Floating-Point (native IEEE-754 fast path when RMODE bits == 0) */
    C674X_OP_ADDSP,
    C674X_OP_SUBSP,
    C674X_OP_MPYSP,
    C674X_OP_MPYSP2DP,
    C674X_OP_SPDP,
    C674X_OP_DPSP,
    C674X_OP_INTSP,
    C674X_OP_INTDP,
    /* Branches */
    C674X_OP_B_IMM,
    C674X_OP_B_REG,
    C674X_OP_CALLP,
    C674X_OP_COUNT
};

/* Pre-decoded operation (16 bytes) for zero-decode fast execution */
struct c674x_op {
    uint8_t op;         /* Dense internal opcode enum */
    uint8_t pred_reg;   /* 0..63 = GPR slot, 0xff = unconditional */
    uint8_t pred_inv;   /* 0 or 1 */
    uint8_t dst;        /* Destination GPR slot (or pair lo) */
    uint8_t src1;       /* Source 1 GPR slot (or shift/bitfield param) */
    uint8_t src2;       /* Source 2 GPR slot (or base ptr / pair lo) */
    uint8_t aux;        /* Mode / scale / side / sub-variant */
    uint8_t unit_bit;   /* C674X_UNIT_* (for SPLOOP masking) */
    uint32_t imm;       /* Pre-computed immediate / branch target / cold index */
    uint32_t addr;      /* Instruction address (or packet_next for CALLP) */
};

struct c674x_cached_pkt {
    uint32_t next_pc;
    uint32_t op_start;
    uint8_t count;
    uint8_t span;
    uint8_t spmask_bits;
    int8_t sploop_idx;       /* Index into cold_insns[] if >= 0? Stored in cold_ctrl_idx */
    int8_t idle_idx;         /* Index within ops[] if >= 0 */
    uint8_t has_ctrl;        /* bit 0: has IDLE, bit 1: has SPLOOP */
    uint16_t cold_ctrl_idx;  /* Index in cache->cold_insns[] for SPLOOP/IDLE descriptor */
};

struct c674x_cpu;

/* Decoded instruction (used both in execute packets and SPLOOP buffer). */
struct c674x_insn {
    uint32_t addr;         /* Instruction address */
    uint32_t raw;          /* Raw 32-bit word (or 16-bit halfword zero-extended) */
    uint32_t packet_next;  /* Next execute-packet PC (needed by CALLP / SWE) */
    uint8_t length;        /* 2 (compact) or 4 (standard) */
    uint8_t is16;          /* 1 if 16-bit compact instruction */
    uint8_t unit_bit;      /* C674X_UNIT_* (0 if no unit) */
    uint8_t span;          /* Execute-packet NOP span (1..9) */
    uint8_t flags;         /* C674X_IF_* bitmask */
    uint8_t hdr_rs;        /* Compact header RS bit */
    uint8_t hdr_dsz;       /* Compact header DSZ field (0..7) */
    uint8_t hdr_br_sat;    /* bit 0: BR, bit 1: SAT, bit 2: PROT, bit 3: hdrpkt */
    uint8_t loop_kind;     /* 0=none, 1=SPLOOP, 2=SPLOOPD, 3=SPLOOPW */
    uint8_t loop_ii;       /* Initiation interval (1..14) */
    uint8_t spkernel_kfstg;/* SPKERNEL encoded fetch delay */
    uint8_t spmask_bits;   /* SPMASK / SPMASKR 8-bit mask */
    int8_t pred_reg;       /* GPR slot for predicate, or -1 if unconditional */
    uint8_t pred_inv;      /* 1 if inverted predicate [!reg] */
    uint8_t ready_cycles;  /* 1, 2 (ADDDP/SUBDP/MPYSPDP/CMP*DP), or 4 (MPYDP) */
    uint8_t late_count;    /* Number of valid entries in late_regs[] (0..4) */
    uint8_t late_regs[4];  /* GPR slots read after E1 for ready_cycles > 1 */
};

/* Speculatively decoded execute packet for static AOT transpilation */
struct c674x_decoded_pkt {
    uint32_t pc;
    uint32_t next_pc;
    uint8_t op_count;
    uint8_t span;
    uint8_t spmask_bits;
    uint8_t has_ctrl;      /* bit 0: has IDLE, bit 1: has SPLOOP */
    uint8_t cold_count;
    uint8_t raw_count;
    uint32_t insn_addrs[8];
    struct c674x_op ops[16];
    struct c674x_insn cold_insns[10];
    struct c674x_insn ctrl_insn;
};

/* Instruction flags */
#define C674X_IF_LOAD      0x01u
#define C674X_IF_STORE     0x02u
#define C674X_IF_IDLE      0x04u
#define C674X_IF_BNOP      0x08u
#define C674X_IF_SPKERNEL  0x10u
#define C674X_IF_SPKERNELR 0x20u
#define C674X_IF_SPMASK    0x40u

struct c674x_wb_slot {
    uint8_t reg[C674X_WB_SLOT_CAP];
    uint32_t val[C674X_WB_SLOT_CAP];
    uint32_t mask[C674X_WB_SLOT_CAP];
    uint8_t count;
    uint8_t has_slow;
};

struct c674x_deferred_eval {
    struct c674x_insn insn;
    uint64_t issue_cycle;
    uint64_t eval_cycle;
    uint32_t snap_gpr[64];
    uint8_t active;
};

struct c674x_loop_cycle {
    struct c674x_insn ops[C674X_LOOP_MAX_OPS];
    struct c674x_op compiled[C674X_LOOP_MAX_OPS];
    uint8_t count;
    uint8_t mask;
};

struct c674x_sploop_tpl {
    uint32_t body_start_pc;
    uint32_t post_body_pc;
    int32_t fetch_delay;
    uint8_t valid;
    uint8_t ii;
    uint8_t immediate_reload;
    uint8_t dynlen;
    uint8_t steady_ready;
    uint8_t loop_cold_count;
    uint8_t steady_count[C674X_LOOP_MAX_II];
    struct c674x_op steady_ops[C674X_LOOP_MAX_II][C674X_LOOP_STEADY_CAP];
    struct c674x_insn loop_cold[C674X_LOOP_COLD_CAP];
    struct c674x_loop_cycle cycles[C674X_LOOP_MAX_CYC];
};

struct c674x_pkt_cache {
    uint16_t pkt_idx[C674X_L2_HW_COUNT]; /* 0xffff = empty */
    uint64_t code_page_mask[C674X_CODE_PG_WORDS];
    uint32_t pkt_count;
    uint32_t op_count;
    uint32_t cold_count;
    uint32_t sploop_tpl_count;
    struct c674x_cached_pkt pkts[C674X_PKT_POOL_CAP];
    struct c674x_op ops[C674X_OP_POOL_CAP];
    struct c674x_insn cold_insns[C674X_COLD_POOL_CAP];
    struct c674x_sploop_tpl sploop_tpls[C674X_SPLOOP_CACHE_CAP];
};

struct c674x_active_loop {
    uint8_t active;
    uint8_t kind;             /* 1=SPLOOP, 2=SPLOOPD, 3=SPLOOPW */
    uint8_t ii;               /* 1..14 */
    int8_t pred_reg;
    uint8_t pred_inv;
    uint8_t immediate_reload;
    uint8_t initially_zero;
    uint8_t post_body_started;
    uint8_t dynlen;           /* Number of loop source cycles (1..48) */
    uint8_t steady_ready;     /* 1 when flattened steady_ops[] is valid */
    uint8_t ph;               /* Current phase t % ii (maintained without division) */
    uint32_t post_body_pc;
    int32_t fetch_delay;
    int32_t t;
    uint32_t ilc;
    int32_t final_iteration;
    int32_t drain_end;
    int32_t first_post_body_cycle;
    uint32_t post_body_nop_remaining;
    const struct c674x_sploop_tpl *tpl;
    struct c674x_sploop_tpl inline_tpl;
};

struct c674x_bus {
    void *ctx;
    uint64_t (*mmio_read)(void *ctx, uint32_t addr, unsigned size);
    void (*mmio_write)(void *ctx, uint32_t addr, unsigned size, uint64_t val);
    /* Direct backing buffer for fast L2 RAM reads, writes, and instruction fetch */
    uint8_t *l2_ram;
    uint32_t l2_base;
    uint32_t l2_size;
    /* Optional L2 RAM write observer (called BEFORE updating l2_ram; NULL disables).
     * If either watch range has hi > lo, only called for writes overlapping one of
     * [watch_write_lo, watch_write_hi) or [watch_write2_lo, watch_write2_hi).
     * If both ranges have hi <= lo, called for all L2 RAM writes. */
    void (*on_l2_write)(void *ctx, uint32_t addr, unsigned size, uint64_t val);
    uint32_t watch_write_lo;
    uint32_t watch_write_hi;
    uint32_t watch_write2_lo;
    uint32_t watch_write2_hi;
    /* Optional interrupt acceptance and B.S2 IRP return notifications (NULL disables) */
    void (*on_irq_accept)(void *ctx, unsigned irq_num);
    void (*on_irq_return)(void *ctx);
    /* Optional guarded-PC entry callback (called before executing a PC in cpu->guard_pcs) */
    void (*on_guard_pc)(void *ctx, uint32_t pc);
};

struct c674x_cpu {
    uint32_t gpr[64];         /* 0..31 = A0..A31, 32..63 = B0..B31 */
    uint32_t ctrl[32];        /* Control registers */
    uint32_t pipe_ilc;        /* Delayed loop counter (4 cycles after MVC->ILC) */
    uint32_t pipe_rilc;       /* Delayed reload counter (4 cycles after MVC->RILC) */
    uint32_t pc;              /* Current execute-packet PC */
    uint64_t cycle;           /* Total elapsed CPU cycles */
    uint64_t active_cycles;   /* Non-IDLE active cycles */
    uint64_t idle_cycles;     /* Cycles spent in IDLE */
    uint64_t packets_executed;/* Total execute packets issued */
    uint32_t nop_remaining;   /* Remaining multi-cycle NOP / CALLP / BNOP / PROT stalls */
    uint8_t tsc_enabled;      /* Set on MVC -> TSCL */
    uint32_t tsc_high_latch;  /* Latched TSCH on TSCL read */
    uint32_t link_addr;       /* LL/SL/CMTL monitor address */
    uint8_t link_valid;       /* LL/SL/CMTL monitor valid flag */

    uint8_t status;           /* Last enum c674x_status */
    uint8_t in_idle;          /* Non-zero when halted by IDLE awaiting wake */
    uint32_t fault_pc;        /* PC of faulting instruction */
    uint32_t fault_opcode;    /* Raw opcode word/halfword of faulting instruction */
    uint32_t fault_addr;      /* Associated memory address (if bus/flash/privilege fault) */
    uint64_t gie_enabled_cycle; /* First cycle GIE transitioned 0->1, or UINT64_MAX */

    /* Optional PC watchpoint (for reached_dsp_main tracking) & breakpoint */
    uint32_t watch_pc;
    int64_t watch_pc_cycle;
    uint8_t watch_pc_hit;
    uint8_t stop_on_breakpoint;
    uint32_t breakpoint_pc;

    /* Optional guarded PC trap list (e.g. DVS NOR flash writer entrypoints) */
    uint32_t guard_pcs[C674X_MAX_GUARD_PCS];
    uint32_t guard_pc_min;
    uint32_t guard_pc_max;
    uint8_t guard_pc_count;

    /* Live cycle stop limit for c674x_run_cycles (peripherals may lower it dynamically) */
    uint64_t run_limit;

    /* 16-slot cycle-indexed register writeback ring + bitmask */
    struct c674x_wb_slot wb[C674X_WB_RING_SIZE];
    uint16_t wb_mask;
    uint16_t wb_slow_mask;
    uint32_t total_pending_wb;

    /* Deferred DP evaluation slots (late-read hazards) */
    struct c674x_deferred_eval deferred[C674X_DEFERRED_CAP];
    uint8_t deferred_count;

    /* 8-slot branch delay queue (5 delay slots -> lands at cycle + 6) */
    uint64_t br_cycle[C674X_BR_QUEUE_CAP];
    uint32_t br_target[C674X_BR_QUEUE_CAP];
    uint8_t br_count;

    /* Active SPLOOP / SPLOOPD / SPLOOPW loop buffer */
    struct c674x_active_loop loop;

    /* Optional halfword-indexed pre-decoded packet cache (NULL disables) */
    struct c674x_pkt_cache *cache;

    /* Optional Tier 3 static AOT accelerator hooks (NULL when disabled or on wasm32).
     * aot_run returns -1 to request a single-cycle interpreter fallback, or a
     * c674x_status value (C674X_OK / C674X_IDLE / C674X_FAULT_*) to return. */
    uint64_t aot_code_page_mask[C674X_CODE_PG_WORDS];
    const uint64_t *aot_pkt_hw_mask;
    void *aot_ctx;
    int (*aot_run)(struct c674x_cpu *cpu, uint64_t cycle_limit);
    void (*aot_invalidate)(struct c674x_cpu *cpu);
    void (*aot_check_l2_write)(struct c674x_cpu *cpu, uint32_t off, uint32_t size);

    /* Memory & peripheral bus */
    struct c674x_bus bus;
};

/* Lifecycle */
void c674x_init(struct c674x_cpu *cpu, struct c674x_bus bus);
void c674x_reset(struct c674x_cpu *cpu);

/* Pre-decoded packet cache attachment & invalidation */
void c674x_attach_cache(struct c674x_cpu *cpu, struct c674x_pkt_cache *cache);
void c674x_cache_invalidate(struct c674x_cpu *cpu);

/* Register access (applies CSR.GIE <-> TSR.GIE mirroring and ICR/ISR side effects) */
uint32_t c674x_read_reg32(const struct c674x_cpu *cpu, uint8_t slot);
void c674x_write_reg32(struct c674x_cpu *cpu, uint8_t slot, uint32_t val, uint32_t mask);

/* Raise a maskable CPU interrupt (n = 4..15) in IFR and clear in_idle if unmasked */
void c674x_irq(struct c674x_cpu *cpu, unsigned irq_num);

/* Record a fault from a bus/peripheral callback (e.g., PDCCMD privilege or EMIFA flash guard) */
void c674x_set_fault(struct c674x_cpu *cpu, enum c674x_status status, uint32_t addr);

/* Configure optional guarded PCs (pass count=0 to disable). */
void c674x_set_guard_pcs(struct c674x_cpu *cpu, const uint32_t *pcs, unsigned count);

/* Commit all writebacks scheduled for cpu->cycle (useful after breakpoint stops in tests) */
void c674x_commit_writebacks(struct c674x_cpu *cpu);

/* Drain all in-flight pipeline writebacks & deferred DP evals */
void c674x_drain_pipeline(struct c674x_cpu *cpu);

/* Execute one CPU cycle.
 * Returns C674X_OK on normal advance, C674X_IDLE when an IDLE instruction halts
 * the core (caller should advance clock/peripherals and wake via IFR/c674x_irq),
 * or a C674X_FAULT_* code on any fail-closed fault.
 */
int c674x_step_cycle(struct c674x_cpu *cpu);

/* Batch-execute cycles until cpu->cycle >= cpu->run_limit (initialized to
 * cycle_limit; peripheral callbacks may lower cpu->run_limit dynamically),
 * breakpoint_pc is reached, IDLE halts the core, or a fault occurs.
 */
int c674x_run_cycles(struct c674x_cpu *cpu, uint64_t cycle_limit);

/* Speculative packet and SPLOOP decode helpers for static AOT transpilation.
 * Neither mutates cpu execution state or raises faults on invalid code. */
int c674x_decode_packet_ops(struct c674x_cpu *cpu, uint32_t pc, struct c674x_decoded_pkt *out);
int c674x_decode_sploop_tpl(struct c674x_cpu *cpu,
                            const struct c674x_insn *sl,
                            uint32_t body_start_pc,
                            struct c674x_sploop_tpl *tpl);

/* Runtime helpers exported by the freestanding core for AOT-compiled modules. */
void c674x_rt_exec_cold32(struct c674x_cpu *cpu, const struct c674x_insn *ci);
void c674x_rt_exec_cold16(struct c674x_cpu *cpu, const struct c674x_insn *ci);
int c674x_rt_handle_ctrl(struct c674x_cpu *cpu,
                         uint8_t has_ctrl,
                         const struct c674x_insn *ctrl_ci,
                         uint32_t next_pc,
                         uint8_t span);
void c674x_rt_accept_irq(struct c674x_cpu *cpu, unsigned irq_num);
void c674x_rt_fp_slow_sp(struct c674x_cpu *cpu,
                         uint8_t op_kind,
                         uint32_t a,
                         uint32_t b,
                         uint8_t dst,
                         uint8_t aux);
void c674x_rt_fp_slow_dpsp(struct c674x_cpu *cpu, uint64_t raw, uint8_t dst, uint8_t aux);
void c674x_rt_check_l2_write(struct c674x_cpu *cpu, uint32_t off, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif /* FT891SIM_C674X_H */
