/* Clean-room MIT C99 TMS320C674x CPU core implementation.
 *
 * Implements C674x VLIW execute packets, C64x+ 16-bit compact packets (CPKT),
 * cycle-accurate E1..E10 register writeback ring, split DP writebacks and
 * late-read deferral, 5-delay-slot branch queue, B IRP / B NRP, DINT / RINT,
 * MVC with CSR.GIE <-> TSR.GIE mirroring, SPLOOP / SPLOOPD / SPLOOPW loop
 * buffer, IDLE deadlock check, AMR circular addressing, and IEEE-754 SP/DP FP.
 *
 * Zero OS/libc runtime dependencies (freestanding C99).
 */
#include "c674x.h"

#if defined(__GNUC__) || defined(__clang__)
#define C674X_LIKELY(x)   __builtin_expect(!!(x), 1)
#define C674X_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define C674X_NOINLINE    __attribute__((noinline))
#else
#define C674X_LIKELY(x)   (x)
#define C674X_UNLIKELY(x) (x)
#define C674X_NOINLINE
#endif

#ifndef C674X_USE_COMPUTED_GOTO
#if (defined(__GNUC__) || defined(__clang__)) && !defined(__wasm__)
#define C674X_USE_COMPUTED_GOTO 1
#else
#define C674X_USE_COMPUTED_GOTO 0
#endif
#endif

/* ---- Bitfield & IEEE-754 bit-cast helpers (freestanding C99) ---- */

static inline uint32_t bits_u32(uint32_t v, unsigned lo, unsigned width)
{
    return (v >> lo) & ((1u << width) - 1u);
}

static inline int32_t sext32(uint32_t v, unsigned width)
{
    unsigned shift = 32u - width;
    return (int32_t)(v << shift) >> shift;
}

static inline int64_t sext40(uint64_t v)
{
    return (int64_t)(v << 24) >> 24;
}

static inline uint32_t f32_to_u32(float f)
{
    union { float f; uint32_t u; } x;
    x.f = f;
    return x.u;
}

static inline float u32_to_f32(uint32_t u)
{
    union { float f; uint32_t u; } x;
    x.u = u;
    return x.f;
}

static inline uint64_t f64_to_u64(double d)
{
    union { double d; uint64_t u; } x;
    x.d = d;
    return x.u;
}

static inline double u64_to_f64(uint64_t u)
{
    union { double d; uint64_t u; } x;
    x.u = u;
    return x.d;
}

static inline uint32_t clz32(uint32_t v)
{
    uint32_t n = 0u;
    if (v == 0u) return 32u;
    if ((v & 0xffff0000u) == 0u) { n += 16u; v <<= 16; }
    if ((v & 0xff000000u) == 0u) { n += 8u;  v <<= 8; }
    if ((v & 0xf0000000u) == 0u) { n += 4u;  v <<= 4; }
    if ((v & 0xc0000000u) == 0u) { n += 2u;  v <<= 2; }
    if ((v & 0x80000000u) == 0u) { n += 1u; }
    return n;
}

static inline uint32_t ctz32(uint32_t v)
{
    uint32_t n = 0u;
    if (v == 0u) return 32u;
    if ((v & 0x0000ffffu) == 0u) { n += 16u; v >>= 16; }
    if ((v & 0x000000ffu) == 0u) { n += 8u;  v >>= 8; }
    if ((v & 0x0000000fu) == 0u) { n += 4u;  v >>= 4; }
    if ((v & 0x00000003u) == 0u) { n += 2u;  v >>= 2; }
    if ((v & 0x00000001u) == 0u) { n += 1u; }
    return n;
}

/* Freestanding IEEE-754 double-precision square root (positive finite input).
 * Uses exact binary-exponent halving + 6 Newton-Raphson iterations to full 53-bit precision. */
static double c674x_sqrt_dp(double x)
{
    uint64_t bits;
    int exp;
    double y;
    unsigned i;

    if (x <= 0.0) return 0.0;
    bits = f64_to_u64(x);
    exp = (int)((bits >> 52) & 0x7ffu) - 1023;
    /* Seed with half the exponent and mantissa ~1.0 */
    y = u64_to_f64(((uint64_t)((exp >> 1) + 1023) << 52) | ((bits & 0x000fffffffffffffULL) >> 1));
    if (y <= 0.0) y = 1.0;
    for (i = 0u; i < 8u; ++i) {
        y = 0.5 * (y + x / y);
    }
    return y;
}

/* ---- Fault & Lifecycle ---- */

void c674x_set_fault(struct c674x_cpu *cpu, enum c674x_status status, uint32_t addr)
{
    if (cpu->status == C674X_OK || cpu->status == C674X_IDLE) {
        cpu->status = (uint8_t)status;
        cpu->fault_pc = cpu->pc;
        cpu->fault_addr = addr;
    }
}

static void fault_insn(struct c674x_cpu *cpu, enum c674x_status status,
                       uint32_t pc, uint32_t opcode, uint32_t addr)
{
    if (cpu->status == C674X_OK || cpu->status == C674X_IDLE) {
        cpu->status = (uint8_t)status;
        cpu->fault_pc = pc;
        cpu->fault_opcode = opcode;
        cpu->fault_addr = addr;
    }
}

void c674x_set_guard_pcs(struct c674x_cpu *cpu, const uint32_t *pcs, unsigned count)
{
    unsigned i;
    if (count > C674X_MAX_GUARD_PCS) count = C674X_MAX_GUARD_PCS;
    cpu->guard_pc_count = (uint8_t)count;
    if (count == 0u || pcs == NULL) {
        cpu->guard_pc_count = 0u;
        cpu->guard_pc_min = 0xffffffffu;
        cpu->guard_pc_max = 0u;
        return;
    }
    cpu->guard_pc_min = pcs[0];
    cpu->guard_pc_max = pcs[0];
    for (i = 0u; i < count; ++i) {
        cpu->guard_pcs[i] = pcs[i];
        if (pcs[i] < cpu->guard_pc_min) cpu->guard_pc_min = pcs[i];
        if (pcs[i] > cpu->guard_pc_max) cpu->guard_pc_max = pcs[i];
    }
}

void c674x_init(struct c674x_cpu *cpu, struct c674x_bus bus)
{
    uint8_t *p = (uint8_t *)cpu;
    size_t i;
    for (i = 0u; i < sizeof(*cpu); ++i) p[i] = 0u;
    cpu->bus = bus;
    c674x_reset(cpu);
}

void c674x_reset(struct c674x_cpu *cpu)
{
    unsigned i;
    for (i = 0u; i < 64u; ++i) cpu->gpr[i] = 0u;
    for (i = 0u; i < 32u; ++i) cpu->ctrl[i] = 0u;
    cpu->ctrl[C674X_CTRL_CSR] = 0x00000100u; /* EN=1 (little-endian), GIE=0 */
    cpu->ctrl[C674X_CTRL_IER] = 1u;          /* Reset bit */
    cpu->ctrl[C674X_CTRL_ISTP] = cpu->bus.l2_base;
    cpu->ctrl[C674X_CTRL_TSR] = 0u;          /* CXM=0 (Supervisor), GIE=0 */
    cpu->pipe_ilc = 0u;
    cpu->pipe_rilc = 0u;
    cpu->pc = cpu->bus.l2_base;
    cpu->cycle = 0u;
    cpu->active_cycles = 0u;
    cpu->idle_cycles = 0u;
    cpu->packets_executed = 0u;
    cpu->nop_remaining = 0u;
    cpu->tsc_enabled = 0u;
    cpu->tsc_high_latch = 0u;
    cpu->link_addr = 0xffffffffu;
    cpu->link_valid = 0u;
    cpu->status = C674X_OK;
    cpu->in_idle = 0u;
    cpu->fault_pc = 0u;
    cpu->fault_opcode = 0u;
    cpu->fault_addr = 0u;
    cpu->gie_enabled_cycle = UINT64_MAX;
    cpu->watch_pc_cycle = -1;
    cpu->watch_pc_hit = 0u;
    cpu->guard_pc_min = 0xffffffffu;
    cpu->guard_pc_max = 0u;
    cpu->guard_pc_count = 0u;
    cpu->run_limit = 0u;
    for (i = 0u; i < C674X_WB_RING_SIZE; ++i) {
        cpu->wb[i].count = 0u;
        cpu->wb[i].has_slow = 0u;
    }
    cpu->wb_mask = 0u;
    cpu->wb_slow_mask = 0u;
    cpu->total_pending_wb = 0u;
    for (i = 0u; i < C674X_DEFERRED_CAP; ++i) cpu->deferred[i].active = 0u;
    cpu->deferred_count = 0u;
    cpu->br_count = 0u;
    cpu->loop.active = 0u;
    if (cpu->cache != NULL) {
        c674x_cache_invalidate(cpu);
    } else if (cpu->aot_invalidate != NULL) {
        cpu->aot_invalidate(cpu);
    }
}

static void cache_invalidate_pkt_only(struct c674x_cpu *cpu)
{
    struct c674x_pkt_cache *cache = cpu->cache;
    uint32_t i;
    if (cache == NULL) return;
    for (i = 0u; i < C674X_L2_HW_COUNT; ++i) cache->pkt_idx[i] = 0xffffu;
    for (i = 0u; i < C674X_CODE_PG_WORDS; ++i) cache->code_page_mask[i] = 0ULL;
    cache->pkt_count = 0u;
    cache->op_count = 0u;
    cache->cold_count = 0u;
    cache->sploop_tpl_count = 0u;
    for (i = 0u; i < C674X_SPLOOP_CACHE_CAP; ++i) cache->sploop_tpls[i].valid = 0u;
}

void c674x_cache_invalidate(struct c674x_cpu *cpu)
{
    if (cpu->aot_invalidate != NULL) {
        cpu->aot_invalidate(cpu);
    }
    cache_invalidate_pkt_only(cpu);
}

void c674x_attach_cache(struct c674x_cpu *cpu, struct c674x_pkt_cache *cache)
{
    cpu->cache = cache;
    if (cache != NULL) {
        c674x_cache_invalidate(cpu);
    }
}

/* ---- Register Access & Writeback Ring ---- */

uint32_t c674x_read_reg32(const struct c674x_cpu *cpu, uint8_t slot)
{
    if (slot < 64u) return cpu->gpr[slot];
    if (slot < C674X_CTRL_BASE + 32u) {
        uint8_t c = (uint8_t)(slot - C674X_CTRL_BASE);
        if (c == C674X_CTRL_PCE1) return cpu->pc;
        return cpu->ctrl[c];
    }
    if (slot == C674X_REG_PIPE_ILC) return cpu->pipe_ilc;
    if (slot == C674X_REG_PIPE_RILC) return cpu->pipe_rilc;
    return 0u;
}

void c674x_write_reg32(struct c674x_cpu *cpu, uint8_t slot, uint32_t val, uint32_t mask)
{
    if (slot < 64u) {
        cpu->gpr[slot] = (mask == 0xffffffffu)
            ? val
            : ((cpu->gpr[slot] & ~mask) | (val & mask));
        return;
    }
    if (slot < C674X_CTRL_BASE + 32u) {
        uint8_t c = (uint8_t)(slot - C674X_CTRL_BASE);
        uint32_t updated;
        if (c == C674X_CTRL_ICR) {
            cpu->ctrl[C674X_CTRL_IFR] &= ~(val & 0xfff0u);
            return;
        }
        if (c == C674X_CTRL_ISR) {
            cpu->ctrl[C674X_CTRL_IFR] |= (val & 0xfff0u);
            return;
        }
        if (c == C674X_CTRL_ECR) {
            cpu->ctrl[C674X_CTRL_EFR] &= ~(val & 0xc0000003u);
            return;
        }
        updated = (mask == 0xffffffffu)
            ? val
            : ((cpu->ctrl[c] & ~mask) | (val & mask));
        cpu->ctrl[c] = updated;
        /* Mirror CSR.GIE (bit 0) <-> TSR.GIE (bit 0) */
        if (c == C674X_CTRL_CSR) {
            cpu->ctrl[C674X_CTRL_TSR] = (cpu->ctrl[C674X_CTRL_TSR] & ~1u) | (updated & 1u);
            if ((updated & 1u) != 0u && cpu->gie_enabled_cycle == UINT64_MAX) {
                cpu->gie_enabled_cycle = cpu->cycle;
            }
        } else if (c == C674X_CTRL_TSR) {
            cpu->ctrl[C674X_CTRL_CSR] = (cpu->ctrl[C674X_CTRL_CSR] & ~1u) | (updated & 1u);
            if ((updated & 1u) != 0u && cpu->gie_enabled_cycle == UINT64_MAX) {
                cpu->gie_enabled_cycle = cpu->cycle;
            }
        }
        return;
    }
    if (slot == C674X_REG_PIPE_ILC) {
        cpu->pipe_ilc = val;
    } else if (slot == C674X_REG_PIPE_RILC) {
        cpu->pipe_rilc = val;
    }
}

static void schedule_write(struct c674x_cpu *cpu, unsigned delta,
                           uint8_t slot, uint32_t val, uint32_t mask)
{
    uint32_t ring_idx;
    struct c674x_wb_slot *s;

    if (delta == 0u) {
        c674x_write_reg32(cpu, slot, val, mask);
        return;
    }
    ring_idx = (uint32_t)((cpu->cycle + (uint64_t)delta) & C674X_WB_RING_MASK);
    s = &cpu->wb[ring_idx];
    if (s->count >= C674X_WB_SLOT_CAP) {
        c674x_set_fault(cpu, C674X_FAULT_PIPELINE, cpu->pc);
        return;
    }
    if (slot >= 64u || mask != 0xffffffffu) {
        if (!s->has_slow) {
            uint8_t k;
            for (k = 0u; k < s->count; ++k) s->mask[k] = 0xffffffffu;
            s->has_slow = 1u;
        }
        /* Only flag wb_slow_mask for control writes that can alter AOT mode or IRQ readiness */
        if (slot == (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_CSR)
            || slot == (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_IER)
            || slot == (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_IFR)
            || slot == (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_AMR)
            || (slot == (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_FADCR) && (mask & 0x06000600u) != 0u)
            || (slot == (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_FMCR) && (mask & 0x06000600u) != 0u)) {
            cpu->wb_slow_mask |= (uint16_t)(1u << ring_idx);
        }
    }
    s->reg[s->count] = slot;
    s->val[s->count] = val;
    if (s->has_slow) s->mask[s->count] = mask;
    s->count++;
    cpu->wb_mask |= (uint16_t)(1u << ring_idx);
    cpu->total_pending_wb++;
}

static void schedule_write_pair(struct c674x_cpu *cpu, unsigned delay_lo, unsigned delay_hi,
                                uint8_t even_slot, uint64_t val)
{
    schedule_write(cpu, delay_lo, even_slot, (uint32_t)val, 0xffffffffu);
    schedule_write(cpu, delay_hi, (uint8_t)(even_slot + 1u), (uint32_t)(val >> 32), 0xffffffffu);
}

static void schedule_or_ctrl(struct c674x_cpu *cpu, unsigned delta, uint8_t ctrl_idx, uint32_t bits)
{
    if (bits == 0u) return;
    /* Set only the new bits using mask == bits so parallel updates on opposite sides compose! */
    schedule_write(cpu, delta, (uint8_t)(C674X_CTRL_BASE + ctrl_idx), bits, bits);
}

static inline void schedule_gpr_write(struct c674x_cpu *cpu, unsigned delta,
                                      uint8_t slot, uint32_t val)
{
    uint32_t ring_idx = (uint32_t)((cpu->cycle + (uint64_t)delta) & C674X_WB_RING_MASK);
    struct c674x_wb_slot *s = &cpu->wb[ring_idx];
    uint8_t cnt = s->count;
    if (C674X_UNLIKELY(cnt >= C674X_WB_SLOT_CAP)) {
        c674x_set_fault(cpu, C674X_FAULT_PIPELINE, cpu->pc);
        return;
    }
    s->reg[cnt] = slot;
    s->val[cnt] = val;
    if (C674X_UNLIKELY(s->has_slow)) s->mask[cnt] = 0xffffffffu;
    s->count = (uint8_t)(cnt + 1u);
    cpu->wb_mask |= (uint16_t)(1u << ring_idx);
    cpu->total_pending_wb++;
}

static inline void commit_wb_fast(struct c674x_cpu *cpu)
{
    uint32_t ring_idx = (uint32_t)(cpu->cycle & C674X_WB_RING_MASK);
    uint16_t bit = (uint16_t)(1u << ring_idx);
    struct c674x_wb_slot *s;
    uint8_t n, i;

    if (C674X_LIKELY((cpu->wb_mask & bit) == 0u)) return;
    s = &cpu->wb[ring_idx];
    n = s->count;
    if (C674X_LIKELY(!s->has_slow)) {
        for (i = 0u; i < n; ++i) {
            cpu->gpr[s->reg[i]] = s->val[i];
        }
    } else {
        for (i = 0u; i < n; ++i) {
            uint8_t r = s->reg[i];
            uint32_t m = s->mask[i];
            if (C674X_LIKELY(r < 64u && m == 0xffffffffu)) {
                cpu->gpr[r] = s->val[i];
            } else {
                c674x_write_reg32(cpu, r, s->val[i], m);
            }
        }
        s->has_slow = 0u;
        cpu->wb_slow_mask &= (uint16_t)~bit;
    }
    s->count = 0u;
    cpu->wb_mask &= (uint16_t)~bit;
    cpu->total_pending_wb -= n;
}

void c674x_commit_writebacks(struct c674x_cpu *cpu)
{
    commit_wb_fast(cpu);
}

static int has_pending_write_to(const struct c674x_cpu *cpu, uint8_t slot, unsigned max_delta)
{
    unsigned d;
    if (cpu->total_pending_wb == 0u) return 0;
    for (d = 1u; d <= max_delta; ++d) {
        uint32_t ring_idx = (uint32_t)((cpu->cycle + (uint64_t)d) & C674X_WB_RING_MASK);
        const struct c674x_wb_slot *s = &cpu->wb[ring_idx];
        uint8_t i;
        for (i = 0u; i < s->count; ++i) {
            if (s->reg[i] == slot) return 1;
        }
    }
    return 0;
}

static void schedule_branch(struct c674x_cpu *cpu, uint32_t target_pc)
{
    if (cpu->br_count >= C674X_BR_QUEUE_CAP) {
        c674x_set_fault(cpu, C674X_FAULT_PIPELINE, target_pc);
        return;
    }
    cpu->br_cycle[cpu->br_count] = cpu->cycle + 6u;
    cpu->br_target[cpu->br_count] = target_pc;
    cpu->br_count++;
}

void c674x_irq(struct c674x_cpu *cpu, unsigned irq_num)
{
    if (irq_num < 4u || irq_num >= 16u) return;
    cpu->ctrl[C674X_CTRL_IFR] |= (1u << irq_num);
    if (cpu->in_idle && (cpu->ctrl[C674X_CTRL_IFR] & cpu->ctrl[C674X_CTRL_IER] & 0xfff0u) != 0u) {
        cpu->in_idle = 0u;
        if (cpu->status == C674X_IDLE) cpu->status = C674X_OK;
    }
}

/* ---- Memory Access (Fast L2 RAM + MMIO Bus) ---- */

static inline int in_l2(const struct c674x_cpu *cpu, uint32_t addr, uint32_t size)
{
    uint32_t off;
    if (cpu->bus.l2_ram == NULL || addr < cpu->bus.l2_base) return 0;
    off = addr - cpu->bus.l2_base;
    return (off <= cpu->bus.l2_size) && (size <= cpu->bus.l2_size - off);
}

static inline uint32_t read_l2_u32(const struct c674x_cpu *cpu, uint32_t addr)
{
    const uint8_t *p = cpu->bus.l2_ram + (addr - cpu->bus.l2_base);
    return (uint32_t)p[0]
        | ((uint32_t)p[1] << 8)
        | ((uint32_t)p[2] << 16)
        | ((uint32_t)p[3] << 24);
}

static uint64_t mem_read(struct c674x_cpu *cpu, uint32_t addr, unsigned size)
{
    if (in_l2(cpu, addr, (uint32_t)size)) {
        const uint8_t *p = cpu->bus.l2_ram + (addr - cpu->bus.l2_base);
        if (size == 4u) {
            return (uint64_t)((uint32_t)p[0]
                | ((uint32_t)p[1] << 8)
                | ((uint32_t)p[2] << 16)
                | ((uint32_t)p[3] << 24));
        }
        if (size == 2u) {
            return (uint64_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
        }
        if (size == 1u) {
            return (uint64_t)p[0];
        }
        if (size == 8u) {
            uint64_t lo = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
                | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
            uint64_t hi = (uint32_t)p[4] | ((uint32_t)p[5] << 8)
                | ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
            return (hi << 32) | lo;
        }
    }
    if (cpu->bus.mmio_read != NULL) {
        return cpu->bus.mmio_read(cpu->bus.ctx, addr, size);
    }
    return 0u;
}

static inline void cache_check_l2_write(struct c674x_cpu *cpu, uint32_t off, uint32_t size)
{
    struct c674x_pkt_cache *cache = cpu->cache;
    uint32_t pg0 = off >> 9;
    uint32_t pg1 = (off + size - 1u) >> 9;
    if (C674X_LIKELY(cache != NULL)) {
        if (C674X_UNLIKELY((pg0 < 512u && (cache->code_page_mask[pg0 >> 6] & (1ULL << (pg0 & 63u))) != 0ULL) ||
                           (pg1 != pg0 && pg1 < 512u && (cache->code_page_mask[pg1 >> 6] & (1ULL << (pg1 & 63u))) != 0ULL))) {
            cache_invalidate_pkt_only(cpu);
        }
    }
    if (C674X_UNLIKELY(cpu->aot_check_l2_write != NULL)) {
        if (C674X_UNLIKELY((pg0 < 512u && (cpu->aot_code_page_mask[pg0 >> 6] & (1ULL << (pg0 & 63u))) != 0ULL) ||
                           (pg1 != pg0 && pg1 < 512u && (cpu->aot_code_page_mask[pg1 >> 6] & (1ULL << (pg1 & 63u))) != 0ULL))) {
            cpu->aot_check_l2_write(cpu, off, size);
        }
    }
}

static inline int l2_write_watched(const struct c674x_bus *bus, uint32_t addr, uint32_t size)
{
    int has1 = (bus->watch_write_hi > bus->watch_write_lo);
    int has2 = (bus->watch_write2_hi > bus->watch_write2_lo);
    if (!has1 && !has2) return 1;
    if (has1 && addr < bus->watch_write_hi && addr + size > bus->watch_write_lo) return 1;
    if (has2 && addr < bus->watch_write2_hi && addr + size > bus->watch_write2_lo) return 1;
    return 0;
}

static void mem_write(struct c674x_cpu *cpu, uint32_t addr, unsigned size, uint64_t val)
{
    if (C674X_LIKELY(in_l2(cpu, addr, (uint32_t)size))) {
        uint32_t off = addr - cpu->bus.l2_base;
        uint8_t *p = cpu->bus.l2_ram + off;
        if (cpu->bus.on_l2_write != NULL) {
            if (C674X_UNLIKELY(l2_write_watched(&cpu->bus, addr, (uint32_t)size))) {
                cpu->bus.on_l2_write(cpu->bus.ctx, addr, size, val);
                if (C674X_UNLIKELY(cpu->status != C674X_OK)) return;
            }
        }
        cache_check_l2_write(cpu, off, (uint32_t)size);
        if (size == 4u) {
            p[0] = (uint8_t)val;
            p[1] = (uint8_t)(val >> 8);
            p[2] = (uint8_t)(val >> 16);
            p[3] = (uint8_t)(val >> 24);
            return;
        }
        if (size == 2u) {
            p[0] = (uint8_t)val;
            p[1] = (uint8_t)(val >> 8);
            return;
        }
        if (size == 1u) {
            p[0] = (uint8_t)val;
            return;
        }
        if (size == 8u) {
            unsigned i;
            for (i = 0u; i < 8u; ++i) p[i] = (uint8_t)(val >> (i * 8u));
            return;
        }
    }
    if (cpu->bus.mmio_write != NULL) {
        cpu->bus.mmio_write(cpu->bus.ctx, addr, size, val);
    }
}

/* ---- AMR Circular Addressing (SPRUFE8B 2.8.3 / 3.9.2) ---- */

static uint32_t circular_mask(const struct c674x_cpu *cpu, unsigned base_idx, unsigned side)
{
    uint32_t amr, mode, block_bits;
    unsigned shift;
    if (base_idx < 4u || base_idx > 7u) return 0xffffffffu;
    amr = cpu->ctrl[C674X_CTRL_AMR];
    shift = ((base_idx - 4u) << 1) + (side << 3);
    mode = (amr >> shift) & 3u;
    if (mode == 0u || mode == 3u) return 0xffffffffu;
    block_bits = (mode == 2u) ? (((amr >> 21) & 31u) + 1u) : (((amr >> 16) & 31u) + 1u);
    if (block_bits >= 32u) return 0xffffffffu;
    return (1u << block_bits) - 1u;
}

static uint32_t wrap_address(const struct c674x_cpu *cpu, uint32_t base,
                             uint32_t delta, unsigned base_idx, unsigned side)
{
    uint32_t mask = circular_mask(cpu, base_idx, side);
    return (base & ~mask) | ((base + delta) & mask);
}

static uint32_t mem_read_nonalign32(struct c674x_cpu *cpu, uint32_t addr,
                                    unsigned base_idx, unsigned side)
{
    uint32_t mask = circular_mask(cpu, base_idx, side);
    uint32_t fixed = addr & ~mask;
    uint32_t b0 = (uint32_t)mem_read(cpu, fixed | ((addr + 0u) & mask), 1u);
    uint32_t b1 = (uint32_t)mem_read(cpu, fixed | ((addr + 1u) & mask), 1u);
    uint32_t b2 = (uint32_t)mem_read(cpu, fixed | ((addr + 2u) & mask), 1u);
    uint32_t b3 = (uint32_t)mem_read(cpu, fixed | ((addr + 3u) & mask), 1u);
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

static uint64_t mem_read_nonalign64(struct c674x_cpu *cpu, uint32_t addr,
                                    unsigned base_idx, unsigned side)
{
    uint32_t mask = circular_mask(cpu, base_idx, side);
    uint32_t fixed = addr & ~mask;
    uint64_t out = 0u;
    unsigned i;
    for (i = 0u; i < 8u; ++i) {
        out |= (mem_read(cpu, fixed | ((addr + i) & mask), 1u) & 0xffULL) << (i * 8u);
    }
    return out;
}

static void mem_write_nonalign32(struct c674x_cpu *cpu, uint32_t addr, uint32_t val,
                                 unsigned base_idx, unsigned side)
{
    uint32_t mask = circular_mask(cpu, base_idx, side);
    uint32_t fixed = addr & ~mask;
    unsigned i;
    for (i = 0u; i < 4u; ++i) {
        mem_write(cpu, fixed | ((addr + i) & mask), 1u, (val >> (i * 8u)) & 0xffu);
    }
}

static void mem_write_nonalign64(struct c674x_cpu *cpu, uint32_t addr, uint64_t val,
                                 unsigned base_idx, unsigned side)
{
    uint32_t mask = circular_mask(cpu, base_idx, side);
    uint32_t fixed = addr & ~mask;
    unsigned i;
    for (i = 0u; i < 8u; ++i) {
        mem_write(cpu, fixed | ((addr + i) & mask), 1u, (val >> (i * 8u)) & 0xffu);
    }
}

/* ---- IEEE-754 Single & Double Precision Helpers (SPRUFE8B 2.10 / 3.12) ---- */

static uint32_t fp_round_dp_to_sp(double a_val, uint32_t rmode, uint32_t *flags_io)
{
    uint64_t raw = f64_to_u64(a_val);
    uint64_t mag = raw & 0x7fffffffffffffffULL;
    uint32_t sign_sp = (uint32_t)(raw >> 32) & 0x80000000u;
    int neg = (sign_sp != 0u);
    uint32_t nearest, res;
    double rounded;
    int huge = (mag >= 0x47f0000000000000ULL);
    int underflow = (mag != 0u && mag < 0x3810000000000000ULL);
    int overflow;

    if (underflow) {
        *flags_io |= 0x180u;
        if ((rmode == 2u && !neg) || (rmode == 3u && neg)) {
            return sign_sp | 0x00800000u;
        }
        return sign_sp;
    }
    if (huge) {
        *flags_io |= 0xc0u;
        if (rmode == 1u || (rmode == 2u && neg) || (rmode == 3u && !neg)) {
            return sign_sp | 0x7f7fffffu;
        }
        return sign_sp | 0x7f800000u;
    }

    nearest = f32_to_u32((float)a_val);
    rounded = (double)u32_to_f32(nearest);
    res = nearest;
    if (rounded != a_val) {
        *flags_io |= 0x80u;
        if (rmode == 1u) {
            if ((!neg && rounded > a_val) || (neg && rounded < a_val)) res--;
        } else if (rmode == 2u) {
            if (rounded < a_val) res = neg ? (res - 1u) : (res + 1u);
        } else if (rmode == 3u) {
            if (rounded > a_val) res = neg ? (res + 1u) : (res - 1u);
        }
    }
    overflow = ((res & 0x7fffffffu) == 0x7f800000u);
    if (overflow) {
        *flags_io |= 0xc0u;
        if (rmode == 1u || (rmode == 2u && neg) || (rmode == 3u && !neg)) {
            return sign_sp | 0x7f7fffffu;
        }
        return sign_sp | 0x7f800000u;
    }
    return res;
}

static uint32_t fp_addsub_sp(uint32_t a, uint32_t b, uint32_t rmode, int sub, int rev, uint32_t *flags_out)
{
    uint32_t a_exp = (a >> 23) & 0xffu, a_frac = a & 0x7fffffu;
    uint32_t b_exp = (b >> 23) & 0xffu, b_frac = b & 0x7fffffu;
    int a_nan = (a_exp == 255u && a_frac != 0u);
    int b_nan = (b_exp == 255u && b_frac != 0u);
    int a_den = (a_exp == 0u && a_frac != 0u);
    int b_den = (b_exp == 0u && b_frac != 0u);
    uint32_t flags = 0u;
    uint32_t ac = a_den ? (a & 0x80000000u) : a;
    uint32_t bc = b_den ? (b & 0x80000000u) : b;
    uint32_t lraw, rraw;
    int l_inf, r_inf, l_zero, r_zero, opp;
    double ld, rd, sum;
    uint32_t res;

    if (a_nan) { flags |= 1u; if ((a_frac & 0x400000u) == 0u) flags |= 0x10u; }
    if (b_nan) { flags |= 2u; if ((b_frac & 0x400000u) == 0u) flags |= 0x10u; }
    if (a_den) { flags |= 4u; if (b_exp != 255u) flags |= 0x80u; }
    if (b_den) { flags |= 8u; if (a_exp != 255u) flags |= 0x80u; }
    if (a_nan || b_nan) { *flags_out = flags; return 0x7fffffffu; }

    lraw = rev ? bc : ac;
    rraw = rev ? ac : bc;
    if (sub) rraw ^= 0x80000000u;

    l_inf = ((lraw >> 23) & 0xffu) == 255u;
    r_inf = ((rraw >> 23) & 0xffu) == 255u;
    opp = ((lraw ^ rraw) & 0x80000000u) != 0u;
    if (l_inf || r_inf) {
        if (l_inf && r_inf && opp) { *flags_out = flags | 0x10u; return 0x7fffffffu; }
        *flags_out = flags | 0x20u;
        return l_inf ? lraw : rraw;
    }

    l_zero = (lraw & 0x7fffffffu) == 0u;
    r_zero = (rraw & 0x7fffffffu) == 0u;
    if (l_zero && r_zero) {
        *flags_out = flags;
        if (!opp) return lraw & 0x80000000u;
        return (rmode == 3u) ? 0x80000000u : 0u;
    }

    ld = (double)u32_to_f32(lraw);
    rd = (double)u32_to_f32(rraw);
    sum = ld + rd;
    if (sum == 0.0) {
        *flags_out = flags;
        return (rmode == 3u) ? 0x80000000u : 0u;
    }
    res = fp_round_dp_to_sp(sum, rmode, &flags);
    /* Sticky bit if one nonzero operand was completely lost in DP addition */
    if (!l_zero && !r_zero && (sum == ld || sum == rd)) {
        uint32_t lost_sign = (sum == ld) ? (rraw & 0x80000000u) : (lraw & 0x80000000u);
        uint32_t res_sign = res & 0x80000000u;
        flags |= 0x80u;
        if ((res & 0x7fffffffu) == 0x7f7fffffu && res_sign == lost_sign
            && ((rmode == 2u && res_sign == 0u) || (rmode == 3u && res_sign != 0u))) {
            flags |= 0xc0u;
            res = res_sign | 0x7f800000u;
        } else if (rmode == 1u && res_sign != lost_sign) {
            res--;
        } else if (rmode == 2u && lost_sign == 0u) {
            res = (res_sign == 0u) ? (res + 1u) : (res - 1u);
        } else if (rmode == 3u && lost_sign != 0u) {
            res = (res_sign == 0u) ? (res - 1u) : (res + 1u);
        }
    }
    *flags_out = flags;
    return res;
}

static uint64_t fp_mpysp2dp(uint32_t a, uint32_t b, uint32_t *flags_out)
{
    uint32_t a_exp = (a >> 23) & 0xffu, a_frac = a & 0x7fffffu;
    uint32_t b_exp = (b >> 23) & 0xffu, b_frac = b & 0x7fffffu;
    uint64_t sign = (uint64_t)((a ^ b) & 0x80000000u) << 32;
    int a_nan = (a_exp == 255u && a_frac != 0u);
    int b_nan = (b_exp == 255u && b_frac != 0u);
    int a_den = (a_exp == 0u && a_frac != 0u);
    int b_den = (b_exp == 0u && b_frac != 0u);
    int a_inf = (a_exp == 255u && a_frac == 0u);
    int b_inf = (b_exp == 255u && b_frac == 0u);
    uint32_t flags = 0u;

    if (a_nan) { flags |= 1u; if ((a_frac & 0x400000u) == 0u) flags |= 0x10u; }
    if (b_nan) { flags |= 2u; if ((b_frac & 0x400000u) == 0u) flags |= 0x10u; }
    if (a_den) { flags |= 4u; if (b_exp != 255u && (b & 0x7fffffffu) != 0u) flags |= 0x80u; }
    if (b_den) { flags |= 8u; if (a_exp != 255u && (a & 0x7fffffffu) != 0u) flags |= 0x80u; }
    if (a_nan || b_nan) { *flags_out = flags; return sign | 0x7fffffffffffffffULL; }
    if ((a_inf && b_exp == 0u) || (b_inf && a_exp == 0u)) {
        *flags_out = flags | 0x10u;
        return sign | 0x7fffffffffffffffULL;
    }
    if (a_inf || b_inf) { *flags_out = flags | 0x20u; return sign | 0x7ff0000000000000ULL; }
    if (a_exp == 0u || b_exp == 0u) { *flags_out = flags; return sign; }
    *flags_out = flags;
    return f64_to_u64((double)u32_to_f32(a) * (double)u32_to_f32(b));
}

static uint32_t fp_mpysp(uint32_t a, uint32_t b, uint32_t rmode, uint32_t *flags_out)
{
    uint32_t flags = 0u;
    uint64_t prod = fp_mpysp2dp(a, b, &flags);
    uint32_t exp = (uint32_t)((prod >> 52) & 0x7ffu);
    uint64_t frac = prod & 0x000fffffffffffffULL;
    uint32_t sign_sp = (uint32_t)(prod >> 32) & 0x80000000u;
    if (exp == 2047u) {
        *flags_out = flags;
        return (frac != 0u) ? (sign_sp | 0x7fffffffu) : (sign_sp | 0x7f800000u);
    }
    {
        uint32_t res = fp_round_dp_to_sp(u64_to_f64(prod), rmode, &flags);
        *flags_out = flags;
        return res;
    }
}

static void mul64_u128(uint64_t a, uint64_t b, uint64_t *hi_out, uint64_t *lo_out)
{
    uint64_t a0 = a & 0xffffffffULL, a1 = a >> 32;
    uint64_t b0 = b & 0xffffffffULL, b1 = b >> 32;
    uint64_t p00 = a0 * b0;
    uint64_t p01 = a0 * b1;
    uint64_t p10 = a1 * b0;
    uint64_t p11 = a1 * b1;
    uint64_t mid = (p00 >> 32) + (p01 & 0xffffffffULL) + (p10 & 0xffffffffULL);
    *lo_out = (p00 & 0xffffffffULL) | (mid << 32);
    *hi_out = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
}

static uint64_t fp_addsub_dp(uint64_t a, uint64_t b, uint32_t rmode, int sub, int rev, uint32_t *flags_out)
{
    uint32_t a_exp = (uint32_t)((a >> 52) & 0x7ffu);
    uint32_t b_exp = (uint32_t)((b >> 52) & 0x7ffu);
    uint64_t a_frac = a & 0x000fffffffffffffULL;
    uint64_t b_frac = b & 0x000fffffffffffffULL;
    int a_nan = (a_exp == 2047u && a_frac != 0u);
    int b_nan = (b_exp == 2047u && b_frac != 0u);
    int a_den = (a_exp == 0u && a_frac != 0u);
    int b_den = (b_exp == 0u && b_frac != 0u);
    uint32_t flags = 0u;
    uint64_t ac = a_den ? (a & 0x8000000000000000ULL) : a;
    uint64_t bc = b_den ? (b & 0x8000000000000000ULL) : b;
    uint64_t lraw, rraw, hi_raw, lo_raw, res_bits;
    int l_inf, r_inf, opp;
    double hi, lo, sum;

    if (a_nan) { flags |= 1u; if ((a_frac & 0x0008000000000000ULL) == 0u) flags |= 0x10u; }
    if (b_nan) { flags |= 2u; if ((b_frac & 0x0008000000000000ULL) == 0u) flags |= 0x10u; }
    if (a_den) { flags |= 4u; if (b_exp != 2047u) flags |= 0x80u; }
    if (b_den) { flags |= 8u; if (a_exp != 2047u) flags |= 0x80u; }
    if (a_nan || b_nan) { *flags_out = flags; return 0x7fffffffffffffffULL; }

    lraw = rev ? bc : ac;
    rraw = rev ? ac : bc;
    if (sub) rraw ^= 0x8000000000000000ULL;

    l_inf = ((lraw >> 52) & 0x7ffu) == 2047u;
    r_inf = ((rraw >> 52) & 0x7ffu) == 2047u;
    opp = ((lraw ^ rraw) & 0x8000000000000000ULL) != 0u;
    if (l_inf || r_inf) {
        if (l_inf && r_inf && opp) { *flags_out = flags | 0x10u; return 0x7fffffffffffffffULL; }
        *flags_out = flags | 0x20u;
        return l_inf ? lraw : rraw;
    }
    if ((lraw & 0x7fffffffffffffffULL) == 0u && (rraw & 0x7fffffffffffffffULL) == 0u) {
        *flags_out = flags;
        if (!opp) return lraw & 0x8000000000000000ULL;
        return (rmode == 3u) ? 0x8000000000000000ULL : 0ULL;
    }

    if ((lraw & 0x7fffffffffffffffULL) >= (rraw & 0x7fffffffffffffffULL)) {
        hi_raw = lraw;
        lo_raw = rraw;
    } else {
        hi_raw = rraw;
        lo_raw = lraw;
    }
    hi = u64_to_f64(hi_raw);
    lo = u64_to_f64(lo_raw);
    sum = hi + lo;
    if (sum == 0.0) {
        *flags_out = flags;
        return (rmode == 3u) ? 0x8000000000000000ULL : 0ULL;
    }
    res_bits = f64_to_u64(sum);
    if (((res_bits >> 52) & 0x7ffu) != 2047u && ((res_bits >> 52) & 0x7ffu) != 0u) {
        /* FastTwoSum (|hi| >= |lo|) recovers exact rounding error in IEEE-754 RN-even */
        double err = lo - (sum - hi);
        if (err != 0.0) {
            int neg = (res_bits >> 63) != 0u;
            flags |= 0x80u;
            if (rmode == 1u) {
                if ((!neg && err < 0.0) || (neg && err > 0.0)) res_bits--;
            } else if (rmode == 2u) {
                if (err > 0.0) res_bits = neg ? (res_bits - 1u) : (res_bits + 1u);
            } else if (rmode == 3u) {
                if (err < 0.0) res_bits = neg ? (res_bits + 1u) : (res_bits - 1u);
            }
        }
    }
    if (((res_bits >> 52) & 0x7ffu) == 2047u) {
        uint64_t sign = res_bits & 0x8000000000000000ULL;
        flags |= 0xc0u;
        if (rmode == 1u || (rmode == 2u && sign != 0u) || (rmode == 3u && sign == 0u)) {
            res_bits = sign | 0x7fefffffffffffffULL;
        }
    } else if (((res_bits >> 52) & 0x7ffu) == 0u && (res_bits & 0x000fffffffffffffULL) != 0u) {
        uint64_t sign = res_bits & 0x8000000000000000ULL;
        flags |= 0x180u;
        if ((rmode == 2u && sign == 0u) || (rmode == 3u && sign != 0u)) {
            res_bits = sign | 0x0010000000000000ULL;
        } else {
            res_bits = sign;
        }
    }
    *flags_out = flags;
    return res_bits;
}

static uint64_t fp_mpydp(uint64_t a, uint64_t b, uint32_t rmode, uint32_t *flags_out)
{
    uint32_t a_exp = (uint32_t)((a >> 52) & 0x7ffu);
    uint32_t b_exp = (uint32_t)((b >> 52) & 0x7ffu);
    uint64_t a_frac = a & 0x000fffffffffffffULL;
    uint64_t b_frac = b & 0x000fffffffffffffULL;
    uint64_t sign = (a ^ b) & 0x8000000000000000ULL;
    int a_nan = (a_exp == 2047u && a_frac != 0u);
    int b_nan = (b_exp == 2047u && b_frac != 0u);
    int a_den = (a_exp == 0u && a_frac != 0u);
    int b_den = (b_exp == 0u && b_frac != 0u);
    uint32_t flags = 0u;
    uint64_t ac = a_den ? (a & 0x8000000000000000ULL) : a;
    uint64_t bc = b_den ? (b & 0x8000000000000000ULL) : b;
    uint64_t ma, mb, phi, plo, sig, rem, half, res_bits;
    int norm_exp;

    if (a_nan) { flags |= 1u; if ((a_frac & 0x0008000000000000ULL) == 0u) flags |= 0x10u; }
    if (b_nan) { flags |= 2u; if ((b_frac & 0x0008000000000000ULL) == 0u) flags |= 0x10u; }
    if (a_den) { flags |= 4u; if (b_exp != 2047u && (b & 0x7fffffffffffffffULL) != 0u) flags |= 0x80u; }
    if (b_den) { flags |= 8u; if (a_exp != 2047u && (a & 0x7fffffffffffffffULL) != 0u) flags |= 0x80u; }
    if (a_nan || b_nan) { *flags_out = flags; return sign | 0x7fffffffffffffffULL; }
    if (a_exp == 2047u || b_exp == 2047u) {
        if ((ac & 0x7fffffffffffffffULL) == 0u || (bc & 0x7fffffffffffffffULL) == 0u) {
            *flags_out = flags | 0x10u;
            return sign | 0x7fffffffffffffffULL;
        }
        *flags_out = flags | 0x20u;
        return sign | 0x7ff0000000000000ULL;
    }
    if ((ac & 0x7fffffffffffffffULL) == 0u || (bc & 0x7fffffffffffffffULL) == 0u) {
        *flags_out = flags;
        return sign;
    }

    ma = (1ULL << 52) | a_frac;
    mb = (1ULL << 52) | b_frac;
    mul64_u128(ma, mb, &phi, &plo);
    if ((phi & (1ULL << 41)) != 0ULL) {
        norm_exp = (int)a_exp + (int)b_exp - 1022;
        sig = (phi << 11) | (plo >> 53);
        rem = plo & ((1ULL << 53) - 1ULL);
        half = 1ULL << 52;
    } else {
        norm_exp = (int)a_exp + (int)b_exp - 1023;
        sig = (phi << 12) | (plo >> 52);
        rem = plo & ((1ULL << 52) - 1ULL);
        half = 1ULL << 51;
    }
    if (norm_exp <= 0) {
        flags |= 0x180u;
        if ((rmode == 2u && sign == 0u) || (rmode == 3u && sign != 0u)) {
            res_bits = sign | 0x0010000000000000ULL;
        } else {
            res_bits = sign;
        }
        *flags_out = flags;
        return res_bits;
    }
    if (rem != 0ULL) {
        int inc = 0;
        flags |= 0x80u;
        if (rmode == 0u) {
            inc = (rem > half) || (rem == half && (sig & 1ULL) != 0ULL);
        } else if (rmode == 2u) {
            inc = (sign == 0ULL);
        } else if (rmode == 3u) {
            inc = (sign != 0ULL);
        }
        if (inc) {
            sig++;
            if (sig == (1ULL << 53)) {
                sig >>= 1;
                norm_exp++;
            }
        }
    }
    if (norm_exp >= 2047) {
        flags |= 0xc0u;
        if (rmode == 1u || (rmode == 2u && sign != 0u) || (rmode == 3u && sign == 0u)) {
            res_bits = sign | 0x7fefffffffffffffULL;
        } else {
            res_bits = sign | 0x7ff0000000000000ULL;
        }
    } else {
        res_bits = sign | ((uint64_t)norm_exp << 52) | (sig & 0x000fffffffffffffULL);
    }
    *flags_out = flags;
    return res_bits;
}

static uint64_t fp_mpyspdp(uint32_t a, uint64_t b, uint32_t rmode, uint32_t *flags_out)
{
    uint32_t a_exp = (a >> 23) & 0xffu, a_frac = a & 0x7fffffu;
    uint32_t b_exp = (uint32_t)((b >> 52) & 0x7ffu);
    uint64_t b_frac = b & 0x000fffffffffffffULL;
    uint64_t sign = ((uint64_t)(a & 0x80000000u) << 32) ^ (b & 0x8000000000000000ULL);
    int a_nan = (a_exp == 255u && a_frac != 0u);
    int b_nan = (b_exp == 2047u && b_frac != 0u);
    int a_den = (a_exp == 0u && a_frac != 0u);
    int b_den = (b_exp == 0u && b_frac != 0u);
    uint32_t flags = 0u;
    uint64_t ac_dp;
    uint64_t bc = b_den ? (b & 0x8000000000000000ULL) : b;

    if (a_nan) { flags |= 1u; if ((a_frac & 0x400000u) == 0u) flags |= 0x10u; }
    if (b_nan) { flags |= 2u; if ((b_frac & 0x0008000000000000ULL) == 0u) flags |= 0x10u; }
    if (a_den) { flags |= 4u; if (b_exp != 2047u && (b & 0x7fffffffffffffffULL) != 0u) flags |= 0x80u; }
    if (b_den) { flags |= 8u; if (a_exp != 255u && (a & 0x7fffffffu) != 0u) flags |= 0x80u; }
    if (a_nan || b_nan) { *flags_out = flags; return sign | 0x7fffffffffffffffULL; }
    if (a_exp == 255u || b_exp == 2047u) {
        if (a_exp == 0u || (bc & 0x7fffffffffffffffULL) == 0u) {
            *flags_out = flags | 0x10u;
            return sign | 0x7fffffffffffffffULL;
        }
        *flags_out = flags | 0x20u;
        return sign | 0x7ff0000000000000ULL;
    }
    if (a_exp == 0u || (bc & 0x7fffffffffffffffULL) == 0u) {
        *flags_out = flags;
        return sign;
    }
    ac_dp = f64_to_u64((double)u32_to_f32(a));
    {
        uint32_t mflags = 0u;
        uint64_t res = fp_mpydp(ac_dp, bc, rmode, &mflags);
        *flags_out = flags | mflags;
        return res;
    }
}

static uint32_t fp_recip_sp(uint32_t a, int rsqrt, uint32_t *flags_out)
{
    uint32_t sign = a & 0x80000000u;
    uint32_t exp = (a >> 23) & 0xffu;
    uint32_t frac = a & 0x7fffffu;
    uint32_t flags = 0u;
    double wide, val;
    uint64_t trunc_bits;

    if (exp == 255u) {
        if (frac != 0u) {
            flags = ((frac & 0x400000u) != 0u) ? 2u : 0x12u;
            *flags_out = flags;
            return 0x7fffffffu;
        }
        if (rsqrt && sign != 0u) { *flags_out = 0x10u; return 0x7fffffffu; }
        *flags_out = 0u;
        return rsqrt ? 0u : sign;
    }
    if (exp == 0u) {
        flags = (frac == 0u) ? 0x420u : (rsqrt ? 0x488u : 0x4e8u);
        *flags_out = flags;
        return sign | 0x7f800000u;
    }
    if (rsqrt) {
        if (sign != 0u) { *flags_out = 0x10u; return 0x7fffffffu; }
    } else if (exp > 253u || (exp == 253u && frac != 0u)) {
        *flags_out = 0x180u;
        return sign;
    }
    wide = (double)u32_to_f32(a);
    val = rsqrt ? (1.0 / c674x_sqrt_dp(wide)) : (1.0 / wide);
    trunc_bits = f64_to_u64(val) & 0xfffff00000000000ULL;
    *flags_out = 0u;
    return f32_to_u32((float)u64_to_f64(trunc_bits));
}

static uint64_t fp_recip_dp(uint64_t a, int rsqrt, uint32_t *flags_out)
{
    uint64_t sign = a & 0x8000000000000000ULL;
    uint32_t exp = (uint32_t)((a >> 52) & 0x7ffu);
    uint64_t frac = a & 0x000fffffffffffffULL;
    uint32_t flags = 0u;
    double val;

    if (exp == 2047u) {
        if (frac != 0u) {
            flags = ((frac & 0x0008000000000000ULL) != 0u) ? 2u : 0x12u;
            *flags_out = flags;
            return 0x7fffffffffffffffULL;
        }
        if (rsqrt && sign != 0u) { *flags_out = 0x10u; return 0x7fffffffffffffffULL; }
        *flags_out = 0u;
        return rsqrt ? 0ULL : sign;
    }
    if (exp == 0u) {
        flags = (frac == 0u) ? 0x420u : (rsqrt ? 0x488u : 0x4e8u);
        *flags_out = flags;
        return sign | 0x7ff0000000000000ULL;
    }
    if (rsqrt) {
        if (sign != 0u) { *flags_out = 0x10u; return 0x7fffffffffffffffULL; }
    } else if (exp > 2045u || (exp == 2045u && frac != 0u)) {
        *flags_out = 0x180u;
        return sign;
    }
    val = rsqrt ? (1.0 / c674x_sqrt_dp(u64_to_f64(a))) : (1.0 / u64_to_f64(a));
    *flags_out = 0u;
    return f64_to_u64(val) & 0xfffff00000000000ULL;
}

static uint32_t fp_sp_to_int(uint32_t a, uint32_t rmode, int force_trunc, uint32_t *flags_out)
{
    uint32_t sign = a >> 31;
    uint32_t exp = (a >> 23) & 0xffu;
    uint32_t frac = a & 0x7fffffu;
    float fv;
    int32_t ti, res;

    if (force_trunc) rmode = 1u;
    if (exp == 255u) {
        *flags_out = (frac == 0u) ? 0xc0u : 0x12u;
        return sign ? 0x80000000u : 0x7fffffffu;
    }
    if (exp == 0u && frac != 0u) {
        *flags_out = 0x88u;
        return 0u;
    }
    if (exp > 158u || (exp == 158u && (sign == 0u || frac != 0u))) {
        *flags_out = 0xc0u;
        return sign ? 0x80000000u : 0x7fffffffu;
    }
    fv = u32_to_f32(a);
    ti = (int32_t)fv;
    if (rmode == 1u) {
        res = ti;
    } else if (rmode == 2u) { /* ceil */
        res = ((float)ti < fv) ? (ti + 1) : ti;
    } else if (rmode == 3u) { /* floor */
        res = ((float)ti > fv) ? (ti - 1) : ti;
    } else { /* ties-to-even */
        float diff = fv - (float)ti;
        float adiff = (diff < 0.0f) ? -diff : diff;
        res = ti;
        if (adiff > 0.5f || (adiff == 0.5f && ((uint32_t)ti & 1u) != 0u)) {
            res = (fv < 0.0f) ? (ti - 1) : (ti + 1);
        }
    }
    *flags_out = ((float)res == fv) ? 0u : 0x80u;
    return (uint32_t)res;
}

static uint32_t fp_dp_to_int(uint64_t a, uint32_t rmode, int force_trunc, uint32_t *flags_out)
{
    uint32_t sign = (uint32_t)(a >> 63);
    uint32_t exp = (uint32_t)((a >> 52) & 0x7ffu);
    uint64_t frac = a & 0x000fffffffffffffULL;
    double dv;
    int32_t ti, res;

    if (force_trunc) rmode = 1u;
    if (exp == 2047u) {
        *flags_out = (frac == 0u) ? 0xc0u : 0x12u;
        return sign ? 0x80000000u : 0x7fffffffu;
    }
    if (exp == 0u && frac != 0u) {
        *flags_out = 0x88u;
        return 0u;
    }
    if (exp > 1054u || (exp == 1054u && (sign == 0u || frac != 0u))) {
        *flags_out = 0xc0u;
        return sign ? 0x80000000u : 0x7fffffffu;
    }
    dv = u64_to_f64(a);
    if (dv > 2147483647.0) {
        *flags_out = 0xc0u;
        return 0x7fffffffu;
    }
    ti = (int32_t)dv;
    if (rmode == 1u) {
        res = ti;
    } else if (rmode == 2u) {
        res = ((double)ti < dv) ? (ti + 1) : ti;
    } else if (rmode == 3u) {
        res = ((double)ti > dv) ? (ti - 1) : ti;
    } else {
        double diff = dv - (double)ti;
        double adiff = (diff < 0.0) ? -diff : diff;
        res = ti;
        if (adiff > 0.5 || (adiff == 0.5 && ((uint32_t)ti & 1u) != 0u)) {
            res = (dv < 0.0) ? (ti - 1) : (ti + 1);
        }
    }
    *flags_out = ((double)res == dv) ? 0u : 0x80u;
    return (uint32_t)res;
}

static uint32_t fp_compare_sp(uint32_t a, uint32_t b, int kind, uint32_t *flags_out)
{
    uint32_t le = (a >> 23) & 0xffu, lf = a & 0x7fffffu;
    uint32_t re = (b >> 23) & 0xffu, rf = b & 0x7fffffu;
    uint32_t flags = 0u;
    float fl, fr;
    if (le == 255u && lf != 0u) flags |= 1u;
    else if (le == 0u && lf != 0u) { flags |= 4u; a &= 0x80000000u; }
    if (re == 255u && rf != 0u) flags |= 2u;
    else if (re == 0u && rf != 0u) { flags |= 8u; b &= 0x80000000u; }
    if ((flags & 3u) != 0u) {
        flags |= 0x200u;
        if (kind != 0) flags |= 0x10u;
        *flags_out = flags;
        return 0u;
    }
    *flags_out = flags;
    fl = u32_to_f32(a);
    fr = u32_to_f32(b);
    if (kind == 0) return (fl == fr) ? 1u : 0u;
    if (kind == 1) return (fl > fr) ? 1u : 0u;
    return (fl < fr) ? 1u : 0u;
}

static uint32_t fp_compare_dp(uint64_t a, uint64_t b, int kind, uint32_t *flags_out)
{
    uint32_t le = (uint32_t)((a >> 52) & 0x7ffu);
    uint32_t re = (uint32_t)((b >> 52) & 0x7ffu);
    uint64_t lf = a & 0x000fffffffffffffULL;
    uint64_t rf = b & 0x000fffffffffffffULL;
    uint32_t flags = 0u;
    double dl, dr;
    if (le == 2047u && lf != 0u) flags |= 1u;
    else if (le == 0u && lf != 0u) { flags |= 4u; a &= 0x8000000000000000ULL; }
    if (re == 2047u && rf != 0u) flags |= 2u;
    else if (re == 0u && rf != 0u) { flags |= 8u; b &= 0x8000000000000000ULL; }
    if ((flags & 3u) != 0u) {
        flags |= 0x200u;
        if (kind != 0) flags |= 0x10u;
        *flags_out = flags;
        return 0u;
    }
    *flags_out = flags;
    dl = u64_to_f64(a);
    dr = u64_to_f64(b);
    if (kind == 0) return (dl == dr) ? 1u : 0u;
    if (kind == 1) return (dl > dr) ? 1u : 0u;
    return (dl < dr) ? 1u : 0u;
}

/* ---- Integer Saturating Helpers ---- */

static uint32_t sat_s32(int64_t v, int *sat_out)
{
    if (v > (int64_t)0x7fffffff) { *sat_out = 1; return 0x7fffffffu; }
    if (v < -(int64_t)0x80000000LL) { *sat_out = 1; return 0x80000000u; }
    return (uint32_t)v;
}

static uint64_t sat_s40(int64_t v, int *sat_out)
{
    if (v > 0x7fffffffffLL) { *sat_out = 1; return 0x7fffffffffULL; }
    if (v < -0x8000000000LL) { *sat_out = 1; return 0x8000000000ULL; }
    return (uint64_t)v & 0xffffffffffULL;
}

static int32_t clamp_s16(int32_t v)
{
    if (v > 0x7fff) return 0x7fff;
    if (v < -0x8000) return -0x8000;
    return v;
}

static uint32_t clamp_u16(int32_t v)
{
    if (v < 0) return 0u;
    if (v > 0xffff) return 0xffffu;
    return (uint32_t)v;
}

static uint32_t clamp_u8(int32_t v)
{
    if (v < 0) return 0u;
    if (v > 0xff) return 0xffu;
    return (uint32_t)v;
}

static uint32_t smpy16_op(int32_t x, int32_t y, int *sat_out)
{
    uint32_t shifted = (uint32_t)(x * y) << 1;
    if (shifted == 0x80000000u) {
        *sat_out = 1;
        return 0x7fffffffu;
    }
    return shifted;
}

/* ---- Control Register Address Mapping (SPRUFE8B Table 3-27) ---- */

static int mvc_ctrl_read_idx(uint32_t crf, uint32_t crhi)
{
    switch (crf) {
    case 0u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_AMR : -1;
    case 1u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_CSR : -1;
    case 2u:  return (crhi == 0u || crhi == 2u) ? C674X_CTRL_IFR : -1;
    case 4u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_IER : -1;
    case 5u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_ISTP : -1;
    case 6u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_IRP : -1;
    case 7u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_NRP : -1;
    case 10u: return (crhi == 0u) ? C674X_CTRL_TSCL : -1;
    case 11u: return (crhi == 0u) ? C674X_CTRL_TSCH : -1;
    case 13u: return (crhi == 0u) ? C674X_CTRL_ILC : -1;
    case 14u: return (crhi == 0u) ? C674X_CTRL_RILC : -1;
    case 15u: return (crhi == 0u) ? C674X_CTRL_REP : -1;
    case 16u: return (crhi == 0u || crhi == 16u) ? C674X_CTRL_PCE1 : -1;
    case 17u: return (crhi == 0u) ? C674X_CTRL_DNUM : -1;
    case 18u: return (crhi == 0u) ? C674X_CTRL_FADCR : -1;
    case 19u: return (crhi == 0u) ? C674X_CTRL_FAUCR : -1;
    case 20u: return (crhi == 0u) ? C674X_CTRL_FMCR : -1;
    case 21u: return (crhi == 0u) ? C674X_CTRL_SSR : -1;
    case 22u: return (crhi == 0u) ? C674X_CTRL_GPLYA : -1;
    case 23u: return (crhi == 0u) ? C674X_CTRL_GPLYB : -1;
    case 24u: return (crhi == 0u) ? C674X_CTRL_GFPGFR : -1;
    case 25u: return (crhi == 0u) ? C674X_CTRL_DIER : -1;
    case 26u: return (crhi == 0u) ? C674X_CTRL_TSR : -1;
    case 27u: return (crhi == 0u) ? C674X_CTRL_ITSR : -1;
    case 28u: return (crhi == 0u) ? C674X_CTRL_NTSR : -1;
    case 29u: return (crhi == 0u) ? C674X_CTRL_EFR : -1;
    case 31u: return (crhi == 0u) ? C674X_CTRL_IERR : -1;
    default:  return -1;
    }
}

static int mvc_ctrl_write_idx(uint32_t crf, uint32_t crhi)
{
    switch (crf) {
    case 0u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_AMR : -1;
    case 1u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_CSR : -1;
    case 2u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_ISR : -1;
    case 3u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_ICR : -1;
    case 4u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_IER : -1;
    case 5u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_ISTP : -1;
    case 6u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_IRP : -1;
    case 7u:  return ((crhi & 16u) == 0u) ? C674X_CTRL_NRP : -1;
    case 10u: return (crhi == 0u) ? C674X_CTRL_TSCL : -1;
    case 13u: return (crhi == 0u) ? C674X_CTRL_ILC : -1;
    case 14u: return (crhi == 0u) ? C674X_CTRL_RILC : -1;
    case 15u: return (crhi == 0u) ? C674X_CTRL_REP : -1;
    case 18u: return (crhi == 0u) ? C674X_CTRL_FADCR : -1;
    case 19u: return (crhi == 0u) ? C674X_CTRL_FAUCR : -1;
    case 20u: return (crhi == 0u) ? C674X_CTRL_FMCR : -1;
    case 21u: return (crhi == 0u) ? C674X_CTRL_SSR : -1;
    case 22u: return (crhi == 0u) ? C674X_CTRL_GPLYA : -1;
    case 23u: return (crhi == 0u) ? C674X_CTRL_GPLYB : -1;
    case 24u: return (crhi == 0u) ? C674X_CTRL_GFPGFR : -1;
    case 25u: return (crhi == 0u) ? C674X_CTRL_DIER : -1;
    case 26u: return (crhi == 0u) ? C674X_CTRL_TSR : -1;
    case 27u: return (crhi == 0u) ? C674X_CTRL_ITSR : -1;
    case 28u: return (crhi == 0u) ? C674X_CTRL_NTSR : -1;
    case 29u: return (crhi == 0u) ? C674X_CTRL_ECR : -1;
    case 31u: return (crhi == 0u) ? C674X_CTRL_IERR : -1;
    default:  return -1;
    }
}

/* ---- Predicate Helpers ---- */

static int8_t decode_creg_pred(uint32_t creg)
{
    switch (creg) {
    case 1u: return (int8_t)C674X_REG_B(0u);
    case 2u: return (int8_t)C674X_REG_B(1u);
    case 3u: return (int8_t)C674X_REG_B(2u);
    case 4u: return (int8_t)C674X_REG_A(1u);
    case 5u: return (int8_t)C674X_REG_A(2u);
    case 6u: return (int8_t)C674X_REG_A(0u);
    default: return -1;
    }
}

static int eval_pred(const struct c674x_cpu *cpu, int8_t pred_reg, uint8_t pred_inv,
                     const uint32_t *reg_override)
{
    uint32_t v;
    if (pred_reg < 0) return 1;
    v = (reg_override != NULL) ? reg_override[(uint8_t)pred_reg] : cpu->gpr[(uint8_t)pred_reg];
    return pred_inv ? (v == 0u) : (v != 0u);
}

static inline uint32_t read_gpr32(const struct c674x_cpu *cpu, uint8_t slot,
                                  const uint32_t *reg_override)
{
    return (reg_override != NULL) ? reg_override[slot] : cpu->gpr[slot];
}

static inline uint64_t read_gpr64(const struct c674x_cpu *cpu, uint8_t even_slot,
                                  const uint32_t *reg_override)
{
    /* Match C674xSysEmu.java deferred DP semantics: low word from E1 snapshot, high word live */
    uint32_t lo = (reg_override != NULL) ? reg_override[even_slot] : cpu->gpr[even_slot];
    uint32_t hi = cpu->gpr[even_slot + 1u];
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

/* ---- Compact 16-bit Instruction Metadata Decoding ---- */

static void decode_meta16(struct c674x_insn *ci, uint16_t hw,
                          uint8_t rs, uint8_t dsz, uint8_t br, uint8_t sat, uint8_t prot)
{
    uint32_t s = hw & 1u;
    uint32_t low2 = (hw >> 1) & 3u;

    ci->raw = hw;
    ci->length = 2u;
    ci->is16 = 1u;
    ci->unit_bit = 0u;
    ci->span = 1u;
    ci->flags = 0u;
    ci->hdr_rs = rs;
    ci->hdr_dsz = dsz;
    ci->hdr_br_sat = (uint8_t)((br & 1u) | ((sat & 1u) << 1) | ((prot & 1u) << 2) | 8u);
    ci->loop_kind = 0u;
    ci->loop_ii = 0u;
    ci->spkernel_kfstg = 0u;
    ci->spmask_bits = 0u;
    ci->pred_reg = -1;
    ci->pred_inv = 0u;
    ci->ready_cycles = 1u;
    ci->late_count = 0u;

    if (low2 == 0u) {
        /* .L unit: L3, L3i (j3=0), L2c (j3=1 & j10=1) */
        ci->unit_bit = s ? C674X_UNIT_L2 : C674X_UNIT_L1;
        return;
    }
    if (low2 == 2u) {
        /* .D unit loads/stores: Doff4, Dind, Dinc, Ddec, Dstk */
        uint32_t ldst = (hw >> 3) & 1u;
        ci->unit_bit = s ? C674X_UNIT_D2 : C674X_UNIT_D1;
        if (ldst) {
            ci->flags |= C674X_IF_LOAD;
            if (prot) ci->span = 5u;
        } else {
            ci->flags |= C674X_IF_STORE;
        }
        return;
    }
    if (low2 == 1u) {
        /* .S unit: j3=1 -> branches (if BR=1) or S3/S3i (if BR=0); j3=0 -> Smvk8, Ssh5, S2sh, Sc5, S2ext */
        ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
        if (((hw >> 3) & 1u) != 0u && br) {
            uint32_t j54 = (hw >> 4) & 3u;
            if (j54 == 1u) {
                /* Scs10: CALLP */
                ci->span = 6u;
            } else {
                /* Sbs7, Sbu8, Sbs7c, Sbu8c: BNOP */
                ci->flags |= C674X_IF_BNOP;
                if ((hw & 0xc03eu) == 0xc00au || (hw & 0xc02eu) == 0xc02au) {
                    ci->span = 6u; /* fixed 5 NOPs */
                } else {
                    ci->span = (uint8_t)(1u + ((hw >> 13) & 7u));
                }
                if (((hw >> 5) & 1u) != 0u) {
                    ci->pred_reg = s ? (int8_t)C674X_REG_B(0u) : (int8_t)C674X_REG_A(0u);
                    ci->pred_inv = (uint8_t)((hw >> 4) & 1u);
                }
            }
        }
        return;
    }
    /* low2 == 3u: M3, Dx*, Lx*, Sx*, LSD*, U* */
    if ((hw & 0x001eu) == 0x001eu) {
        /* M3 */
        ci->unit_bit = s ? C674X_UNIT_M2 : C674X_UNIT_M1;
        return;
    }
    /* Dpp (Figure C-21): j6=1,j5=1,j4=1,j3=0,j2=1,j1=1,j0=1,j11=0 */
    if ((hw & 0x087fu) == 0x0077u) {
        uint32_t j14 = (hw >> 14) & 1u;
        ci->unit_bit = C674X_UNIT_D2;
        if (j14) {
            ci->flags |= C674X_IF_LOAD;
            if (prot) ci->span = 5u;
        } else {
            ci->flags |= C674X_IF_STORE;
        }
        return;
    }
    if ((hw & 0x1fffu) == 0x0c6eu) {
        /* Unop (Figure H-9): NOP */
        ci->span = (uint8_t)(1u + ((hw >> 13) & 7u));
        return;
    }
    if ((hw & 0x0c7eu) == 0x0c66u) {
        /* U* loop control: j11=1,j10=1,j6=1,j5=1,j4=0,j3=0,j2=1,j1=1 */
        uint32_t j13 = (hw >> 13) & 1u;
        uint32_t j12 = (hw >> 12) & 1u;
        if (j13 == 0u && j12 == 0u) {
            /* Uspl / Uspldr */
            uint32_t j15 = (hw >> 15) & 1u;
            uint32_t ii = ((((hw >> 14) & 1u) << 3) | ((hw >> 7) & 7u)) + 1u;
            ci->loop_ii = (uint8_t)ii;
            if (j15 == 0u && s == 0u) {
                ci->loop_kind = 1u; /* SPLOOP */
            } else {
                ci->loop_kind = 2u; /* SPLOOPD */
                if (j15) {
                    ci->pred_reg = s ? (int8_t)C674X_REG_B(0u) : (int8_t)C674X_REG_A(0u);
                    ci->pred_inv = 0u;
                }
            }
            return;
        }
        if (j13 == 0u && j12 == 1u) {
            /* Uspk: SPKERNEL */
            ci->flags |= C674X_IF_SPKERNEL;
            ci->spkernel_kfstg = (uint8_t)((((hw >> 14) & 3u) << 3) | ((hw >> 7) & 7u) | ((hw & 1u) << 5));
            return;
        }
        if (j13 == 1u) {
            /* Uspm: SPMASK / SPMASKR */
            ci->flags |= C674X_IF_SPMASK;
            ci->spmask_bits = (uint8_t)(
                (((hw >> 15) & 1u) << 5) |
                (((hw >> 14) & 1u) << 4) |
                (((hw >> 9) & 1u) << 3) |
                (((hw >> 8) & 1u) << 2) |
                (((hw >> 7) & 1u) << 1) |
                (hw & 1u));
            return;
        }
    }
    if ((hw & 0x187eu) == 0x006eu) {
        /* Sx1b: BNOP RB710, CN3 (j12=0,j11=0,j6=1,j5=1,j4=0,j3=1,j2=1,j1=1) */
        ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
        ci->flags |= C674X_IF_BNOP;
        ci->span = (uint8_t)(1u + ((hw >> 13) & 7u));
        return;
    }
    /* LSD* / Lx* / Sx* / Dx*: unit field in bits 4:3 (00=L, 01=S, 10=D) */
    {
        uint32_t u = (hw >> 3) & 3u;
        if (u == 0u) ci->unit_bit = s ? C674X_UNIT_L2 : C674X_UNIT_L1;
        else if (u == 1u) ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
        else if (u == 2u) ci->unit_bit = s ? C674X_UNIT_D2 : C674X_UNIT_D1;
        /* LSDx1c predicate: j12=0,j11=1,j10=0,j6=1,j5=1,j2=1,j1=1 */
        if ((hw & 0x1c66u) == 0x0866u) {
            uint32_t cc = (hw >> 14) & 3u;
            ci->pred_reg = (cc >= 2u) ? (int8_t)C674X_REG_B(0u) : (int8_t)C674X_REG_A(0u);
            ci->pred_inv = (uint8_t)(cc & 1u);
        }
    }
}

/* ---- Standard 32-bit Instruction Metadata Decoding ---- */

static void add_dp_late_regs(struct c674x_insn *ci, uint8_t reg_lo, int is_pair)
{
    if (ci->late_count < 4u) ci->late_regs[ci->late_count++] = reg_lo;
    if (is_pair && ci->late_count < 4u) ci->late_regs[ci->late_count++] = (uint8_t)(reg_lo + 1u);
}

static void decode_meta32(struct c674x_insn *ci, uint32_t w, uint8_t prot, uint8_t hdrpkt)
{
    uint32_t creg = (w >> 29) & 7u;
    uint32_t z = (w >> 28) & 1u;
    uint32_t s = (w >> 1) & 1u;
    uint32_t x = (w >> 12) & 1u;
    uint32_t low3 = (w >> 2) & 7u;

    ci->raw = w;
    ci->length = 4u;
    ci->is16 = 0u;
    ci->unit_bit = 0u;
    ci->span = 1u;
    ci->flags = 0u;
    ci->hdr_rs = 0u;
    ci->hdr_dsz = 0u;
    ci->hdr_br_sat = (uint8_t)(((prot & 1u) << 2) | ((hdrpkt & 1u) << 3));
    ci->loop_kind = 0u;
    ci->loop_ii = 0u;
    ci->spkernel_kfstg = 0u;
    ci->spmask_bits = 0u;
    ci->pred_reg = (creg != 0u && creg != 7u) ? decode_creg_pred(creg) : -1;
    ci->pred_inv = (ci->pred_reg >= 0) ? (uint8_t)z : 0u;
    ci->ready_cycles = 1u;
    ci->late_count = 0u;

    switch (low3) {
    case 1u: /* Short .D loads + STDW */
    case 5u: /* Short .D stores + LDBU + LDNW */
    {
        uint32_t y = (w >> 7) & 1u;
        uint32_t op = (w >> 4) & 7u;
        uint32_t bit8 = (w >> 8) & 1u;
        int is_load;
        ci->unit_bit = y ? C674X_UNIT_D2 : C674X_UNIT_D1;
        if (low3 == 1u) {
            is_load = !(bit8 != 0u && op == 4u); /* STDW has bit8=1, op=4 */
        } else {
            is_load = (op == 1u) || (bit8 != 0u && op == 3u); /* LDBU (op=1), LDNW (bit8=1, op=3) */
        }
        if (is_load) {
            ci->flags |= C674X_IF_LOAD;
            if (prot) ci->span = 5u;
        } else {
            ci->flags |= C674X_IF_STORE;
        }
        return;
    }
    case 3u: /* Long .D loads (B14/B15) */
        ci->unit_bit = C674X_UNIT_D2;
        ci->flags |= C674X_IF_LOAD;
        if (prot) ci->span = 5u;
        return;
    case 7u: /* Long .D stores / LDBU / ADDAB/ADDAH/ADDAW */
        if (creg == 0u && z == 1u) {
            /* ADDAB/ADDAH/ADDAW long-offset */
            ci->unit_bit = s ? C674X_UNIT_D2 : C674X_UNIT_D1;
            return;
        }
        ci->unit_bit = C674X_UNIT_D2;
        if (((w >> 4) & 7u) == 1u) {
            ci->flags |= C674X_IF_LOAD;
            if (prot) ci->span = 5u;
        } else {
            ci->flags |= C674X_IF_STORE;
        }
        return;
    case 2u: /* .S: MVK/MVKH/EXT/EXTU/SET/CLR */
        ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
        return;
    case 4u: /* B, CALLP, ADDK, .M ext, .D ext, .S ext */
        if ((w & 0x0000007cu) == 0x00000010u) {
            ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
            if (creg == 0u && z == 1u) ci->span = 6u; /* CALLP */
            return;
        }
        if ((w & 0x0000007cu) == 0x00000050u) {
            ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
            return;
        }
        {
            uint32_t op11_5 = (w >> 5) & 0x7fu;
            if (op11_5 < 0x40u) {
                ci->unit_bit = s ? C674X_UNIT_M2 : C674X_UNIT_M1;
                if ((w & 0x00000ffcu) == 0x000005b0u && !(creg == 0u && z == 1u)) {
                    /* MPYSPDP: ready_cycles = 2, reads src1 (SP) and src2 (DP pair) */
                    uint8_t r1 = (uint8_t)((s ? 32u : 0u) + bits_u32(w, 13u, 5u));
                    uint8_t r2 = (uint8_t)(((s ^ x) ? 32u : 0u) + (bits_u32(w, 18u, 5u) & 0x1eu));
                    ci->ready_cycles = 2u;
                    add_dp_late_regs(ci, r1, 0);
                    add_dp_late_regs(ci, r2, 1);
                }
            } else if (op11_5 < 0x60u) {
                ci->unit_bit = s ? C674X_UNIT_D2 : C674X_UNIT_D1;
            } else {
                ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
            }
        }
        return;
    case 6u: /* .L unit + .S FP add/sub */
    {
        uint32_t op = w & 0x00000ffcu;
        if (op == 0x00000e18u || op == 0x00000e38u || op == 0x00000e58u
            || op == 0x00000e78u || op == 0x00000eb8u || op == 0x00000ef8u) {
            ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
        } else {
            ci->unit_bit = s ? C674X_UNIT_L2 : C674X_UNIT_L1;
        }
        if (op == 0x00000318u || op == 0x00000338u || op == 0x00000e58u
            || op == 0x00000e78u || op == 0x00000ef8u) {
            uint8_t r1 = (uint8_t)((s ? 32u : 0u) + (bits_u32(w, 13u, 5u) & 0x1eu));
            uint8_t r2 = (uint8_t)(((s ^ x) ? 32u : 0u) + (bits_u32(w, 18u, 5u) & 0x1eu));
            ci->ready_cycles = 2u;
            add_dp_late_regs(ci, r1, 1);
            add_dp_late_regs(ci, r2, 1);
        } else if (op == 0x000003b8u) {
            /* SUBDP.L Src1PairX, Src2PairLocal */
            uint8_t r1 = (uint8_t)(((s ^ x) ? 32u : 0u) + (bits_u32(w, 13u, 5u) & 0x1eu));
            uint8_t r2 = (uint8_t)((s ? 32u : 0u) + (bits_u32(w, 18u, 5u) & 0x1eu));
            ci->ready_cycles = 2u;
            add_dp_late_regs(ci, r1, 1);
            add_dp_late_regs(ci, r2, 1);
        }
        return;
    }
    case 0u: /* No-unit, .S, .M, .D */
    default:
        if ((w & 0xfffffffcu) == 0x0001e000u) {
            ci->flags |= C674X_IF_IDLE;
            return;
        }
        if ((w & 0xfffe1ffcu) == 0x00000000u) {
            ci->span = (uint8_t)(1u + bits_u32(w, 13u, 4u));
            return;
        }
        if ((w & 0xfffffffcu) == 0x10004000u || (w & 0xfffffffcu) == 0x10006000u
            || (w & 0xfffffffcu) == 0x10000000u || (w & 0xfffffffcu) == 0x10002000u) {
            return; /* DINT / RINT / SWE / SWENR */
        }
        /* SPLOOP / SPLOOPD / SPLOOPW / SPKERNEL / SPKERNELR / SPMASK / SPMASKR */
        if ((w & 0x00031ffcu) == 0x00030000u) {
            uint32_t sub = (w >> 13) & 7u;
            if ((sub == 0u || sub == 1u) && (w & 0xfc000000u) == 0u) {
                /* SPMASK (sub=0) / SPMASKR (sub=1) */
                ci->flags |= C674X_IF_SPMASK;
                ci->spmask_bits = (uint8_t)bits_u32(w, 18u, 8u);
                return;
            }
            if (sub == 2u && (w & 0xf03c0000u) == 0u) {
                ci->flags |= C674X_IF_SPKERNEL;
                ci->spkernel_kfstg = (uint8_t)bits_u32(w, 22u, 6u);
                return;
            }
            if (sub == 3u && (w & 0xfffc0000u) == 0u) {
                ci->flags |= C674X_IF_SPKERNELR;
                return;
            }
            if (sub == 4u && (w & 0x007c0000u) == 0u) {
                ci->loop_kind = 1u; /* SPLOOP */
                ci->loop_ii = (uint8_t)(bits_u32(w, 23u, 5u) + 1u);
                return;
            }
            if (sub == 5u && (w & 0x007c0000u) == 0u) {
                ci->loop_kind = 2u; /* SPLOOPD */
                ci->loop_ii = (uint8_t)(bits_u32(w, 23u, 5u) + 1u);
                return;
            }
            if (sub == 7u && creg != 0u && (w & 0x007c0000u) == 0u) {
                ci->loop_kind = 3u; /* SPLOOPW */
                ci->loop_ii = (uint8_t)(bits_u32(w, 23u, 5u) + 1u);
                return;
            }
        }
        /* BNOP disp: (w & 0x1ffc) == 0x0120 */
        if ((w & 0x00001ffcu) == 0x00000120u) {
            ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
            ci->flags |= C674X_IF_BNOP;
            ci->span = (uint8_t)(1u + bits_u32(w, 13u, 3u));
            return;
        }
        /* BNOP reg: (w & 0x0f830ffe) == 0x00800362 */
        if ((w & 0x0f830ffeu) == 0x00800362u) {
            ci->unit_bit = C674X_UNIT_S2;
            ci->flags |= C674X_IF_BNOP;
            ci->span = (uint8_t)(1u + bits_u32(w, 13u, 3u));
            return;
        }
        /* ADDKPC: (w & 0x1ffe) == 0x0162 */
        if ((w & 0x00001ffeu) == 0x00000162u) {
            ci->unit_bit = C674X_UNIT_S2;
            ci->span = (uint8_t)(1u + bits_u32(w, 13u, 3u));
            return;
        }
        /* Distinguish .M (bits[6:5]==00), .S (bits[5]==1), .D (bits[6:5]==10) */
        {
            uint32_t b65 = (w >> 5) & 3u;
            if (b65 == 0u) {
                ci->unit_bit = s ? C674X_UNIT_M2 : C674X_UNIT_M1;
                if ((w & 0x00000ffcu) == 0x00000700u) {
                    /* MPYDP: ready_cycles = 4 */
                    uint8_t r1 = (uint8_t)((s ? 32u : 0u) + (bits_u32(w, 13u, 5u) & 0x1eu));
                    uint8_t r2 = (uint8_t)(((s ^ x) ? 32u : 0u) + (bits_u32(w, 18u, 5u) & 0x1eu));
                    ci->ready_cycles = 4u;
                    add_dp_late_regs(ci, r1, 1);
                    add_dp_late_regs(ci, r2, 1);
                }
            } else if ((b65 & 1u) != 0u) {
                ci->unit_bit = s ? C674X_UNIT_S2 : C674X_UNIT_S1;
                {
                    uint32_t op = w & 0x00000ffcu;
                    if (op == 0x00000a20u || op == 0x00000a60u || op == 0x00000aa0u) {
                        /* CMPEQDP / CMPGTDP / CMPLTDP: ready_cycles = 2 */
                        uint8_t r1 = (uint8_t)((s ? 32u : 0u) + (bits_u32(w, 13u, 5u) & 0x1eu));
                        uint8_t r2 = (uint8_t)(((s ^ x) ? 32u : 0u) + (bits_u32(w, 18u, 5u) & 0x1eu));
                        ci->ready_cycles = 2u;
                        add_dp_late_regs(ci, r1, 1);
                        add_dp_late_regs(ci, r2, 1);
                    }
                }
            } else {
                ci->unit_bit = s ? C674X_UNIT_D2 : C674X_UNIT_D1;
            }
        }
        return;
    }
}

/* ---- Execute-Packet Fetch ---- */

struct c674x_packet {
    uint32_t start_pc;
    uint32_t next_pc;
    uint8_t span;
    uint8_t count;
    uint8_t spmask_bits;
    int8_t sploop_idx;
    int8_t idle_idx;
    struct c674x_insn insns[8];
};

static uint32_t skip_header_if_needed(const struct c674x_cpu *cpu, uint32_t cur)
{
    if ((cur & 31u) == 28u && in_l2(cpu, cur, 4u)) {
        if ((read_l2_u32(cpu, cur) >> 28) == 0xeu) {
            return cur + 4u;
        }
    }
    return cur;
}

static int fetch_packet(struct c674x_cpu *cpu, uint32_t start_pc, struct c674x_packet *pkt)
{
    struct c674x_insn raw_insns[8];
    uint8_t raw_count = 0u;
    uint32_t cur = skip_header_if_needed(cpu, start_pc);
    uint8_t max_span = 1u;
    uint8_t spmask_bits = 0u;
    uint8_t i, out_idx;

    for (;;) {
        uint32_t base, hdr_addr, hdr = 0u;
        uint8_t is_hdrpkt = 0u, is16 = 0u, rs = 0u, dsz = 0u, br = 0u, sat = 0u, prot = 0u;
        int parallel;
        uint32_t off;

        if (!in_l2(cpu, cur, 2u)) {
            fault_insn(cpu, C674X_FAULT_BUS, cur, 0u, cur);
            return 0;
        }
        base = cur & ~31u;
        off = cur - base;
        hdr_addr = base + 28u;
        if (in_l2(cpu, hdr_addr, 4u)) {
            hdr = read_l2_u32(cpu, hdr_addr);
            if ((hdr >> 28) == 0xeu) {
                is_hdrpkt = 1u;
                prot = (uint8_t)((hdr >> 20) & 1u);
                rs = (uint8_t)((hdr >> 19) & 1u);
                dsz = (uint8_t)((hdr >> 16) & 7u);
                br = (uint8_t)((hdr >> 15) & 1u);
                sat = (uint8_t)((hdr >> 14) & 1u);
                is16 = (off < 28u && (((hdr >> (21u + (off >> 2))) & 1u) != 0u)) ? 1u : 0u;
            }
        }
        if (raw_count >= 8u) {
            fault_insn(cpu, C674X_FAULT_DECODE, start_pc, 0u, start_pc);
            return 0;
        }
        if (is16) {
            uint32_t word = read_l2_u32(cpu, cur & ~3u);
            uint16_t hw = (uint16_t)(((cur & 2u) == 0u) ? (word & 0xffffu) : (word >> 16));
            raw_insns[raw_count].addr = cur;
            decode_meta16(&raw_insns[raw_count], hw, rs, dsz, br, sat, prot);
            parallel = ((hdr >> (off >> 1)) & 1u) != 0u;
            cur += 2u;
        } else {
            uint32_t word;
            if ((cur & 3u) != 0u || !in_l2(cpu, cur, 4u)) {
                fault_insn(cpu, C674X_FAULT_BUS, cur, 0u, cur);
                return 0;
            }
            word = read_l2_u32(cpu, cur);
            raw_insns[raw_count].addr = cur;
            decode_meta32(&raw_insns[raw_count], word, prot, is_hdrpkt);
            parallel = (word & 1u) != 0u;
            cur += 4u;
        }
        raw_count++;
        cur = skip_header_if_needed(cpu, cur);
        if (!parallel) break;
    }

    pkt->start_pc = start_pc;
    pkt->next_pc = cur;
    pkt->sploop_idx = -1;
    pkt->idle_idx = -1;
    out_idx = 0u;

    /* Order: non-stores before stores (loads read before parallel stores write) */
    for (i = 0u; i < raw_count; ++i) {
        if ((raw_insns[i].flags & C674X_IF_STORE) == 0u) {
            raw_insns[i].packet_next = cur;
            pkt->insns[out_idx] = raw_insns[i];
            if (raw_insns[i].span > max_span) max_span = raw_insns[i].span;
            if (raw_insns[i].loop_kind != 0u) pkt->sploop_idx = (int8_t)out_idx;
            if ((raw_insns[i].flags & C674X_IF_IDLE) != 0u) pkt->idle_idx = (int8_t)out_idx;
            if ((raw_insns[i].flags & C674X_IF_SPMASK) != 0u) spmask_bits |= raw_insns[i].spmask_bits;
            out_idx++;
        }
    }
    for (i = 0u; i < raw_count; ++i) {
        if ((raw_insns[i].flags & C674X_IF_STORE) != 0u) {
            raw_insns[i].packet_next = cur;
            pkt->insns[out_idx] = raw_insns[i];
            if (raw_insns[i].span > max_span) max_span = raw_insns[i].span;
            out_idx++;
        }
    }
    pkt->count = out_idx;
    pkt->span = max_span;
    pkt->spmask_bits = spmask_bits;
    return 1;
}

/* ---- Compact 16-bit Instruction Execution ---- */

static inline uint8_t creg3(uint32_t side, uint32_t rs, uint32_t r3)
{
    return (uint8_t)((side ? 32u : 0u) + (rs ? 16u : 0u) + (r3 & 7u));
}

static inline uint8_t creg_pair2(uint32_t side, uint32_t rs, uint32_t r2)
{
    return (uint8_t)((side ? 32u : 0u) + (rs ? 16u : 0u) + ((r2 & 3u) << 1));
}

/* Execute compact Doff4 / Dind / Dinc / Ddec (Figures C-8..C-15) */
static void exec_compact_ldst(struct c674x_cpu *cpu, const struct c674x_insn *ci, uint16_t hw)
{
    uint32_t s = hw & 1u;
    uint32_t ldst = (hw >> 3) & 1u;
    uint32_t sz = (hw >> 9) & 1u;
    uint32_t t = (hw >> 12) & 1u;
    uint32_t j10 = (hw >> 10) & 1u;
    uint32_t j11 = (hw >> 11) & 1u;
    uint32_t dsz = ci->hdr_dsz;
    uint32_t rs = ci->hdr_rs;
    uint32_t ptr_idx = 4u + ((hw >> 7) & 3u);
    uint8_t ptr_slot = (uint8_t)((s ? 32u : 0u) + ptr_idx);
    uint32_t ptr_val = cpu->gpr[ptr_slot];

    /* Determine access kind:
     * 0=W(4B), 1=BU(1B), 2=B(1B s), 3=HU(2B), 4=H(2B s), 5=NW(4B na), 6=DW(8B), 7=NDW(8B na) */
    int kind;
    unsigned scale;
    int is_dw = (sz == 0u && dsz >= 4u);

    if (is_dw) {
        uint32_t na = (hw >> 4) & 1u;
        kind = na ? 7 : 6;
        scale = (na && !(j10 && j11)) ? 0u : 3u;
    } else if (sz == 0u) {
        kind = 0; /* LDW / STW */
        scale = 2u;
    } else {
        switch (dsz) {
        case 0u: kind = 1; scale = 0u; break; /* LDBU / STB */
        case 1u: kind = 2; scale = 0u; break; /* LDB / STB */
        case 2u: kind = 3; scale = 1u; break; /* LDHU / STH */
        case 3u: kind = 4; scale = 1u; break; /* LDH / STH */
        case 4u: kind = 0; scale = 2u; break; /* LDW / STW */
        case 5u: kind = 2; scale = 0u; break; /* LDB / STB */
        case 6u: kind = 5; scale = 2u; break; /* LDNW / STNW */
        default: kind = 4; scale = 1u; break; /* LDH / STH */
        }
    }

    /* Compute offset, transfer address, and optional pointer update */
    {
        uint32_t delta, eff, xfer_addr;
        int update_ptr = 0;

        if (j10 == 0u) {
            /* Doff4 / Doff4DW: *ptr[ucst4] */
            uint32_t ucst4 = (j11 << 3) | ((hw >> 13) & 7u);
            delta = ucst4 << scale;
            eff = wrap_address(cpu, ptr_val, delta, ptr_idx, s);
            xfer_addr = eff;
        } else if (j11 == 0u) {
            /* Dind / DindDW: *ptr[offR] */
            uint8_t off_slot = creg3(s, rs, (hw >> 13) & 7u);
            delta = cpu->gpr[off_slot] << scale;
            eff = wrap_address(cpu, ptr_val, delta, ptr_idx, s);
            xfer_addr = eff;
        } else {
            /* j11=1, j10=1: j15=1 is Dstk (handled by caller), j14=0 is Dinc, j14=1 is Ddec */
            uint32_t ucst2 = ((hw >> 13) & 1u) + 1u;
            uint32_t j14 = (hw >> 14) & 1u;
            delta = ucst2 << scale;
            if (j14) {
                /* Ddec / DdecDW: *--ptr[ucst2] */
                eff = wrap_address(cpu, ptr_val, (uint32_t)(0u - delta), ptr_idx, s);
                xfer_addr = eff;
            } else {
                /* Dinc / DincDW: *ptr++[ucst2] */
                eff = wrap_address(cpu, ptr_val, delta, ptr_idx, s);
                xfer_addr = ptr_val;
            }
            update_ptr = 1;
        }

        if (update_ptr) {
            schedule_write(cpu, 1u, ptr_slot, eff, 0xffffffffu);
        }

        if (is_dw) {
            uint8_t pair = creg_pair2(t, rs, (hw >> 5) & 3u);
            if (ldst) {
                uint64_t val = (kind == 7)
                    ? mem_read_nonalign64(cpu, xfer_addr, ptr_idx, s)
                    : mem_read(cpu, xfer_addr, 8u);
                schedule_write_pair(cpu, 5u, 5u, pair, val);
            } else {
                uint64_t val = ((uint64_t)cpu->gpr[pair + 1u] << 32) | (uint64_t)cpu->gpr[pair];
                if (kind == 7) mem_write_nonalign64(cpu, xfer_addr, val, ptr_idx, s);
                else mem_write(cpu, xfer_addr, 8u, val);
            }
        } else {
            uint8_t dslot = creg3(t, rs, (hw >> 4) & 7u);
            if (ldst) {
                uint32_t val;
                switch (kind) {
                case 0: val = (uint32_t)mem_read(cpu, xfer_addr & ~3u, 4u); break;
                case 1: val = (uint32_t)mem_read(cpu, xfer_addr, 1u); break;
                case 2: val = (uint32_t)sext32((uint32_t)mem_read(cpu, xfer_addr, 1u), 8u); break;
                case 3: val = (uint32_t)mem_read(cpu, xfer_addr, 2u); break;
                case 4: val = (uint32_t)sext32((uint32_t)mem_read(cpu, xfer_addr, 2u), 16u); break;
                default: val = mem_read_nonalign32(cpu, xfer_addr, ptr_idx, s); break;
                }
                schedule_write(cpu, 5u, dslot, val, 0xffffffffu);
            } else {
                uint32_t val = cpu->gpr[dslot];
                switch (kind) {
                case 0: mem_write(cpu, xfer_addr, 4u, val); break;
                case 1:
                case 2: mem_write(cpu, xfer_addr, 1u, val & 0xffu); break;
                case 3:
                case 4: mem_write(cpu, xfer_addr, 2u, val & 0xffffu); break;
                default: mem_write_nonalign32(cpu, xfer_addr, val, ptr_idx, s); break;
                }
            }
        }
    }
}

static void exec_insn16(struct c674x_cpu *cpu, const struct c674x_insn *ci)
{
    uint16_t hw = (uint16_t)ci->raw;
    uint32_t s = hw & 1u;
    uint32_t low2 = (hw >> 1) & 3u;
    uint32_t rs = ci->hdr_rs;
    uint32_t br = ci->hdr_br_sat & 1u;
    uint32_t sat = (ci->hdr_br_sat >> 1) & 1u;
    uint32_t t = (hw >> 12) & 1u;
    uint32_t xside = s ^ t;

    /* Loop control / NOP / SPMASK handled at packet/loop level */
    if (ci->loop_kind != 0u
        || (ci->flags & (C674X_IF_SPKERNEL | C674X_IF_SPKERNELR | C674X_IF_SPMASK)) != 0u
        || (hw & 0x1fffu) == 0x0c6eu) {
        return;
    }

    if (low2 == 2u) {
        /* Dstk (Figure C-16): j15=1, j11=1, j10=1, s=1 */
        if ((hw & 0x8c07u) == 0x8c05u) {
            uint32_t ucst5 = (((hw >> 7) & 7u) << 2) | ((hw >> 13) & 3u);
            uint32_t addr = cpu->gpr[C674X_REG_B(15u)] + (ucst5 << 2);
            uint8_t dslot = creg3(t, rs, (hw >> 4) & 7u);
            if (((hw >> 3) & 1u) != 0u) {
                uint32_t val = (uint32_t)mem_read(cpu, addr & ~3u, 4u);
                schedule_write(cpu, 5u, dslot, val, 0xffffffffu);
            } else {
                mem_write(cpu, addr, 4u, cpu->gpr[dslot]);
            }
            return;
        }
        exec_compact_ldst(cpu, ci, hw);
        return;
    }

    if (low2 == 0u) {
        uint32_t j3 = (hw >> 3) & 1u;
        uint32_t j10 = (hw >> 10) & 1u;
        uint32_t j11 = (hw >> 11) & 1u;
        if (j3 == 0u && j10 == 0u) {
            /* L3 (Figure D-4): ADD / SUB / SADD / SSUB */
            uint32_t a = cpu->gpr[creg3(s, rs, (hw >> 13) & 7u)];
            uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
            uint8_t dst = creg3(s, rs, (hw >> 4) & 7u);
            if (!sat) {
                schedule_write(cpu, 1u, dst, j11 ? (a - b) : (a + b), 0xffffffffu);
            } else {
                int sflag = 0;
                int64_t wide = j11 ? ((int64_t)(int32_t)a - (int64_t)(int32_t)b)
                                   : ((int64_t)(int32_t)a + (int64_t)(int32_t)b);
                uint32_t r = sat_s32(wide, &sflag);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                if (sflag) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
            }
            return;
        }
        if (j3 == 0u && j10 == 1u) {
            /* L3i (Figure D-5): ADD imm, src2, dst */
            static const int32_t imm_tbl[16] = {
                8, 1, 2, 3, 4, 5, 6, 7, -8, -7, -6, -5, -4, -3, -2, -1
            };
            int32_t imm = imm_tbl[(j11 << 3) | ((hw >> 13) & 7u)];
            uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
            uint8_t dst = creg3(s, rs, (hw >> 4) & 7u);
            schedule_write(cpu, 1u, dst, b + (uint32_t)imm, 0xffffffffu);
            return;
        }
        if (j3 == 1u && j10 == 1u) {
            /* L2c (Figure D-7): AND/OR/XOR/CMPEQ/CMPLT/CMPGT/CMPLTU/CMPGTU */
            uint32_t a = cpu->gpr[creg3(s, rs, (hw >> 13) & 7u)];
            uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
            uint8_t dst = (uint8_t)((s ? 32u : 0u) + ((hw >> 4) & 1u));
            uint32_t op = (j11 << 2) | ((hw >> 5) & 3u);
            uint32_t r = 0u;
            switch (op) {
            case 0u: r = a & b; break;
            case 1u: r = a | b; break;
            case 2u: r = a ^ b; break;
            case 3u: r = (a == b) ? 1u : 0u; break;
            case 4u: r = ((int32_t)a < (int32_t)b) ? 1u : 0u; break;
            case 5u: r = ((int32_t)a > (int32_t)b) ? 1u : 0u; break;
            case 6u: r = (a < b) ? 1u : 0u; break;
            case 7u: r = (a > b) ? 1u : 0u; break;
            }
            schedule_write(cpu, 1u, dst, r, 0xffffffffu);
            return;
        }
        fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, hw, ci->addr);
        return;
    }

    if (low2 == 1u) {
        uint32_t j3 = (hw >> 3) & 1u;
        uint32_t j4 = (hw >> 4) & 1u;
        uint32_t j5 = (hw >> 5) & 1u;
        uint32_t j6 = (hw >> 6) & 1u;
        uint32_t j10 = (hw >> 10) & 1u;
        uint32_t j11 = (hw >> 11) & 1u;
        if (j3 == 1u && br) {
            uint32_t pce1 = ci->addr & ~31u;
            if (j5 == 0u && j4 == 1u) {
                /* Scs10: CALLP */
                int32_t disp = sext32((hw >> 6) & 0x3ffu, 10u);
                uint32_t target = pce1 + ((uint32_t)disp << 2);
                uint8_t link = s ? C674X_REG_B(3u) : C674X_REG_A(3u);
                schedule_write(cpu, 1u, link, ci->packet_next, 0xffffffffu);
                schedule_branch(cpu, target);
                return;
            }
            /* Sbs7 / Sbu8 / Sbs7c / Sbu8c */
            if (j5 == 1u && !eval_pred(cpu, ci->pred_reg, ci->pred_inv, NULL)) {
                return;
            }
            if ((hw & 0xc000u) == 0xc000u) {
                /* Sbu8 / Sbu8c: unsigned 8-bit disp << 1 */
                uint32_t disp = (hw >> 6) & 0xffu;
                schedule_branch(cpu, pce1 + (disp << 1));
            } else {
                /* Sbs7 / Sbs7c: signed 7-bit disp << 1 */
                int32_t disp = sext32((hw >> 6) & 0x7fu, 7u);
                schedule_branch(cpu, pce1 + ((uint32_t)disp << 1));
            }
            return;
        }
        if (j3 == 1u && !br) {
            if (j10 == 0u) {
                /* S3 (Figure F-22): ADD/SUB/SADD */
                uint32_t a = cpu->gpr[creg3(s, rs, (hw >> 13) & 7u)];
                uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
                uint8_t dst = creg3(s, rs, (hw >> 4) & 7u);
                if (!j11 && sat) {
                    int sflag = 0;
                    uint32_t r = sat_s32((int64_t)(int32_t)a + (int64_t)(int32_t)b, &sflag);
                    schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                    if (sflag) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                } else {
                    schedule_write(cpu, 1u, dst, j11 ? (a - b) : (a + b), 0xffffffffu);
                }
                return;
            } else {
                /* S3i (Figure F-23): SHL / SHR */
                static const uint32_t sh_tbl[8] = { 16u, 1u, 2u, 3u, 4u, 5u, 6u, 8u };
                uint32_t sh = sh_tbl[(hw >> 13) & 7u];
                uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
                uint8_t dst = creg3(s, rs, (hw >> 4) & 7u);
                uint32_t r = j11 ? (uint32_t)((int32_t)b >> sh) : (b << sh);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                return;
            }
        }
        /* j3 == 0 */
        if (j4 == 1u) {
            /* Smvk8 (Figure F-24): MVK ucst8, dst */
            uint32_t ucst8 = (((hw >> 5) & 3u) << 5) | (((hw >> 10) & 1u) << 7)
                | (((hw >> 11) & 3u) << 3) | ((hw >> 13) & 7u);
            uint8_t dst = creg3(s, rs, (hw >> 7) & 7u);
            schedule_write(cpu, 1u, dst, ucst8, 0xffffffffu);
            return;
        }
        /* j4 == 0 */
        if (j10 == 1u) {
            uint8_t r97 = creg3(s, rs, (hw >> 7) & 7u);
            uint32_t v = cpu->gpr[r97];
            uint32_t op = (j6 << 1) | j5;
            if (op == 3u) {
                /* S2sh (Figure F-26): SHL/SHR/SHRU/SSHL by reg */
                uint32_t c = cpu->gpr[creg3(s, rs, (hw >> 13) & 7u)] & 63u;
                uint32_t sub = (t << 1) | j11;
                uint32_t r;
                if (sub == 0u) r = (c >= 32u) ? 0u : (v << c);
                else if (sub == 1u) r = (c >= 32u) ? ((int32_t)v < 0 ? 0xffffffffu : 0u) : (uint32_t)((int32_t)v >> c);
                else if (sub == 2u) r = (c >= 32u) ? 0u : (v >> c);
                else {
                    int sflag = 0;
                    if (c > 31u) {
                        if (v == 0u) r = 0u;
                        else { sflag = 1; r = ((int32_t)v < 0) ? 0x80000000u : 0x7fffffffu; }
                    } else {
                        r = sat_s32((int64_t)(int32_t)v << c, &sflag);
                    }
                    if (sflag) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                }
                schedule_write(cpu, 1u, r97, r, 0xffffffffu);
                return;
            } else {
                /* Ssh5 (Figure F-25): SHL/SHR/SHRU/SSHL by ucst5 */
                uint32_t sh = (((hw >> 11) & 3u) << 3) | ((hw >> 13) & 7u);
                uint32_t r;
                if (op == 0u) r = v << sh;
                else if (op == 1u) r = (uint32_t)((int32_t)v >> sh);
                else if (!sat) r = v >> sh;
                else {
                    int sflag = 0;
                    r = sat_s32((int64_t)(int32_t)v << sh, &sflag);
                    if (sflag) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                }
                schedule_write(cpu, 1u, r97, r, 0xffffffffu);
                return;
            }
        } else {
            /* j10 == 0: Sc5 (Figure F-27) & S2ext (Figure F-28) */
            uint8_t r97 = creg3(s, rs, (hw >> 7) & 7u);
            uint32_t v = cpu->gpr[r97];
            uint32_t op = (j6 << 1) | j5;
            if (op == 3u) {
                /* S2ext */
                uint8_t dst = creg3(s, rs, (hw >> 13) & 7u);
                uint32_t sub = (t << 1) | j11;
                uint32_t r;
                if (sub == 0u) r = (uint32_t)sext32(v, 16u);
                else if (sub == 1u) r = (uint32_t)sext32(v, 8u);
                else if (sub == 2u) r = v & 0xffffu;
                else r = v & 0xffu;
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                return;
            } else {
                uint32_t bit = (((hw >> 11) & 3u) << 3) | ((hw >> 13) & 7u);
                if (op == 0u) {
                    /* EXTU r97, bit, 31, A0/B0 */
                    uint8_t acc = s ? C674X_REG_B(0u) : C674X_REG_A(0u);
                    schedule_write(cpu, 1u, acc, (v << bit) >> 31, 0xffffffffu);
                } else if (op == 1u) {
                    /* SET bit */
                    schedule_write(cpu, 1u, r97, v | (1u << bit), 0xffffffffu);
                } else {
                    /* CLR bit */
                    schedule_write(cpu, 1u, r97, v & ~(1u << bit), 0xffffffffu);
                }
                return;
            }
        }
    }

    /* low2 == 3u */
    if ((hw & 0x001eu) == 0x001eu) {
        /* M3 (Figure E-5): MPY/MPYH/MPYLH/MPYHL + SMPY* (latency 2) */
        uint32_t a = cpu->gpr[creg3(s, rs, (hw >> 13) & 7u)];
        uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
        uint8_t dst = creg_pair2(s, rs, (hw >> 10) & 3u);
        uint32_t op = (hw >> 5) & 3u;
        int32_t x = (op & 1u) ? ((int32_t)a >> 16) : sext32(a, 16u);
        int32_t y = ((op == 1u) || (op == 2u)) ? ((int32_t)b >> 16) : sext32(b, 16u);
        /* Wait: check M3 op mapping in c6000_compact.sinc lines 812-819:
         * j6=0,j5=0 (0): MPY (lo*lo)
         * j6=0,j5=1 (1): MPYH (hi*hi)
         * j6=1,j5=0 (2): MPYLH (lo*hi)
         * j6=1,j5=1 (3): MPYHL (hi*lo) */
        if (op == 0u) { x = sext32(a, 16u); y = sext32(b, 16u); }
        else if (op == 1u) { x = (int32_t)a >> 16; y = (int32_t)b >> 16; }
        else if (op == 2u) { x = sext32(a, 16u); y = (int32_t)b >> 16; }
        else { x = (int32_t)a >> 16; y = sext32(b, 16u); }
        if (!sat) {
            schedule_write(cpu, 2u, dst, (uint32_t)(x * y), 0xffffffffu);
        } else {
            int sflag = 0;
            uint32_t r = smpy16_op(x, y, &sflag);
            schedule_write(cpu, 2u, dst, r, 0xffffffffu);
            if (sflag) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u);
        }
        return;
    }

    if ((hw & 0x087fu) == 0x0077u) {
        /* Dpp (Figure C-21): j11=0, j6:0 = 0b1110111 */
        uint32_t ucst2 = ((hw >> 13) & 1u) + 1u;
        uint32_t sp = cpu->gpr[C674X_REG_B(15u)];
        uint32_t r4 = (hw >> 7) & 0xfu;
        uint32_t j15 = (hw >> 15) & 1u;
        uint32_t j14 = (hw >> 14) & 1u;
        if (!j15) {
            uint8_t dslot = (uint8_t)((t ? 32u : 0u) + r4);
            if (!j14) {
                /* STW r, *B15--[ucst2] */
                mem_write(cpu, sp, 4u, cpu->gpr[dslot]);
                schedule_write(cpu, 1u, C674X_REG_B(15u), sp - (ucst2 << 2), 0xffffffffu);
            } else {
                /* LDW *++B15[ucst2], r */
                uint32_t nsp = sp + (ucst2 << 2);
                schedule_write(cpu, 1u, C674X_REG_B(15u), nsp, 0xffffffffu);
                schedule_write(cpu, 5u, dslot, (uint32_t)mem_read(cpu, nsp & ~3u, 4u), 0xffffffffu);
            }
        } else {
            uint8_t pair = (uint8_t)((t ? 32u : 0u) + (r4 & 0x0eu));
            if (!j14) {
                /* STDW pair, *B15--[ucst2] */
                uint64_t val = ((uint64_t)cpu->gpr[pair + 1u] << 32) | (uint64_t)cpu->gpr[pair];
                mem_write(cpu, sp, 8u, val);
                schedule_write(cpu, 1u, C674X_REG_B(15u), sp - (ucst2 << 3), 0xffffffffu);
            } else {
                /* LDDW *++B15[ucst2], pair */
                uint32_t nsp = sp + (ucst2 << 3);
                schedule_write(cpu, 1u, C674X_REG_B(15u), nsp, 0xffffffffu);
                schedule_write_pair(cpu, 5u, 5u, pair, mem_read(cpu, nsp, 8u));
            }
        }
        return;
    }

    if ((hw & 0x187eu) == 0x006eu) {
        /* Sx1b (Figure F-32): BNOP RB710, CN3 */
        uint8_t r = (uint8_t)(32u + ((hw >> 7) & 0xfu));
        schedule_branch(cpu, cpu->gpr[r]);
        return;
    }

    if ((hw & 0x1c7eu) == 0x0c76u) {
        /* Dx5p (Figure C-19): ADDAW / SUBAW B15, ucst5, B15 */
        uint32_t ucst5 = (((hw >> 8) & 3u) << 3) | ((hw >> 13) & 7u);
        uint32_t sp = cpu->gpr[C674X_REG_B(15u)];
        uint32_t r = ((hw >> 7) & 1u) ? (sp - (ucst5 << 2)) : (sp + (ucst5 << 2));
        schedule_write(cpu, 1u, C674X_REG_B(15u), r, 0xffffffffu);
        return;
    }

    /* LSDmvto / LSDmvfr (Figures G-1/G-2): j5=0, j2=1, j1=1 */
    if (((hw >> 5) & 1u) == 0u) {
        uint32_t j6 = (hw >> 6) & 1u;
        if (j6 == 0u) {
            /* LSDmvto: MV RMVTo (5-bit in 11:7, side = xside), RA15 (3-bit in 15:13, rs) */
            uint8_t src = (uint8_t)((xside ? 32u : 0u) + ((hw >> 7) & 31u));
            uint8_t dst = creg3(s, rs, (hw >> 13) & 7u);
            schedule_write(cpu, 1u, dst, cpu->gpr[src], 0xffffffffu);
        } else {
            /* LSDmvfr: MV RX97 (3-bit in 9:7, rs, xside), RMVFr (5-bit = j11:10 << 3 | j15:13, s) */
            uint8_t src = creg3(xside, rs, (hw >> 7) & 7u);
            uint32_t dst_idx = (((hw >> 10) & 3u) << 3) | ((hw >> 13) & 7u);
            uint8_t dst = (uint8_t)((s ? 32u : 0u) + dst_idx);
            schedule_write(cpu, 1u, dst, cpu->gpr[src], 0xffffffffu);
        }
        return;
    }

    /* j5 == 1, j2 == 1, j1 == 1 */
    {
        uint32_t j6 = (hw >> 6) & 1u;
        uint32_t u = (hw >> 3) & 3u;
        uint32_t j10 = (hw >> 10) & 1u;
        uint32_t j11 = (hw >> 11) & 1u;

        if (j6 == 0u) {
            if (u == 2u) {
                if (j10 == 0u) {
                    /* Dx2op (Figure C-17): ADD/SUB RA15, RX97, RA15 */
                    uint8_t r15 = creg3(s, rs, (hw >> 13) & 7u);
                    uint32_t a = cpu->gpr[r15];
                    uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
                    schedule_write(cpu, 1u, r15, j11 ? (a - b) : (a + b), 0xffffffffu);
                } else {
                    /* Dx5 (Figure C-18): ADDAW B15, ucst5, RA97 */
                    uint32_t ucst5 = (((hw >> 11) & 3u) << 3) | ((hw >> 13) & 7u);
                    uint8_t dst = creg3(s, rs, (hw >> 7) & 7u);
                    schedule_write(cpu, 1u, dst, cpu->gpr[C674X_REG_B(15u)] + (ucst5 << 2), 0xffffffffu);
                }
                return;
            }
            if (u == 0u) {
                if (j10 == 1u) {
                    /* Lx5 (Figure D-8): MVK scst5, RA97 */
                    uint32_t raw5 = (t << 4) | (j11 << 3) | ((hw >> 13) & 7u);
                    int32_t imm = sext32(raw5, 5u);
                    uint8_t dst = creg3(s, rs, (hw >> 7) & 7u);
                    schedule_write(cpu, 1u, dst, (uint32_t)imm, 0xffffffffu);
                } else if (t == 0u) {
                    /* Lx3c (Figure D-9): CMPEQ ucst3, RA97, A0/A1/B0/B1 */
                    uint32_t imm = (hw >> 13) & 7u;
                    uint32_t v = cpu->gpr[creg3(s, rs, (hw >> 7) & 7u)];
                    uint8_t dst = (uint8_t)((s ? 32u : 0u) + j11);
                    schedule_write(cpu, 1u, dst, (imm == v) ? 1u : 0u, 0xffffffffu);
                } else {
                    /* Lx1c (Figure D-10): CMPLT/CMPGT/CMPLTU/CMPGTU ucst1, RA97, A0/A1/B0/B1 */
                    uint32_t imm = (hw >> 13) & 1u;
                    uint32_t v = cpu->gpr[creg3(s, rs, (hw >> 7) & 7u)];
                    uint8_t dst = (uint8_t)((s ? 32u : 0u) + j11);
                    uint32_t op = (hw >> 14) & 3u;
                    uint32_t r;
                    if (op == 0u) r = ((int32_t)imm < (int32_t)v) ? 1u : 0u;
                    else if (op == 1u) r = ((int32_t)imm > (int32_t)v) ? 1u : 0u;
                    else if (op == 2u) r = (imm < v) ? 1u : 0u;
                    else r = (imm > v) ? 1u : 0u;
                    schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                }
                return;
            }
            if (u == 1u) {
                if (j10 == 0u) {
                    /* Sx2op (Figure F-29): ADD/SUB RA15, RX97, RA15 */
                    uint8_t r15 = creg3(s, rs, (hw >> 13) & 7u);
                    uint32_t a = cpu->gpr[r15];
                    uint32_t b = cpu->gpr[creg3(xside, rs, (hw >> 7) & 7u)];
                    schedule_write(cpu, 1u, r15, j11 ? (a - b) : (a + b), 0xffffffffu);
                } else {
                    /* Sx5 (Figure F-30): ADDK ucst5, RA97 */
                    uint32_t ucst5 = (((hw >> 11) & 3u) << 3) | ((hw >> 13) & 7u);
                    uint8_t r97 = creg3(s, rs, (hw >> 7) & 7u);
                    schedule_write(cpu, 1u, r97, cpu->gpr[r97] + ucst5, 0xffffffffu);
                }
                return;
            }
        } else {
            /* j6 == 1, j5 == 1, j2 == 1, j1 == 1: LSDx1c / LSDx1 / Dx1 / Lx1 / Sx1 */
            if (t == 0u && j11 == 1u && j10 == 0u) {
                /* LSDx1c (Figure G-3): predicated MVK ucst1, RA97 */
                if (eval_pred(cpu, ci->pred_reg, ci->pred_inv, NULL)) {
                    uint8_t dst = creg3(s, rs, (hw >> 7) & 7u);
                    schedule_write(cpu, 1u, dst, (hw >> 13) & 1u, 0xffffffffu);
                }
                return;
            }
            if (t == 1u && j11 == 1u && j10 == 0u) {
                uint32_t op = (hw >> 13) & 7u;
                uint8_t r97 = creg3(s, rs, (hw >> 7) & 7u);
                uint32_t v = cpu->gpr[r97];
                switch (op) {
                case 0u: schedule_write(cpu, 1u, r97, 0u, 0xffffffffu); return;
                case 1u: schedule_write(cpu, 1u, r97, 1u, 0xffffffffu); return;
                case 2u: /* Lx1 / Sx1: SUB 0, r97, r97 */
                    if (u == 0u || u == 1u) {
                        schedule_write(cpu, 1u, r97, 0u - v, 0xffffffffu);
                        return;
                    }
                    break;
                case 3u: /* Dx1 / Lx1 / Sx1: r97 - 1 */
                    schedule_write(cpu, 1u, r97, v - 1u, 0xffffffffu);
                    return;
                case 5u: /* LSDx1: r97 + 1 */
                    schedule_write(cpu, 1u, r97, v + 1u, 0xffffffffu);
                    return;
                case 6u: /* Sx1: MVC.S2 RA97, ILC */
                    if (u == 1u && s == 1u) {
                        schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_ILC), v, 0xffffffffu);
                        schedule_write(cpu, 4u, C674X_REG_PIPE_ILC, v, 0xffffffffu);
                        return;
                    }
                    break;
                case 7u: /* LSDx1: r97 ^ 1 */
                    schedule_write(cpu, 1u, r97, v ^ 1u, 0xffffffffu);
                    return;
                default: break;
                }
            }
        }
    }

    fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, hw, ci->addr);
}

/* ---- Standard 32-bit Instruction Execution ---- */

static void exec_ldst32_short(struct c674x_cpu *cpu, uint32_t w, uint32_t low3)
{
    uint32_t s = (w >> 1) & 1u;
    uint32_t y = (w >> 7) & 1u;
    uint32_t bit8 = (w >> 8) & 1u;
    uint32_t op = (w >> 4) & 7u;
    uint32_t mode = (w >> 9) & 0xfu;
    uint32_t base_idx = bits_u32(w, 18u, 5u);
    uint8_t base_slot = (uint8_t)((y ? 32u : 0u) + base_idx);
    uint32_t base_val = cpu->gpr[base_slot];
    uint32_t off_raw = bits_u32(w, 13u, 5u);
    uint32_t dst_raw = bits_u32(w, 23u, 5u);
    uint8_t data_slot = (uint8_t)((s ? 32u : 0u) + dst_raw);
    uint8_t pair_slot = (uint8_t)((s ? 32u : 0u) + (dst_raw & 0x1eu));
    uint32_t off_val = ((mode & 4u) != 0u) ? cpu->gpr[(y ? 32u : 0u) + off_raw] : off_raw;
    unsigned scale;
    uint32_t delta, eff, xfer_addr;

    /* Determine access scale */
    if (low3 == 1u) {
        if (bit8) {
            /* LDNDW (op=2): scbit=bit23 selects 0 or 3; STDW (op=4) / LDDW (op=6): scale 3 */
            scale = (op == 2u) ? (((w >> 23) & 1u) ? 3u : 0u) : 3u;
        } else {
            /* LDHU (0):1, LDB (2):0, LDH (4):1, LDW (6):2 */
            scale = (op == 2u) ? 0u : ((op == 6u) ? 2u : 1u);
        }
    } else {
        if (bit8) {
            /* LDNW (3):2, STNW (5):2, STNDW (7): scbit=bit23 selects 0 or 3 */
            scale = (op == 7u) ? (((w >> 23) & 1u) ? 3u : 0u) : 2u;
        } else {
            /* LDBU (1):0, STB (3):0, STH (5):1, STW (7):2 */
            scale = (op == 7u) ? 2u : ((op == 5u) ? 1u : 0u);
        }
    }

    delta = off_val << scale;
    if ((mode & 1u) == 0u) delta = (uint32_t)(0u - delta);
    eff = wrap_address(cpu, base_val, delta, base_idx, y);

    if ((mode & 8u) == 0u) {
        xfer_addr = eff;
    } else if ((mode & 2u) == 0u) {
        /* Pre-inc / Pre-dec (0x8, 0x9, 0xc, 0xd) */
        xfer_addr = eff;
        schedule_write(cpu, 1u, base_slot, eff, 0xffffffffu);
    } else {
        /* Post-inc / Post-dec (0xa, 0xb, 0xe, 0xf) */
        xfer_addr = base_val;
        schedule_write(cpu, 1u, base_slot, eff, 0xffffffffu);
    }

    if (low3 == 1u) {
        if (!bit8) {
            switch (op) {
            case 0u: schedule_write(cpu, 5u, data_slot, (uint32_t)mem_read(cpu, xfer_addr, 2u), 0xffffffffu); break;
            case 2u: schedule_write(cpu, 5u, data_slot, (uint32_t)sext32((uint32_t)mem_read(cpu, xfer_addr, 1u), 8u), 0xffffffffu); break;
            case 4u: schedule_write(cpu, 5u, data_slot, (uint32_t)sext32((uint32_t)mem_read(cpu, xfer_addr, 2u), 16u), 0xffffffffu); break;
            case 6u: schedule_write(cpu, 5u, data_slot, (uint32_t)mem_read(cpu, xfer_addr & ~3u, 4u), 0xffffffffu); break;
            default: fault_insn(cpu, C674X_FAULT_UNIMPL, cpu->pc, w, cpu->pc); break;
            }
        } else {
            switch (op) {
            case 2u: /* LDNDW */
                schedule_write_pair(cpu, 5u, 5u, pair_slot, mem_read_nonalign64(cpu, xfer_addr, base_idx, y));
                break;
            case 4u: /* STDW */
                mem_write(cpu, xfer_addr, 8u, ((uint64_t)cpu->gpr[pair_slot + 1u] << 32) | (uint64_t)cpu->gpr[pair_slot]);
                break;
            case 6u: /* LDDW */
                schedule_write_pair(cpu, 5u, 5u, pair_slot, mem_read(cpu, xfer_addr, 8u));
                break;
            default: fault_insn(cpu, C674X_FAULT_UNIMPL, cpu->pc, w, cpu->pc); break;
            }
        }
    } else {
        if (!bit8) {
            switch (op) {
            case 1u: schedule_write(cpu, 5u, data_slot, (uint32_t)mem_read(cpu, xfer_addr, 1u), 0xffffffffu); break;
            case 3u: mem_write(cpu, xfer_addr, 1u, cpu->gpr[data_slot] & 0xffu); break;
            case 5u: mem_write(cpu, xfer_addr, 2u, cpu->gpr[data_slot] & 0xffffu); break;
            case 7u: mem_write(cpu, xfer_addr, 4u, cpu->gpr[data_slot]); break;
            default: fault_insn(cpu, C674X_FAULT_UNIMPL, cpu->pc, w, cpu->pc); break;
            }
        } else {
            switch (op) {
            case 3u: /* LDNW */
                schedule_write(cpu, 5u, data_slot, mem_read_nonalign32(cpu, xfer_addr, base_idx, y), 0xffffffffu);
                break;
            case 5u: /* STNW */
                mem_write_nonalign32(cpu, xfer_addr, cpu->gpr[data_slot], base_idx, y);
                break;
            case 7u: /* STNDW */
                mem_write_nonalign64(cpu, xfer_addr,
                    ((uint64_t)cpu->gpr[pair_slot + 1u] << 32) | (uint64_t)cpu->gpr[pair_slot],
                    base_idx, y);
                break;
            default: fault_insn(cpu, C674X_FAULT_UNIMPL, cpu->pc, w, cpu->pc); break;
            }
        }
    }
}

static void exec_insn32(struct c674x_cpu *cpu, const struct c674x_insn *ci,
                        const uint32_t *reg_override, unsigned delay_adj)
{
    uint32_t w = ci->raw;
    uint32_t creg = (w >> 29) & 7u;
    uint32_t z = (w >> 28) & 1u;
    uint32_t s = (w >> 1) & 1u;
    uint32_t x = (w >> 12) & 1u;
    uint32_t low3 = (w >> 2) & 7u;
    uint32_t r1_idx = bits_u32(w, 13u, 5u);
    uint32_t r2_idx = bits_u32(w, 18u, 5u);
    uint32_t rd_idx = bits_u32(w, 23u, 5u);
    uint8_t s1_loc = (uint8_t)((s ? 32u : 0u) + r1_idx);
    uint8_t s1_x   = (uint8_t)(((s ^ x) ? 32u : 0u) + r1_idx);
    uint8_t s2_loc = (uint8_t)((s ? 32u : 0u) + r2_idx);
    uint8_t s2_x   = (uint8_t)(((s ^ x) ? 32u : 0u) + r2_idx);
    uint8_t dst    = (uint8_t)((s ? 32u : 0u) + rd_idx);
    uint8_t p1_loc = (uint8_t)((s ? 32u : 0u) + (r1_idx & 0x1eu));
    uint8_t p1_x   = (uint8_t)(((s ^ x) ? 32u : 0u) + (r1_idx & 0x1eu));
    uint8_t p2_loc = (uint8_t)((s ? 32u : 0u) + (r2_idx & 0x1eu));
    uint8_t p2_x   = (uint8_t)(((s ^ x) ? 32u : 0u) + (r2_idx & 0x1eu));
    uint8_t pdst   = (uint8_t)((s ? 32u : 0u) + (rd_idx & 0x1eu));
    int32_t scst5  = sext32(r1_idx, 5u);
    uint32_t ucst5 = r1_idx;
    unsigned fp_side = s ? 16u : 0u;
    uint8_t ssr_l = s ? 2u : 1u;
    uint8_t ssr_s = s ? 8u : 4u;
    uint8_t ssr_m = s ? 32u : 16u;
    int unpred_ext = (creg == 0u && z == 1u);

    /* Loop control / IDLE / NOP handled at packet/loop level */
    if (ci->loop_kind != 0u
        || (ci->flags & (C674X_IF_IDLE | C674X_IF_SPKERNEL | C674X_IF_SPKERNELR | C674X_IF_SPMASK)) != 0u
        || (w & 0xfffe1ffcu) == 0u) {
        return;
    }

    /* Check predicate (skip for creg==0, z==1 special unpredicated instructions) */
    if (!unpred_ext && !eval_pred(cpu, ci->pred_reg, ci->pred_inv, reg_override)) {
        return;
    }

    switch (low3) {
    case 1u:
    case 5u:
        exec_ldst32_short(cpu, w, low3);
        return;

    case 3u:
    case 7u:
    {
        uint32_t base = cpu->gpr[((w >> 7) & 1u) ? C674X_REG_B(15u) : C674X_REG_B(14u)];
        uint32_t off15 = bits_u32(w, 8u, 15u);
        uint32_t op = (w >> 4) & 7u;
        if (low3 == 7u && unpred_ext) {
            /* ADDAB (3) / ADDAH (5) / ADDAW (7) long-offset */
            unsigned sh = (op == 3u) ? 0u : ((op == 5u) ? 1u : 2u);
            schedule_write(cpu, 1u, dst, base + (off15 << sh), 0xffffffffu);
            return;
        }
        if (low3 == 3u) {
            switch (op) {
            case 0u: schedule_write(cpu, 5u, dst, (uint32_t)mem_read(cpu, base + (off15 << 1), 2u), 0xffffffffu); break;
            case 2u: schedule_write(cpu, 5u, dst, (uint32_t)sext32((uint32_t)mem_read(cpu, base + off15, 1u), 8u), 0xffffffffu); break;
            case 4u: schedule_write(cpu, 5u, dst, (uint32_t)sext32((uint32_t)mem_read(cpu, base + (off15 << 1), 2u), 16u), 0xffffffffu); break;
            case 6u: schedule_write(cpu, 5u, dst, (uint32_t)mem_read(cpu, (base + (off15 << 2)) & ~3u, 4u), 0xffffffffu); break;
            default: fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, w, ci->addr); break;
            }
        } else {
            switch (op) {
            case 1u: schedule_write(cpu, 5u, dst, (uint32_t)mem_read(cpu, base + off15, 1u), 0xffffffffu); break;
            case 3u: mem_write(cpu, base + off15, 1u, cpu->gpr[dst] & 0xffu); break;
            case 5u: mem_write(cpu, base + (off15 << 1), 2u, cpu->gpr[dst] & 0xffffu); break;
            case 7u: mem_write(cpu, base + (off15 << 2), 4u, cpu->gpr[dst]); break;
            default: fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, w, ci->addr); break;
            }
        }
        return;
    }

    case 2u: /* .S: MVK, MVKH, EXTU, EXT, SET, CLR */
    {
        uint32_t op7 = w & 0x0000007cu;
        if (op7 == 0x28u) {
            schedule_write(cpu, 1u, dst, (uint32_t)sext32(bits_u32(w, 7u, 16u), 16u), 0xffffffffu);
            return;
        }
        if (op7 == 0x68u) {
            uint32_t hi = bits_u32(w, 7u, 16u) << 16;
            schedule_write(cpu, 1u, dst, (cpu->gpr[dst] & 0xffffu) | hi, 0xffffffffu);
            return;
        }
        {
            uint32_t op8 = w & 0x000000fcu;
            uint32_t v = cpu->gpr[s2_loc];
            uint32_t a = bits_u32(w, 13u, 5u);
            uint32_t b = bits_u32(w, 8u, 5u);
            uint32_t r;
            if (op8 == 0x08u) { /* EXTU */
                r = (v << a) >> b;
            } else if (op8 == 0x48u) { /* EXT */
                r = (uint32_t)((int32_t)(v << a) >> b);
            } else if (op8 == 0x88u) { /* SET */
                r = (b < a) ? v : (v | ((0xffffffffu >> (31u - (b - a))) << a));
            } else if (op8 == 0xc8u) { /* CLR */
                r = (b < a) ? v : (v & ~((0xffffffffu >> (31u - (b - a))) << a));
            } else {
                fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, w, ci->addr);
                return;
            }
            schedule_write(cpu, 1u, dst, r, 0xffffffffu);
            return;
        }
    }

    case 4u: /* B, CALLP, ADDK, .M ext, .D ext, .S ext, SUB.S rev */
    {
        if ((w & 0x0000007cu) == 0x00000010u) {
            int32_t disp = sext32(bits_u32(w, 7u, 21u), 21u);
            uint32_t target = (ci->addr & ~31u) + ((uint32_t)disp << 2);
            if (unpred_ext) {
                /* CALLP */
                schedule_write(cpu, 1u, s ? C674X_REG_B(3u) : C674X_REG_A(3u), ci->packet_next, 0xffffffffu);
            }
            schedule_branch(cpu, target);
            return;
        }
        if ((w & 0x0000007cu) == 0x00000050u) {
            int32_t imm = sext32(bits_u32(w, 7u, 16u), 16u);
            schedule_write(cpu, 1u, dst, cpu->gpr[dst] + (uint32_t)imm, 0xffffffffu);
            return;
        }
        /* SUB.S reverse (c6000_manual.sinc): i11:2 = 0xd70 */
        if ((w & 0x00000ffcu) == 0x00000d70u) {
            schedule_write(cpu, 1u, dst, cpu->gpr[s2_x] - cpu->gpr[s1_loc], 0xffffffffu);
            return;
        }
        {
            uint32_t op = w & 0x00000ffcu;
            uint32_t v1 = read_gpr32(cpu, s1_loc, reg_override);
            uint32_t v2 = read_gpr32(cpu, s2_x, reg_override);
            switch (op) {
            /* ---- .M extended ---- */
            case 0x0030u: { /* MPY2 */
                uint32_t lo = (uint32_t)(sext32(v1, 16u) * sext32(v2, 16u));
                uint32_t hi = (uint32_t)(((int32_t)v1 >> 16) * ((int32_t)v2 >> 16));
                schedule_write_pair(cpu, 4u, 4u, pdst, ((uint64_t)hi << 32) | lo);
                return;
            }
            case 0x0070u: { /* SMPY2 */
                int sf = 0;
                uint32_t lo = smpy16_op(sext32(v1, 16u), sext32(v2, 16u), &sf);
                uint32_t hi = smpy16_op((int32_t)v1 >> 16, (int32_t)v2 >> 16, &sf);
                schedule_write_pair(cpu, 2u, 2u, pdst, ((uint64_t)hi << 32) | lo);
                if (sf) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            case 0x00b0u: { /* DOTPSU4 */
                int32_t r = sext32(v1, 8u) * (int32_t)(v2 & 0xffu)
                    + sext32(v1 >> 8, 8u) * (int32_t)((v2 >> 8) & 0xffu)
                    + sext32(v1 >> 16, 8u) * (int32_t)((v2 >> 16) & 0xffu)
                    + ((int32_t)v1 >> 24) * (int32_t)(v2 >> 24);
                schedule_write(cpu, 4u, dst, (uint32_t)r, 0xffffffffu);
                return;
            }
            case 0x00f0u: { /* Unary .M ops (r1_idx selects op) */
                switch (r1_idx) {
                case 0x1au: schedule_write(cpu, 4u, dst, v2, 0xffffffffu); return; /* MVD */
                case 0x1eu: { /* BITC4 */
                    uint32_t t = v2;
                    t = (t & 0x55555555u) + ((t >> 1) & 0x55555555u);
                    t = (t & 0x33333333u) + ((t >> 2) & 0x33333333u);
                    t = (t & 0x0f0f0f0fu) + ((t >> 4) & 0x0f0f0f0fu);
                    schedule_write(cpu, 1u, dst, t, 0xffffffffu);
                    return;
                }
                case 0x1fu: { /* BITR */
                    uint32_t t = v2;
                    t = ((t & 0x55555555u) << 1) | ((t >> 1) & 0x55555555u);
                    t = ((t & 0x33333333u) << 2) | ((t >> 2) & 0x33333333u);
                    t = ((t & 0x0f0f0f0fu) << 4) | ((t >> 4) & 0x0f0f0f0fu);
                    t = ((t & 0x00ff00ffu) << 8) | ((t >> 8) & 0x00ff00ffu);
                    schedule_write(cpu, 1u, dst, (t << 16) | (t >> 16), 0xffffffffu);
                    return;
                }
                case 0x18u: { /* XPND4 */
                    uint32_t r = ((0u - (v2 & 1u)) & 0xffu)
                        | (((0u - ((v2 >> 1) & 1u)) & 0xffu) << 8)
                        | (((0u - ((v2 >> 2) & 1u)) & 0xffu) << 16)
                        | (((0u - ((v2 >> 3) & 1u)) & 0xffu) << 24);
                    schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                    return;
                }
                case 0x19u: { /* XPND2 */
                    uint32_t r = ((0u - (v2 & 1u)) & 0xffffu)
                        | (((0u - ((v2 >> 1) & 1u)) & 0xffffu) << 16);
                    schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                    return;
                }
                default: break;
                }
                break;
            }
            case 0x01b0u: { /* DOTPU4 */
                uint32_t r = (v1 & 0xffu) * (v2 & 0xffu)
                    + ((v1 >> 8) & 0xffu) * ((v2 >> 8) & 0xffu)
                    + ((v1 >> 16) & 0xffu) * ((v2 >> 16) & 0xffu)
                    + (v1 >> 24) * (v2 >> 24);
                schedule_write(cpu, 4u, dst, r, 0xffffffffu);
                return;
            }
            case 0x0270u: { /* DOTPN2 */
                int32_t r = ((int32_t)v1 >> 16) * ((int32_t)v2 >> 16)
                    - sext32(v1, 16u) * sext32(v2, 16u);
                schedule_write(cpu, 4u, dst, (uint32_t)r, 0xffffffffu);
                return;
            }
            case 0x02f0u:
                if (!unpred_ext) { /* DOTP2 -> 64 */
                    int64_t r = (int64_t)((int32_t)v1 >> 16) * (int64_t)((int32_t)v2 >> 16)
                        + (int64_t)sext32(v1, 16u) * (int64_t)sext32(v2, 16u);
                    schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)r);
                    return;
                }
                break;
            case 0x0330u:
                if (!unpred_ext) { /* DOTP2 -> 32 */
                    int32_t r = ((int32_t)v1 >> 16) * ((int32_t)v2 >> 16)
                        + sext32(v1, 16u) * sext32(v2, 16u);
                    schedule_write(cpu, 4u, dst, (uint32_t)r, 0xffffffffu);
                    return;
                }
                break;
            case 0x03b0u: { /* MPYLIR */
                int64_t r = ((int64_t)sext32(v1, 16u) * (int64_t)(int32_t)v2 + 0x4000LL) >> 15;
                schedule_write(cpu, 4u, dst, (uint32_t)r, 0xffffffffu);
                return;
            }
            case 0x0430u: { /* MPYHIR */
                int64_t r = ((int64_t)((int32_t)v1 >> 16) * (int64_t)(int32_t)v2 + 0x4000LL) >> 15;
                schedule_write(cpu, 4u, dst, (uint32_t)r, 0xffffffffu);
                return;
            }
            case 0x04b0u: { /* AVGU4 */
                uint32_t b0 = ((v1 & 0xffu) + (v2 & 0xffu) + 1u) >> 1;
                uint32_t b1 = (((v1 >> 8) & 0xffu) + ((v2 >> 8) & 0xffu) + 1u) >> 1;
                uint32_t b2 = (((v1 >> 16) & 0xffu) + ((v2 >> 16) & 0xffu) + 1u) >> 1;
                uint32_t b3 = ((v1 >> 24) + (v2 >> 24) + 1u) >> 1;
                schedule_write(cpu, 1u, dst, b0 | (b1 << 8) | (b2 << 16) | (b3 << 24), 0xffffffffu);
                return;
            }
            case 0x04f0u: { /* AVG2 */
                uint32_t lo = (uint32_t)((sext32(v1, 16u) + sext32(v2, 16u) + 1) >> 1) & 0xffffu;
                uint32_t hi = (uint32_t)((((int32_t)v1 >> 16) + ((int32_t)v2 >> 16) + 1) >> 1) & 0xffffu;
                schedule_write(cpu, 1u, dst, lo | (hi << 16), 0xffffffffu);
                return;
            }
            case 0x0530u:
                if (!unpred_ext) { /* MPYHI */
                    int64_t r = (int64_t)((int32_t)v1 >> 16) * (int64_t)(int32_t)v2;
                    schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)r);
                    return;
                }
                break;
            case 0x0570u:
                if (!unpred_ext) { /* MPYLI */
                    int64_t r = (int64_t)sext32(v1, 16u) * (int64_t)(int32_t)v2;
                    schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)r);
                    return;
                }
                break;
            case 0x05b0u:
                if (!unpred_ext) { /* MPYSPDP (split 6/7) */
                    uint32_t rm = (cpu->ctrl[C674X_CTRL_FMCR] >> (9u + fp_side)) & 3u;
                    uint32_t fl = 0u;
                    uint64_t r = fp_mpyspdp(v1, read_gpr64(cpu, p2_x, reg_override), rm, &fl);
                    unsigned d = (6u > delay_adj) ? (6u - delay_adj) : 1u;
                    schedule_write_pair(cpu, d, d + 1u, pdst, r);
                    schedule_or_ctrl(cpu, d, C674X_CTRL_FMCR, fl << fp_side);
                    return;
                }
                break;
            case 0x05f0u:
                if (!unpred_ext) { /* MPYSP2DP (split 4/5) */
                    uint32_t fl = 0u;
                    uint64_t r = fp_mpysp2dp(v1, v2, &fl);
                    schedule_write_pair(cpu, 4u, 5u, pdst, r);
                    schedule_or_ctrl(cpu, 4u, C674X_CTRL_FMCR, fl << fp_side);
                    return;
                }
                break;
            case 0x0630u:
                if (!unpred_ext) { /* MPY32U */
                    schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)v1 * (uint64_t)v2);
                    return;
                }
                break;
            case 0x0670u:
                if (!unpred_ext) { /* MPY32US */
                    schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)((int64_t)(uint64_t)v1 * (int64_t)(int32_t)v2));
                    return;
                } else { /* SMPY32 */
                    if (v1 == 0x80000000u && v2 == 0x80000000u) {
                        schedule_write(cpu, 4u, dst, 0x7fffffffu, 0xffffffffu);
                        schedule_or_ctrl(cpu, 4u, C674X_CTRL_CSR, 0x200u);
                        schedule_or_ctrl(cpu, 4u, C674X_CTRL_SSR, ssr_m);
                    } else {
                        int64_t p = (int64_t)(int32_t)v1 * (int64_t)(int32_t)v2;
                        schedule_write(cpu, 4u, dst, (uint32_t)(((uint64_t)p << 1) >> 32), 0xffffffffu);
                    }
                    return;
                }
            case 0x06b0u: { /* SSHVR */
                int32_t c = (int32_t)v1;
                uint32_t r;
                if (c < 0) {
                    int sf = 0;
                    uint32_t sh = (c < -31) ? 31u : (uint32_t)(-c);
                    r = sat_s32((int64_t)(int32_t)v2 << sh, &sf);
                    if (sf) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u);
                } else {
                    uint32_t sh = (c > 31) ? 31u : (uint32_t)c;
                    r = (uint32_t)((int32_t)v2 >> sh);
                }
                schedule_write(cpu, 2u, dst, r, 0xffffffffu);
                return;
            }
            case 0x0730u: { /* SSHVL */
                int32_t c = (int32_t)v1;
                uint32_t r;
                if (c < 0) {
                    uint32_t sh = (c < -31) ? 31u : (uint32_t)(-c);
                    r = (uint32_t)((int32_t)v2 >> sh);
                } else {
                    int sf = 0;
                    uint32_t sh = (c > 31) ? 31u : (uint32_t)c;
                    r = sat_s32((int64_t)(int32_t)v2 << sh, &sf);
                    if (sf) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u);
                }
                schedule_write(cpu, 2u, dst, r, 0xffffffffu);
                return;
            }
            case 0x0770u: { /* ROTL reg */
                uint32_t c = v1 & 31u;
                schedule_write(cpu, 2u, dst, (c == 0u) ? v2 : ((v2 << c) | (v2 >> (32u - c))), 0xffffffffu);
                return;
            }
            case 0x07b0u: { /* ROTL ucst5 */
                uint32_t c = ucst5 & 31u;
                schedule_write(cpu, 2u, dst, (c == 0u) ? v2 : ((v2 << c) | (v2 >> (32u - c))), 0xffffffffu);
                return;
            }
            /* ---- .D extended ---- */
            case 0x0830u: schedule_write(cpu, 1u, dst, v1 & ~v2, 0xffffffffu); return; /* ANDN.D */
            case 0x08b0u: schedule_write(cpu, 1u, dst, v1 | v2, 0xffffffffu); return;  /* OR.D reg */
            case 0x08f0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 | v2, 0xffffffffu); return; /* OR.D imm / MV.D */
            case 0x0930u: schedule_write(cpu, 1u, dst, (((v1 & 0xffffu) + (v2 & 0xffffu)) & 0xffffu) | (((v1 >> 16) + (v2 >> 16)) << 16), 0xffffffffu); return; /* ADD2.D */
            case 0x0970u: schedule_write(cpu, 1u, dst, (((v1 & 0xffffu) - (v2 & 0xffffu)) & 0xffffu) | (((v1 >> 16) - (v2 >> 16)) << 16), 0xffffffffu); return; /* SUB2.D */
            case 0x09b0u: schedule_write(cpu, 1u, dst, v1 & v2, 0xffffffffu); return;  /* AND.D reg */
            case 0x09f0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 & v2, 0xffffffffu); return; /* AND.D imm */
            case 0x0ab0u: schedule_write(cpu, 1u, dst, v1 + v2, 0xffffffffu); return;  /* ADD.D reg */
            case 0x0af0u: schedule_write(cpu, 1u, dst, v2 + (uint32_t)scst5, 0xffffffffu); return; /* ADD.D imm */
            case 0x0b30u: schedule_write(cpu, 1u, dst, v1 - v2, 0xffffffffu); return;  /* SUB.D reg */
            case 0x0bb0u: schedule_write(cpu, 1u, dst, v1 ^ v2, 0xffffffffu); return;  /* XOR.D reg */
            case 0x0bf0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 ^ v2, 0xffffffffu); return; /* XOR.D imm / NOT.D */
            /* ---- .S extended ---- */
            case 0x0c30u: { /* SADD2 */
                uint32_t hi = (uint32_t)clamp_s16(((int32_t)v1 >> 16) + ((int32_t)v2 >> 16)) & 0xffffu;
                uint32_t lo = (uint32_t)clamp_s16(sext32(v1, 16u) + sext32(v2, 16u)) & 0xffffu;
                schedule_write(cpu, 1u, dst, (hi << 16) | lo, 0xffffffffu);
                return;
            }
            case 0x0c70u: { /* SADDUS2 */
                uint32_t hi = clamp_u16((int32_t)(v1 >> 16) + ((int32_t)v2 >> 16));
                uint32_t lo = clamp_u16((int32_t)(v1 & 0xffffu) + sext32(v2, 16u));
                schedule_write(cpu, 1u, dst, (hi << 16) | lo, 0xffffffffu);
                return;
            }
            case 0x0cb0u: { /* SPACK2 */
                uint32_t hi = (uint32_t)clamp_s16((int32_t)v1) & 0xffffu;
                uint32_t lo = (uint32_t)clamp_s16((int32_t)v2) & 0xffffu;
                schedule_write(cpu, 1u, dst, (hi << 16) | lo, 0xffffffffu);
                return;
            }
            case 0x0cf0u: { /* SADDU4 */
                uint32_t r0 = clamp_u8((int32_t)(v1 & 0xffu) + (int32_t)(v2 & 0xffu));
                uint32_t r1 = clamp_u8((int32_t)((v1 >> 8) & 0xffu) + (int32_t)((v2 >> 8) & 0xffu));
                uint32_t r2 = clamp_u8((int32_t)((v1 >> 16) & 0xffu) + (int32_t)((v2 >> 16) & 0xffu));
                uint32_t r3 = clamp_u8((int32_t)(v1 >> 24) + (int32_t)(v2 >> 24));
                schedule_write(cpu, 1u, dst, r0 | (r1 << 8) | (r2 << 16) | (r3 << 24), 0xffffffffu);
                return;
            }
            case 0x0d30u: { /* SPACKU4 */
                uint32_t r3 = clamp_u8((int32_t)v1 >> 16);
                uint32_t r2 = clamp_u8(sext32(v1, 16u));
                uint32_t r1 = clamp_u8((int32_t)v2 >> 16);
                uint32_t r0 = clamp_u8(sext32(v2, 16u));
                schedule_write(cpu, 1u, dst, (r3 << 24) | (r2 << 16) | (r1 << 8) | r0, 0xffffffffu);
                return;
            }
            case 0x0db0u: schedule_write(cpu, 1u, dst, v1 & ~v2, 0xffffffffu); return; /* ANDN.S */
            case 0x0df0u: { /* SHR2 reg */
                uint32_t c = v1 & 31u;
                if (c >= 16u) c = 15u;
                schedule_write(cpu, 1u, dst,
                    ((uint32_t)(sext32(v2, 16u) >> c) & 0xffffu)
                    | (((uint32_t)(((int32_t)v2 >> 16) >> c) & 0xffffu) << 16), 0xffffffffu);
                return;
            }
            case 0x0e30u: { /* SHRU2 reg */
                uint32_t c = v1 & 31u;
                uint32_t r = (c >= 16u) ? 0u : (((v2 & 0xffffu) >> c) | (((v2 >> 16) >> c) << 16));
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                return;
            }
            case 0x0e70u: schedule_write(cpu, 1u, dst, (v2 << 8) | (v1 >> 24), 0xffffffffu); return; /* SHLMB.S */
            case 0x0eb0u: schedule_write(cpu, 1u, dst, (v2 >> 8) | (v1 << 24), 0xffffffffu); return; /* SHRMB.S */
            case 0x0ef0u:
                if (!unpred_ext) { /* DMV.S */
                    schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)v1 << 32) | v2);
                    return;
                } else { /* RPACK2.S */
                    int sf = 0;
                    uint32_t sx = sat_s32((int64_t)(int32_t)v1 << 1, &sf);
                    uint32_t sy = sat_s32((int64_t)(int32_t)v2 << 1, &sf);
                    schedule_write(cpu, 1u, dst, (sx & 0xffff0000u) | (sy >> 16), 0xffffffffu);
                    if (sf) {
                        schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                        schedule_or_ctrl(cpu, 1u, C674X_CTRL_SSR, ssr_s);
                    }
                    return;
                }
            case 0x0f30u: { /* MIN2.S */
                uint32_t lo = (sext32(v1, 16u) < sext32(v2, 16u)) ? (v1 & 0xffffu) : (v2 & 0xffffu);
                uint32_t hi = (((int32_t)v1 >> 16) < ((int32_t)v2 >> 16)) ? (v1 & 0xffff0000u) : (v2 & 0xffff0000u);
                schedule_write(cpu, 1u, dst, hi | lo, 0xffffffffu);
                return;
            }
            case 0x0f70u: { /* MAX2.S */
                uint32_t lo = (sext32(v1, 16u) > sext32(v2, 16u)) ? (v1 & 0xffffu) : (v2 & 0xffffu);
                uint32_t hi = (((int32_t)v1 >> 16) > ((int32_t)v2 >> 16)) ? (v1 & 0xffff0000u) : (v2 & 0xffff0000u);
                schedule_write(cpu, 1u, dst, hi | lo, 0xffffffffu);
                return;
            }
            case 0x0ff0u: /* PACK2.S */
                schedule_write(cpu, 1u, dst, ((v1 & 0xffffu) << 16) | (v2 & 0xffffu), 0xffffffffu);
                return;
            default: break;
            }
        }
        break;
    }

    case 6u: /* .L unit + .S FP add/sub */
    {
        uint32_t op = w & 0x00000ffcu;
        uint32_t v1 = read_gpr32(cpu, s1_loc, reg_override);
        uint32_t v2 = read_gpr32(cpu, s2_x, reg_override);
        uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + fp_side)) & 3u;

        switch (op) {
        case 0x0018u: schedule_write(cpu, 1u, dst, ((v1 & 0xffffu) << 16) | (v2 & 0xffffu), 0xffffffffu); return; /* PACK2.L */
        case 0x0038u: { /* DPTRUNC */
            uint32_t fl = 0u;
            uint32_t r = fp_dp_to_int(read_gpr64(cpu, p2_x, reg_override), rm, 1, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0058u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 + v2, 0xffffffffu); return; /* ADD.L imm / MV.L */
        case 0x0078u: schedule_write(cpu, 1u, dst, v1 + v2, 0xffffffffu); return; /* ADD.L reg */
        case 0x0098u: schedule_write(cpu, 1u, dst, (((v1 & 0xffffu) - (v2 & 0xffffu)) & 0xffffu) | (((v1 >> 16) - (v2 >> 16)) << 16), 0xffffffffu); return; /* SUB2.L */
        case 0x00b8u: schedule_write(cpu, 1u, dst, (((v1 & 0xffffu) + (v2 & 0xffffu)) & 0xffffu) | (((v1 >> 16) + (v2 >> 16)) << 16), 0xffffffffu); return; /* ADD2.L */
        case 0x00d8u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 - v2, 0xffffffffu); return; /* SUB.L imm / NEG.L */
        case 0x00f8u: schedule_write(cpu, 1u, dst, v1 - v2, 0xffffffffu); return; /* SUB.L reg */
        case 0x0118u: { /* DPINT */
            uint32_t fl = 0u;
            uint32_t r = fp_dp_to_int(read_gpr64(cpu, p2_x, reg_override), rm, 0, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0138u: { /* DPSP */
            uint64_t raw = read_gpr64(cpu, p2_x, reg_override);
            uint32_t exp = (uint32_t)((raw >> 52) & 0x7ffu);
            uint64_t frac = raw & 0x000fffffffffffffULL;
            uint32_t sign_sp = (uint32_t)(raw >> 32) & 0x80000000u;
            uint32_t fl = 0u, r;
            if (exp == 2047u) {
                if (frac != 0u) { r = 0x7fffffffu; fl = ((frac & 0x0008000000000000ULL) != 0u) ? 2u : 0x12u; }
                else { r = sign_sp | 0x7f800000u; fl = 0x20u; }
            } else if (exp == 0u && frac != 0u) {
                r = sign_sp; fl = 0x88u;
            } else {
                r = fp_round_dp_to_sp(u64_to_f64(raw), rm, &fl);
            }
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0158u: { /* SPINT */
            uint32_t fl = 0u;
            uint32_t r = fp_sp_to_int(v2, rm, 0, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0178u: { /* SPTRUNC */
            uint32_t fl = 0u;
            uint32_t r = fp_sp_to_int(v2, rm, 1, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0198u:
            if (unpred_ext) { /* ADDSUB */
                schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)(v1 + v2) << 32) | (uint64_t)(v1 - v2));
                return;
            }
            break;
        case 0x01d8u:
            if (!unpred_ext) { /* SSUB.L imm */
                int sf = 0;
                uint32_t r = sat_s32((int64_t)scst5 - (int64_t)(int32_t)v2, &sf);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            break;
        case 0x01f8u:
            if (!unpred_ext) { /* SSUB.L reg */
                int sf = 0;
                uint32_t r = sat_s32((int64_t)(int32_t)v1 - (int64_t)(int32_t)v2, &sf);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            break;
        case 0x0218u:
        case 0x0e18u: { /* ADDSP.L / ADDSP.S */
            uint32_t fl = 0u;
            uint32_t r = fp_addsub_sp(v1, v2, rm, 0, 0, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0238u:
        case 0x0e38u: { /* SUBSP.L / SUBSP.S */
            uint32_t fl = 0u;
            uint32_t r = fp_addsub_sp(v1, v2, rm, 1, 0, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x02b8u: { /* SUBSP.L Src1X, Src2Local */
            uint32_t fl = 0u;
            uint32_t r = fp_addsub_sp(read_gpr32(cpu, s1_x, reg_override), read_gpr32(cpu, s2_loc, reg_override), rm, 1, 0, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0eb8u: { /* SUBSP.S Src2, Src1 (reverse) */
            uint32_t fl = 0u;
            uint32_t r = fp_addsub_sp(v1, v2, rm, 1, 1, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0258u: { /* SADD.L imm */
            int sf = 0;
            uint32_t r = sat_s32((int64_t)scst5 + (int64_t)(int32_t)v2, &sf);
            schedule_write(cpu, 1u, dst, r, 0xffffffffu);
            if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
            return;
        }
        case 0x0278u: { /* SADD.L reg */
            int sf = 0;
            uint32_t r = sat_s32((int64_t)(int32_t)v1 + (int64_t)(int32_t)v2, &sf);
            schedule_write(cpu, 1u, dst, r, 0xffffffffu);
            if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
            return;
        }
        case 0x02f8u: /* SUB.L Src1X, Src2Local */
            schedule_write(cpu, 1u, dst, cpu->gpr[s1_x] - cpu->gpr[s2_loc], 0xffffffffu);
            return;
        case 0x0318u:
        case 0x0e58u: { /* ADDDP.L / ADDDP.S (split 6/7) */
            uint32_t fl = 0u;
            uint64_t r = fp_addsub_dp(read_gpr64(cpu, p1_loc, reg_override), read_gpr64(cpu, p2_x, reg_override), rm, 0, 0, &fl);
            unsigned d = (6u > delay_adj) ? (6u - delay_adj) : 1u;
            schedule_write_pair(cpu, d, d + 1u, pdst, r);
            schedule_or_ctrl(cpu, d, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0338u:
        case 0x0e78u: { /* SUBDP.L / SUBDP.S (split 6/7) */
            uint32_t fl = 0u;
            uint64_t r = fp_addsub_dp(read_gpr64(cpu, p1_loc, reg_override), read_gpr64(cpu, p2_x, reg_override), rm, 1, 0, &fl);
            unsigned d = (6u > delay_adj) ? (6u - delay_adj) : 1u;
            schedule_write_pair(cpu, d, d + 1u, pdst, r);
            schedule_or_ctrl(cpu, d, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x03b8u: { /* SUBDP.L Src1PairX, Src2PairLocal (split 6/7) */
            uint32_t fl = 0u;
            uint64_t r = fp_addsub_dp(read_gpr64(cpu, p1_x, reg_override), read_gpr64(cpu, p2_loc, reg_override), rm, 1, 0, &fl);
            unsigned d = (6u > delay_adj) ? (6u - delay_adj) : 1u;
            schedule_write_pair(cpu, d, d + 1u, pdst, r);
            schedule_or_ctrl(cpu, d, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0ef8u: { /* SUBDP.S Src2Pair, Src1Pair reverse (split 6/7) */
            uint32_t fl = 0u;
            uint64_t r = fp_addsub_dp(read_gpr64(cpu, p1_loc, reg_override), read_gpr64(cpu, p2_x, reg_override), rm, 1, 1, &fl);
            unsigned d = (6u > delay_adj) ? (6u - delay_adj) : 1u;
            schedule_write_pair(cpu, d, d + 1u, pdst, r);
            schedule_or_ctrl(cpu, d, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0358u: /* Unary .L ops (r1_idx selects) */
            switch (r1_idx) {
            case 0u: { /* ABS */
                if (v2 == 0x80000000u) {
                    schedule_write(cpu, 1u, dst, 0x7fffffffu, 0xffffffffu);
                    schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                    schedule_or_ctrl(cpu, 1u, C674X_CTRL_SSR, ssr_l);
                } else {
                    schedule_write(cpu, 1u, dst, ((int32_t)v2 < 0) ? (0u - v2) : v2, 0xffffffffu);
                }
                return;
            }
            case 1u: /* SWAP4 */
                schedule_write(cpu, 1u, dst, ((v2 & 0x00ff00ffu) << 8) | ((v2 >> 8) & 0x00ff00ffu), 0xffffffffu);
                return;
            case 2u: /* UNPKLU4 */
                schedule_write(cpu, 1u, dst, ((v2 & 0xff00u) << 8) | (v2 & 0xffu), 0xffffffffu);
                return;
            case 3u: /* UNPKHU4 */
                schedule_write(cpu, 1u, dst, ((v2 >> 8) & 0x00ff0000u) | ((v2 >> 16) & 0xffu), 0xffffffffu);
                return;
            case 4u: { /* ABS2 */
                uint32_t lo = v2 & 0xffffu, hi = (v2 >> 16) & 0xffffu;
                lo = (lo == 0x8000u) ? 0x7fffu : ((lo > 0x8000u) ? (0x10000u - lo) : lo);
                hi = (hi == 0x8000u) ? 0x7fffu : ((hi > 0x8000u) ? (0x10000u - hi) : hi);
                schedule_write(cpu, 1u, dst, (hi << 16) | lo, 0xffffffffu);
                return;
            }
            case 5u: /* MVK.L scst5_hi, dst */
                schedule_write(cpu, 1u, dst, (uint32_t)sext32(r2_idx, 5u), 0xffffffffu);
                return;
            default: break;
            }
            break;
        case 0x0378u: schedule_write(cpu, 1u, dst, (v1 << 16) | (v2 >> 16), 0xffffffffu); return; /* PACKLH2 */
        case 0x0398u: schedule_write(cpu, 1u, dst, (v1 & 0xffff0000u) | (v2 & 0xffffu), 0xffffffffu); return; /* PACKHL2 */
        case 0x03d8u: schedule_write(cpu, 1u, dst, (v1 & 0xffff0000u) | (v2 >> 16), 0xffffffffu); return; /* PACKH2 */
        case 0x03f8u: { /* SSUB.L Src1X, Src2Local */
            int sf = 0;
            uint32_t r = sat_s32((int64_t)(int32_t)cpu->gpr[s1_x] - (int64_t)(int32_t)cpu->gpr[s2_loc], &sf);
            schedule_write(cpu, 1u, dst, r, 0xffffffffu);
            if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
            return;
        }
        /* 40-bit long arithmetic */
        case 0x0418u:
            if (x == 0u) { /* ADD40 imm, pair */
                uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
                schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)((int64_t)scst5) + p) & 0xffffffffffULL);
                return;
            }
            break;
        case 0x0438u: { /* ADD40 Src1X, pair */
            uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
            schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)(int64_t)(int32_t)cpu->gpr[s1_x] + p) & 0xffffffffffULL);
            return;
        }
        case 0x0478u: { /* ADD40 Src1, Src2 */
            uint64_t r = ((uint64_t)((int64_t)(int32_t)v1 + (int64_t)(int32_t)v2)) & 0xffffffffffULL;
            schedule_write_pair(cpu, 1u, 1u, pdst, r);
            return;
        }
        case 0x0498u:
            if (x == 0u) { /* SUB40 imm, pair */
                uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
                schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)((int64_t)scst5) - p) & 0xffffffffffULL);
                return;
            }
            break;
        case 0x04f8u: { /* SUB40 Src1, Src2 */
            uint64_t r = ((uint64_t)((int64_t)(int32_t)v1 - (int64_t)(int32_t)v2)) & 0xffffffffffULL;
            schedule_write_pair(cpu, 1u, 1u, pdst, r);
            return;
        }
        case 0x0538u: { /* ADDU40 Src1X, pair */
            uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
            schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)cpu->gpr[s1_x] + p) & 0xffffffffffULL);
            return;
        }
        case 0x0578u: { /* ADDU40 Src1, Src2 */
            schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)v1 + (uint64_t)v2) & 0xffffffffffULL);
            return;
        }
        case 0x0598u:
            if (x == 0u) { /* SSUB40 imm, pair */
                int sf = 0;
                uint64_t r = sat_s40((int64_t)scst5 - sext40(read_gpr64(cpu, p2_loc, NULL)), &sf);
                schedule_write_pair(cpu, 1u, 1u, pdst, r);
                if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            break;
        case 0x05f8u: /* SUBU Src1, Src2 */
            schedule_write_pair(cpu, 1u, 1u, pdst, ((uint64_t)v1 - (uint64_t)v2) & 0xffffffffffULL);
            return;
        case 0x0618u:
            if (x == 0u) { /* SADD40 imm, pair */
                int sf = 0;
                uint64_t r = sat_s40((int64_t)scst5 + sext40(read_gpr64(cpu, p2_loc, NULL)), &sf);
                schedule_write_pair(cpu, 1u, 1u, pdst, r);
                if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            break;
        case 0x0638u: { /* SADD40 Src1X, pair */
            int sf = 0;
            uint64_t r = sat_s40((int64_t)(int32_t)cpu->gpr[s1_x] + sext40(read_gpr64(cpu, p2_loc, NULL)), &sf);
            schedule_write_pair(cpu, 1u, 1u, pdst, r);
            if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
            return;
        }
        case 0x06f8u: /* SUB40 Src1X, Src2Local */
            schedule_write_pair(cpu, 1u, 1u, pdst,
                ((uint64_t)((int64_t)(int32_t)cpu->gpr[s1_x] - (int64_t)(int32_t)cpu->gpr[s2_loc])) & 0xffffffffffULL);
            return;
        case 0x0718u:
            if (x == 0u && r1_idx == 0u) { /* ABS40 */
                int64_t val = sext40(read_gpr64(cpu, p2_loc, NULL));
                if (val == -0x8000000000LL) {
                    schedule_write_pair(cpu, 1u, 1u, pdst, 0x7fffffffffULL);
                    schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                    schedule_or_ctrl(cpu, 1u, C674X_CTRL_SSR, ssr_l);
                } else {
                    schedule_write_pair(cpu, 1u, 1u, pdst, (uint64_t)(val < 0 ? -val : val) & 0xffffffffffULL);
                }
                return;
            }
            break;
        case 0x0738u: /* INTDP (split 4/5) */
            schedule_write_pair(cpu, 4u, 5u, pdst, f64_to_u64((double)(int32_t)v2));
            return;
        case 0x0778u: /* INTDPU (split 4/5) */
            schedule_write_pair(cpu, 4u, 5u, pdst, f64_to_u64((double)v2));
            return;
        case 0x07f8u: /* SUBU Src1X, Src2Local */
            schedule_write_pair(cpu, 1u, 1u, pdst,
                ((uint64_t)cpu->gpr[s1_x] - (uint64_t)cpu->gpr[s2_loc]) & 0xffffffffffULL);
            return;
        case 0x0818u:
            if (x == 0u && r1_idx == 0u) { /* SAT (CSR/SSR at E2) */
                int sf = 0;
                uint32_t r = sat_s32(sext40(read_gpr64(cpu, p2_loc, NULL)), &sf);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                if (sf) {
                    schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u);
                    schedule_or_ctrl(cpu, 2u, C674X_CTRL_SSR, ssr_l);
                }
                return;
            }
            break;
        case 0x0838u: { /* MIN2.L */
            uint32_t lo = (sext32(v1, 16u) < sext32(v2, 16u)) ? (v1 & 0xffffu) : (v2 & 0xffffu);
            uint32_t hi = (((int32_t)v1 >> 16) < ((int32_t)v2 >> 16)) ? (v1 & 0xffff0000u) : (v2 & 0xffff0000u);
            schedule_write(cpu, 1u, dst, hi | lo, 0xffffffffu);
            return;
        }
        case 0x0858u: { /* MAX2.L */
            uint32_t lo = (sext32(v1, 16u) > sext32(v2, 16u)) ? (v1 & 0xffffu) : (v2 & 0xffffu);
            uint32_t hi = (((int32_t)v1 >> 16) > ((int32_t)v2 >> 16)) ? (v1 & 0xffff0000u) : (v2 & 0xffff0000u);
            schedule_write(cpu, 1u, dst, hi | lo, 0xffffffffu);
            return;
        }
        case 0x0878u: { /* MAXU4 */
            uint32_t r0 = ((v1 & 0xffu) > (v2 & 0xffu)) ? (v1 & 0xffu) : (v2 & 0xffu);
            uint32_t r1 = (((v1 >> 8) & 0xffu) > ((v2 >> 8) & 0xffu)) ? ((v1 >> 8) & 0xffu) : ((v2 >> 8) & 0xffu);
            uint32_t r2 = (((v1 >> 16) & 0xffu) > ((v2 >> 16) & 0xffu)) ? ((v1 >> 16) & 0xffu) : ((v2 >> 16) & 0xffu);
            uint32_t r3 = ((v1 >> 24) > (v2 >> 24)) ? (v1 >> 24) : (v2 >> 24);
            schedule_write(cpu, 1u, dst, r0 | (r1 << 8) | (r2 << 16) | (r3 << 24), 0xffffffffu);
            return;
        }
        case 0x0898u:
            if (x == 0u) {
                schedule_write(cpu, 1u, dst, ((int64_t)scst5 > sext40(read_gpr64(cpu, p2_loc, NULL))) ? 1u : 0u, 0xffffffffu);
                return;
            }
            break;
        case 0x08b8u:
            schedule_write(cpu, 1u, dst, ((int64_t)(int32_t)cpu->gpr[s1_x] > sext40(read_gpr64(cpu, p2_loc, NULL))) ? 1u : 0u, 0xffffffffu);
            return;
        case 0x08d8u: schedule_write(cpu, 1u, dst, (scst5 > (int32_t)v2) ? 1u : 0u, 0xffffffffu); return; /* CMPGT imm */
        case 0x08f8u: schedule_write(cpu, 1u, dst, ((int32_t)v1 > (int32_t)v2) ? 1u : 0u, 0xffffffffu); return; /* CMPGT reg */
        case 0x0918u: { /* MINU4 */
            uint32_t r0 = ((v1 & 0xffu) < (v2 & 0xffu)) ? (v1 & 0xffu) : (v2 & 0xffu);
            uint32_t r1 = (((v1 >> 8) & 0xffu) < ((v2 >> 8) & 0xffu)) ? ((v1 >> 8) & 0xffu) : ((v2 >> 8) & 0xffu);
            uint32_t r2 = (((v1 >> 16) & 0xffu) < ((v2 >> 16) & 0xffu)) ? ((v1 >> 16) & 0xffu) : ((v2 >> 16) & 0xffu);
            uint32_t r3 = ((v1 >> 24) < (v2 >> 24)) ? (v1 >> 24) : (v2 >> 24);
            schedule_write(cpu, 1u, dst, r0 | (r1 << 8) | (r2 << 16) | (r3 << 24), 0xffffffffu);
            return;
        }
        case 0x0938u: { /* INTSPU */
            uint32_t fl = 0u;
            uint32_t r = fp_round_dp_to_sp((double)v2, rm, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0958u: { /* INTSP */
            uint32_t fl = 0u;
            uint32_t r = fp_round_dp_to_sp((double)(int32_t)v2, rm, &fl);
            schedule_write(cpu, 4u, dst, r, 0xffffffffu);
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << fp_side);
            return;
        }
        case 0x0978u: /* SUBC */
            schedule_write(cpu, 1u, dst, (v1 >= v2) ? (((v1 - v2) << 1) + 1u) : (v1 << 1), 0xffffffffu);
            return;
        case 0x0998u:
            if (x == 0u) {
                schedule_write(cpu, 1u, dst, ((uint64_t)ucst5 > (read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL)) ? 1u : 0u, 0xffffffffu);
                return;
            }
            break;
        case 0x09b8u:
            schedule_write(cpu, 1u, dst, ((uint64_t)cpu->gpr[s1_x] > (read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL)) ? 1u : 0u, 0xffffffffu);
            return;
        case 0x09d8u: schedule_write(cpu, 1u, dst, (ucst5 > v2) ? 1u : 0u, 0xffffffffu); return; /* CMPGTU imm */
        case 0x09f8u: schedule_write(cpu, 1u, dst, (v1 > v2) ? 1u : 0u, 0xffffffffu); return; /* CMPGTU reg */
        case 0x0a18u:
            if (x == 0u) {
                schedule_write(cpu, 1u, dst, (((uint64_t)(int64_t)scst5 & 0xffffffffffULL) == (read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL)) ? 1u : 0u, 0xffffffffu);
                return;
            }
            break;
        case 0x0a38u:
            schedule_write(cpu, 1u, dst, (((uint64_t)(int64_t)(int32_t)cpu->gpr[s1_x] & 0xffffffffffULL) == (read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL)) ? 1u : 0u, 0xffffffffu);
            return;
        case 0x0a58u: schedule_write(cpu, 1u, dst, ((uint32_t)scst5 == v2) ? 1u : 0u, 0xffffffffu); return; /* CMPEQ imm */
        case 0x0a78u: schedule_write(cpu, 1u, dst, (v1 == v2) ? 1u : 0u, 0xffffffffu); return; /* CMPEQ reg */
        case 0x0a98u:
            if (x == 0u) {
                schedule_write(cpu, 1u, dst, ((int64_t)scst5 < sext40(read_gpr64(cpu, p2_loc, NULL))) ? 1u : 0u, 0xffffffffu);
                return;
            }
            break;
        case 0x0ab8u:
            schedule_write(cpu, 1u, dst, ((int64_t)(int32_t)cpu->gpr[s1_x] < sext40(read_gpr64(cpu, p2_loc, NULL))) ? 1u : 0u, 0xffffffffu);
            return;
        case 0x0ad8u: schedule_write(cpu, 1u, dst, (scst5 < (int32_t)v2) ? 1u : 0u, 0xffffffffu); return; /* CMPLT imm */
        case 0x0af8u: schedule_write(cpu, 1u, dst, ((int32_t)v1 < (int32_t)v2) ? 1u : 0u, 0xffffffffu); return; /* CMPLT reg */
        case 0x0b98u:
            if (x == 0u) {
                schedule_write(cpu, 1u, dst, ((uint64_t)ucst5 < (read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL)) ? 1u : 0u, 0xffffffffu);
                return;
            }
            break;
        case 0x0bb8u:
            schedule_write(cpu, 1u, dst, ((uint64_t)cpu->gpr[s1_x] < (read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL)) ? 1u : 0u, 0xffffffffu);
            return;
        case 0x0bd8u: schedule_write(cpu, 1u, dst, (ucst5 < v2) ? 1u : 0u, 0xffffffffu); return; /* CMPLTU imm */
        case 0x0bf8u: schedule_write(cpu, 1u, dst, (v1 < v2) ? 1u : 0u, 0xffffffffu); return; /* CMPLTU reg */
        case 0x0c18u: { /* NORM40 */
            uint64_t bits = read_gpr64(cpu, p2_x, NULL) & 0xffffffffffULL;
            uint32_t hi, lo, r;
            if ((bits & 0x8000000000ULL) != 0u) bits = (~bits) & 0xffffffffffULL;
            hi = (uint32_t)(bits >> 32);
            lo = (uint32_t)bits;
            r = (hi != 0u) ? (clz32(hi) - 25u) : (clz32(lo) + 7u);
            schedule_write(cpu, 1u, dst, r, 0xffffffffu);
            return;
        }
        case 0x0c38u: schedule_write(cpu, 1u, dst, (v2 << 8) | (v1 >> 24), 0xffffffffu); return; /* SHLMB.L */
        case 0x0c58u: schedule_write(cpu, 1u, dst, (v2 >> 8) | (v1 << 24), 0xffffffffu); return; /* SHRMB.L */
        case 0x0c78u: { /* NORM32 */
            uint32_t r = ((int32_t)v2 < 0) ? (clz32(~v2) - 1u) : (clz32(v2) - 1u);
            schedule_write(cpu, 1u, dst, r, 0xffffffffu);
            return;
        }
        case 0x0c98u: { /* SSUB2 */
            uint32_t hi = (uint32_t)clamp_s16(((int32_t)v1 >> 16) - ((int32_t)v2 >> 16)) & 0xffffu;
            uint32_t lo = (uint32_t)clamp_s16(sext32(v1, 16u) - sext32(v2, 16u)) & 0xffffu;
            schedule_write(cpu, 1u, dst, (hi << 16) | lo, 0xffffffffu);
            return;
        }
        case 0x0cb8u: { /* ADD4 */
            uint32_t b0 = ((v1 & 0xffu) + (v2 & 0xffu)) & 0xffu;
            uint32_t b1 = (((v1 >> 8) & 0xffu) + ((v2 >> 8) & 0xffu)) & 0xffu;
            uint32_t b2 = (((v1 >> 16) & 0xffu) + ((v2 >> 16) & 0xffu)) & 0xffu;
            uint32_t b3 = ((v1 >> 24) + (v2 >> 24)) & 0xffu;
            schedule_write(cpu, 1u, dst, b0 | (b1 << 8) | (b2 << 16) | (b3 << 24), 0xffffffffu);
            return;
        }
        case 0x0cd8u: { /* SUB4 */
            uint32_t b0 = ((v1 & 0xffu) - (v2 & 0xffu)) & 0xffu;
            uint32_t b1 = (((v1 >> 8) & 0xffu) - ((v2 >> 8) & 0xffu)) & 0xffu;
            uint32_t b2 = (((v1 >> 16) & 0xffu) - ((v2 >> 16) & 0xffu)) & 0xffu;
            uint32_t b3 = ((v1 >> 24) - (v2 >> 24)) & 0xffu;
            schedule_write(cpu, 1u, dst, b0 | (b1 << 8) | (b2 << 16) | (b3 << 24), 0xffffffffu);
            return;
        }
        case 0x0d18u: /* PACKL4 */
            schedule_write(cpu, 1u, dst,
                ((v1 & 0x00ff0000u) << 8) | ((v1 & 0xffu) << 16)
                | ((v2 & 0x00ff0000u) >> 8) | (v2 & 0xffu), 0xffffffffu);
            return;
        case 0x0d38u: /* PACKH4 */
            schedule_write(cpu, 1u, dst,
                (v1 & 0xff000000u) | ((v1 & 0xff00u) << 8)
                | ((v2 >> 16) & 0xff00u) | ((v2 >> 8) & 0xffu), 0xffffffffu);
            return;
        case 0x0d58u: /* LMBD imm */
            schedule_write(cpu, 1u, dst, ((ucst5 & 1u) != 0u) ? clz32(v2) : clz32(~v2), 0xffffffffu);
            return;
        case 0x0d78u: /* LMBD reg */
            schedule_write(cpu, 1u, dst, ((v1 & 1u) != 0u) ? clz32(v2) : clz32(~v2), 0xffffffffu);
            return;
        case 0x0dd8u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 ^ v2, 0xffffffffu); return; /* XOR.L imm / NOT.L */
        case 0x0df8u: schedule_write(cpu, 1u, dst, v1 ^ v2, 0xffffffffu); return; /* XOR.L reg */
        case 0x0f58u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 & v2, 0xffffffffu); return; /* AND.L imm */
        case 0x0f78u: schedule_write(cpu, 1u, dst, v1 & v2, 0xffffffffu); return; /* AND.L reg */
        case 0x0f98u: schedule_write(cpu, 1u, dst, v1 & ~v2, 0xffffffffu); return; /* ANDN.L */
        case 0x0fd8u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 | v2, 0xffffffffu); return; /* OR.L imm / MV.L */
        case 0x0ff8u: schedule_write(cpu, 1u, dst, v1 | v2, 0xffffffffu); return; /* OR.L reg */
        default: break;
        }
        break;
    }

    case 0u: /* No-unit, .S, .M, .D */
    {
        /* DINT / RINT */
        if ((w & 0xfffffffcu) == 0x10004000u) {
            uint32_t gie = cpu->ctrl[C674X_CTRL_TSR] & 1u;
            schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_TSR), gie << 1, 3u);
            schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_CSR), 0u, 1u);
            return;
        }
        if ((w & 0xfffffffcu) == 0x10006000u) {
            uint32_t sgie = (cpu->ctrl[C674X_CTRL_TSR] >> 1) & 1u;
            schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_TSR), sgie, 3u);
            schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_CSR), sgie, 1u);
            return;
        }
        /* B.S2 IRP / NRP (SPRUFE8B Figure F-8) */
        if ((w & 0x0fffffffu) == 0x001800e2u || (w & 0x0fffffffu) == 0x001800e3u) {
            uint32_t pgie = (cpu->ctrl[C674X_CTRL_CSR] >> 1) & 1u;
            uint32_t restored_tsr = (cpu->ctrl[C674X_CTRL_ITSR] & ~1u) | pgie;
            schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_CSR),
                           (cpu->ctrl[C674X_CTRL_CSR] & ~1u) | pgie, 0xffffffffu);
            schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_TSR),
                           restored_tsr, 0xffffffffu);
            schedule_branch(cpu, cpu->ctrl[C674X_CTRL_IRP]);
            if (cpu->bus.on_irq_return != NULL) {
                cpu->bus.on_irq_return(cpu->bus.ctx);
            }
            return;
        }
        if ((w & 0x0fffffffu) == 0x001c00e2u || (w & 0x0fffffffu) == 0x001c00e3u) {
            schedule_or_ctrl(cpu, 1u, C674X_CTRL_IER, 2u);
            schedule_branch(cpu, cpu->ctrl[C674X_CTRL_NRP]);
            return;
        }
        /* B.S2 Src2 (register branch) */
        if ((w & 0x0f83effeu) == 0x00000362u) {
            schedule_branch(cpu, cpu->gpr[s2_x]);
            return;
        }
        /* BNOP disp */
        if ((w & 0x00001ffcu) == 0x00000120u) {
            int32_t disp = sext32(bits_u32(w, 16u, 12u), 12u);
            unsigned sh = ((ci->hdr_br_sat & 8u) != 0u) ? 1u : 2u;
            schedule_branch(cpu, (ci->addr & ~31u) + ((uint32_t)disp << sh));
            return;
        }
        /* BNOP.S2 Src2 (register) */
        if ((w & 0x0f830ffeu) == 0x00800362u) {
            schedule_branch(cpu, cpu->gpr[s2_x]);
            return;
        }
        /* ADDKPC.S2 */
        if ((w & 0x00001ffeu) == 0x00000162u) {
            int32_t disp = sext32(bits_u32(w, 16u, 7u), 7u);
            schedule_write(cpu, 1u, dst, (ci->addr & ~31u) + ((uint32_t)disp << 2), 0xffffffffu);
            return;
        }
        /* MVC.S2 write control reg (i6=0) / read control reg (i6=1) */
        if ((w & 0x00000ffeu) == 0x000003a2u) {
            int cidx = mvc_ctrl_write_idx(rd_idx, r1_idx);
            uint32_t val = cpu->gpr[s2_x];
            if (cidx < 0) { fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, w, ci->addr); return; }
            if (cidx == C674X_CTRL_TSCL) {
                cpu->tsc_enabled = 1u;
                return;
            }
            if (cidx == C674X_CTRL_CSR) {
                /* CSR keeps CPU ID, REV ID, EN; MVC can only clear SAT */
                uint32_t csr = cpu->ctrl[C674X_CTRL_CSR];
                uint32_t next = (csr & (val | 0xfffffdffu) & 0xffff0300u) | (val & 0xfcffu);
                schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + C674X_CTRL_CSR), next, 0xffffffffu);
                return;
            }
            schedule_write(cpu, 1u, (uint8_t)(C674X_CTRL_BASE + (unsigned)cidx), val, 0xffffffffu);
            if (cidx == C674X_CTRL_ILC) {
                schedule_write(cpu, 4u, C674X_REG_PIPE_ILC, val, 0xffffffffu);
            } else if (cidx == C674X_CTRL_RILC) {
                schedule_write(cpu, 4u, C674X_REG_PIPE_RILC, val, 0xffffffffu);
            }
            return;
        }
        if ((w & 0x00001ffeu) == 0x000003e2u) {
            int cidx = mvc_ctrl_read_idx(r2_idx, r1_idx);
            uint32_t val;
            if (cidx < 0) { fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, w, ci->addr); return; }
            if (cidx == C674X_CTRL_TSCL) {
                uint64_t cur = cpu->tsc_enabled ? cpu->cycle : 0ULL;
                cpu->tsc_high_latch = (uint32_t)(cur >> 32);
                val = (uint32_t)cur;
            } else if (cidx == C674X_CTRL_TSCH) {
                val = cpu->tsc_high_latch;
            } else {
                val = c674x_read_reg32(cpu, (uint8_t)(C674X_CTRL_BASE + (unsigned)cidx));
            }
            schedule_write(cpu, 1u, dst, val, 0xffffffffu);
            return;
        }
        /* LL / SL / CMTL (.D2T2) */
        if ((w & 0x0003fffeu) == 0x00000642u) { /* LL */
            uint32_t a = cpu->gpr[s2_loc];
            cpu->link_addr = a;
            cpu->link_valid = 1u;
            schedule_write(cpu, 5u, dst, (uint32_t)mem_read(cpu, a, 4u), 0xffffffffu);
            return;
        }
        if ((w & 0x0003fffeu) == 0x000006c2u) { /* SL */
            uint32_t a = cpu->gpr[s2_loc];
            if (a != cpu->link_addr) cpu->link_valid = 0u;
            mem_write(cpu, a, 4u, cpu->gpr[dst]);
            return;
        }
        if ((w & 0x0003fffeu) == 0x00000742u) { /* CMTL */
            uint32_t a = cpu->gpr[s2_loc];
            uint32_t ok = (cpu->link_valid && a == cpu->link_addr) ? 1u : 0u;
            cpu->link_valid = 0u;
            schedule_write(cpu, 1u, dst, ok, 0xffffffffu);
            return;
        }
        /* BDEC / BPOS */
        if ((w & 0x00001ffcu) == 0x00001020u || (w & 0x00001ffcu) == 0x00000020u) {
            int32_t v = (int32_t)cpu->gpr[dst];
            if (v >= 0) {
                int32_t disp = sext32(bits_u32(w, 13u, 10u), 10u);
                if (x) schedule_write(cpu, 1u, dst, (uint32_t)(v - 1), 0xffffffffu);
                schedule_branch(cpu, (ci->addr & ~31u) + ((uint32_t)disp << 2));
            }
            return;
        }
        /* MVK.D */
        if ((w & 0x007c1ffcu) == 0x00000040u) {
            schedule_write(cpu, 1u, dst, (uint32_t)scst5, 0xffffffffu);
            return;
        }
        {
            uint32_t op = w & 0x00000ffcu;
            uint32_t v1 = read_gpr32(cpu, s1_loc, reg_override);
            uint32_t v2 = read_gpr32(cpu, s2_x, reg_override);
            uint32_t v2_loc = cpu->gpr[s2_loc];
            switch (op) {
            /* ---- .D address arithmetic ---- */
            case 0x0840u:
                schedule_write(cpu, 1u, dst, x ? wrap_address(cpu, v2_loc, v1, r2_idx, s) : (v2_loc + v1), 0xffffffffu);
                return;
            case 0x08c0u:
                schedule_write(cpu, 1u, dst, x ? wrap_address(cpu, v2_loc, 0u - v1, r2_idx, s) : (v2_loc - v1), 0xffffffffu);
                return;
            case 0x0940u:
                schedule_write(cpu, 1u, dst, x ? wrap_address(cpu, v2_loc, ucst5, r2_idx, s) : (v2_loc + ucst5), 0xffffffffu);
                return;
            case 0x09c0u:
                schedule_write(cpu, 1u, dst, x ? wrap_address(cpu, v2_loc, 0u - ucst5, r2_idx, s) : (v2_loc - ucst5), 0xffffffffu);
                return;
            case 0x0a40u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, v1 << 1, r2_idx, s), 0xffffffffu); return; } break;
            case 0x0ac0u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, 0u - (v1 << 1), r2_idx, s), 0xffffffffu); return; } break;
            case 0x0b40u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, ucst5 << 1, r2_idx, s), 0xffffffffu); return; } break;
            case 0x0bc0u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, 0u - (ucst5 << 1), r2_idx, s), 0xffffffffu); return; } break;
            case 0x0c40u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, v1 << 2, r2_idx, s), 0xffffffffu); return; } break;
            case 0x0cc0u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, 0u - (v1 << 2), r2_idx, s), 0xffffffffu); return; } break;
            case 0x0d40u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, ucst5 << 2, r2_idx, s), 0xffffffffu); return; } break;
            case 0x0dc0u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, 0u - (ucst5 << 2), r2_idx, s), 0xffffffffu); return; } break;
            case 0x0e40u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, v1 << 3, r2_idx, s), 0xffffffffu); return; } break;
            case 0x0ec0u: if (x) { schedule_write(cpu, 1u, dst, wrap_address(cpu, v2_loc, ucst5 << 3, r2_idx, s), 0xffffffffu); return; } break;

            /* ---- .M base multiplies ---- */
            case 0x0080u: schedule_write(cpu, 2u, dst, (uint32_t)(((int32_t)v1 >> 16) * ((int32_t)v2 >> 16)), 0xffffffffu); return; /* MPYH */
            case 0x0100u: { int sf = 0; uint32_t r = smpy16_op((int32_t)v1 >> 16, (int32_t)v2 >> 16, &sf); schedule_write(cpu, 2u, dst, r, 0xffffffffu); if (sf) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u); return; } /* SMPYH */
            case 0x0180u: schedule_write(cpu, 2u, dst, (uint32_t)(((int32_t)v1 >> 16) * (int32_t)(v2 >> 16)), 0xffffffffu); return; /* MPYHSU */
            case 0x0200u: schedule_write(cpu, 4u, dst, v1 * v2, 0xffffffffu); return; /* MPYI reg */
            case 0x0280u: schedule_write(cpu, 2u, dst, (uint32_t)((int32_t)(v1 >> 16) * ((int32_t)v2 >> 16)), 0xffffffffu); return; /* MPYHUS */
            case 0x0300u: schedule_write(cpu, 4u, dst, (uint32_t)scst5 * v2, 0xffffffffu); return; /* MPYI imm */
            case 0x0380u: schedule_write(cpu, 2u, dst, (v1 >> 16) * (v2 >> 16), 0xffffffffu); return; /* MPYHU */
            case 0x0400u: schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)((int64_t)(int32_t)v1 * (int64_t)(int32_t)v2)); return; /* MPYID reg */
            case 0x0480u: schedule_write(cpu, 2u, dst, (uint32_t)(((int32_t)v1 >> 16) * sext32(v2, 16u)), 0xffffffffu); return; /* MPYHL */
            case 0x0500u: { int sf = 0; uint32_t r = smpy16_op((int32_t)v1 >> 16, sext32(v2, 16u), &sf); schedule_write(cpu, 2u, dst, r, 0xffffffffu); if (sf) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u); return; } /* SMPYHL */
            case 0x0580u: schedule_write(cpu, 2u, dst, (uint32_t)(((int32_t)v1 >> 16) * (int32_t)(v2 & 0xffffu)), 0xffffffffu); return; /* MPYHSLU */
            case 0x0600u: schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)((int64_t)scst5 * (int64_t)(int32_t)v2)); return; /* MPYID imm */
            case 0x0680u: schedule_write(cpu, 2u, dst, (uint32_t)((int32_t)(v1 >> 16) * sext32(v2, 16u)), 0xffffffffu); return; /* MPYHULS */
            case 0x0700u: { /* MPYDP (split 9/10) */
                uint32_t rm = (cpu->ctrl[C674X_CTRL_FMCR] >> (9u + fp_side)) & 3u;
                uint32_t fl = 0u;
                uint64_t r = fp_mpydp(read_gpr64(cpu, p1_loc, reg_override), read_gpr64(cpu, p2_x, reg_override), rm, &fl);
                unsigned d = (9u > delay_adj) ? (9u - delay_adj) : 1u;
                schedule_write_pair(cpu, d, d + 1u, pdst, r);
                schedule_or_ctrl(cpu, d, C674X_CTRL_FMCR, fl << fp_side);
                return;
            }
            case 0x0780u: schedule_write(cpu, 2u, dst, (v1 >> 16) * (v2 & 0xffffu), 0xffffffffu); return; /* MPYHLU */
            case 0x0800u: schedule_write(cpu, 4u, dst, v1 * v2, 0xffffffffu); return; /* MPY32 -> 32 */
            case 0x0880u: schedule_write(cpu, 2u, dst, (uint32_t)(sext32(v1, 16u) * ((int32_t)v2 >> 16)), 0xffffffffu); return; /* MPYLH */
            case 0x0900u: { int sf = 0; uint32_t r = smpy16_op(sext32(v1, 16u), (int32_t)v2 >> 16, &sf); schedule_write(cpu, 2u, dst, r, 0xffffffffu); if (sf) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u); return; } /* SMPYLH */
            case 0x0980u: schedule_write(cpu, 2u, dst, (uint32_t)(sext32(v1, 16u) * (int32_t)(v2 >> 16)), 0xffffffffu); return; /* MPYLSHU */
            case 0x0a00u: schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)((int64_t)(int32_t)v1 * (int64_t)(int32_t)v2)); return; /* MPY32 -> 64 */
            case 0x0a80u: schedule_write(cpu, 2u, dst, (uint32_t)((int32_t)(v1 & 0xffffu) * ((int32_t)v2 >> 16)), 0xffffffffu); return; /* MPYLUHS */
            case 0x0b00u: schedule_write_pair(cpu, 4u, 4u, pdst, (uint64_t)((int64_t)(int32_t)v1 * (int64_t)(uint64_t)v2)); return; /* MPY32SU */
            case 0x0b80u: schedule_write(cpu, 2u, dst, (v1 & 0xffffu) * (v2 >> 16), 0xffffffffu); return; /* MPYLHU */
            case 0x0c00u: schedule_write(cpu, 2u, dst, (uint32_t)(scst5 * sext32(v2, 16u)), 0xffffffffu); return; /* MPY imm */
            case 0x0c80u: schedule_write(cpu, 2u, dst, (uint32_t)(sext32(v1, 16u) * sext32(v2, 16u)), 0xffffffffu); return; /* MPY reg */
            case 0x0d00u: { int sf = 0; uint32_t r = smpy16_op(sext32(v1, 16u), sext32(v2, 16u), &sf); schedule_write(cpu, 2u, dst, r, 0xffffffffu); if (sf) schedule_or_ctrl(cpu, 2u, C674X_CTRL_CSR, 0x200u); return; } /* SMPY */
            case 0x0d80u: schedule_write(cpu, 2u, dst, (uint32_t)(sext32(v1, 16u) * (int32_t)(v2 & 0xffffu)), 0xffffffffu); return; /* MPYSU reg */
            case 0x0e00u: { /* MPYSP */
                uint32_t rm = (cpu->ctrl[C674X_CTRL_FMCR] >> (9u + fp_side)) & 3u;
                uint32_t fl = 0u;
                uint32_t r = fp_mpysp(v1, v2, rm, &fl);
                schedule_write(cpu, 4u, dst, r, 0xffffffffu);
                schedule_or_ctrl(cpu, 4u, C674X_CTRL_FMCR, fl << fp_side);
                return;
            }
            case 0x0e80u: schedule_write(cpu, 2u, dst, (uint32_t)((int32_t)(v1 & 0xffffu) * sext32(v2, 16u)), 0xffffffffu); return; /* MPYUS */
            case 0x0f00u: schedule_write(cpu, 2u, dst, (uint32_t)(scst5 * (int32_t)(v2 & 0xffffu)), 0xffffffffu); return; /* MPYSU imm */
            case 0x0f80u: schedule_write(cpu, 2u, dst, (v1 & 0xffffu) * (v2 & 0xffffu), 0xffffffffu); return; /* MPYU */

            /* ---- .S base ALU / shifts / FP ---- */
            case 0x0060u: schedule_write(cpu, 1u, dst, (((v1 & 0xffffu) + (v2 & 0xffffu)) & 0xffffu) | (((v1 >> 16) + (v2 >> 16)) << 16), 0xffffffffu); return; /* ADD2.S */
            case 0x00a0u: { /* SPDP (split 1/2) */
                uint32_t sign = v2 & 0x80000000u, exp = (v2 >> 23) & 0xffu, frac = v2 & 0x7fffffu;
                uint32_t fl = 0u;
                uint64_t r;
                if (exp == 255u) {
                    if (frac != 0u) { r = 0x7fffffffffffffffULL; fl = ((frac & 0x400000u) != 0u) ? 2u : 0x12u; }
                    else { r = ((uint64_t)sign << 32) | 0x7ff0000000000000ULL; fl = 0x20u; }
                } else if (exp == 0u && frac != 0u) {
                    r = (uint64_t)sign << 32; fl = 0x88u;
                } else {
                    r = f64_to_u64((double)u32_to_f32(v2));
                }
                schedule_write_pair(cpu, 1u, 2u, pdst, r);
                schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                return;
            }
            case 0x01a0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 + v2, 0xffffffffu); return; /* ADD.S imm / MV.S */
            case 0x01e0u: schedule_write(cpu, 1u, dst, v1 + v2, 0xffffffffu); return; /* ADD.S reg */
            case 0x0220u: schedule_write(cpu, 1u, dst, (v1 & 0xffff0000u) | (v2 & 0xffffu), 0xffffffffu); return; /* PACKHL2.S */
            case 0x0260u: schedule_write(cpu, 1u, dst, (v1 & 0xffff0000u) | (v2 >> 16), 0xffffffffu); return; /* PACKH2.S */
            case 0x02a0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 ^ v2, 0xffffffffu); return; /* XOR.S imm / NOT.S */
            case 0x02e0u: schedule_write(cpu, 1u, dst, v1 ^ v2, 0xffffffffu); return; /* XOR.S reg */
            case 0x0420u: schedule_write(cpu, 1u, dst, (v1 << 16) | (v2 >> 16), 0xffffffffu); return; /* PACKLH2.S */
            case 0x0460u: schedule_write(cpu, 1u, dst, (((v1 & 0xffffu) - (v2 & 0xffffu)) & 0xffffu) | (((v1 >> 16) - (v2 >> 16)) << 16), 0xffffffffu); return; /* SUB2.S */
            case 0x04a0u: { /* SHL.S Src2, UCst5, DstPair */
                uint32_t c = ucst5 & 63u;
                schedule_write_pair(cpu, 1u, 1u, pdst, (c >= 40u) ? 0ULL : (((uint64_t)v2 << c) & 0xffffffffffULL));
                return;
            }
            case 0x04e0u: { /* SHL.S Src2, Src1, DstPair */
                uint32_t c = v1 & 63u;
                schedule_write_pair(cpu, 1u, 1u, pdst, (c >= 40u) ? 0ULL : (((uint64_t)v2 << c) & 0xffffffffffULL));
                return;
            }
            case 0x0520u: { /* CMPGT2 */
                uint32_t lo = (sext32(v1, 16u) > sext32(v2, 16u)) ? 1u : 0u;
                uint32_t hi = (((int32_t)v1 >> 16) > ((int32_t)v2 >> 16)) ? 1u : 0u;
                schedule_write(cpu, 1u, dst, lo | (hi << 1), 0xffffffffu);
                return;
            }
            case 0x0560u: { /* CMPGTU4 */
                uint32_t c0 = ((v1 & 0xffu) > (v2 & 0xffu)) ? 1u : 0u;
                uint32_t c1 = (((v1 >> 8) & 0xffu) > ((v2 >> 8) & 0xffu)) ? 1u : 0u;
                uint32_t c2 = (((v1 >> 16) & 0xffu) > ((v2 >> 16) & 0xffu)) ? 1u : 0u;
                uint32_t c3 = ((v1 >> 24) > (v2 >> 24)) ? 1u : 0u;
                schedule_write(cpu, 1u, dst, c0 | (c1 << 1) | (c2 << 2) | (c3 << 3), 0xffffffffu);
                return;
            }
            case 0x05a0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 - v2, 0xffffffffu); return; /* SUB.S imm / NEG.S */
            case 0x05e0u: schedule_write(cpu, 1u, dst, v1 - v2, 0xffffffffu); return; /* SUB.S reg */
            case 0x0620u: { /* SHR2 imm */
                uint32_t c = (ucst5 >= 16u) ? 15u : ucst5;
                schedule_write(cpu, 1u, dst,
                    ((uint32_t)(sext32(v2, 16u) >> c) & 0xffffu)
                    | (((uint32_t)(((int32_t)v2 >> 16) >> c) & 0xffffu) << 16), 0xffffffffu);
                return;
            }
            case 0x0660u: { /* SHRU2 imm */
                uint32_t r = (ucst5 >= 16u) ? 0u : (((v2 & 0xffffu) >> ucst5) | (((v2 >> 16) >> ucst5) << 16));
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                return;
            }
            case 0x06a0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 | v2, 0xffffffffu); return; /* OR.S imm */
            case 0x06e0u: schedule_write(cpu, 1u, dst, v1 | v2, 0xffffffffu); return; /* OR.S reg */
            case 0x0720u: { /* CMPEQ4 */
                uint32_t c0 = ((v1 & 0xffu) == (v2 & 0xffu)) ? 1u : 0u;
                uint32_t c1 = (((v1 >> 8) & 0xffu) == ((v2 >> 8) & 0xffu)) ? 1u : 0u;
                uint32_t c2 = (((v1 >> 16) & 0xffu) == ((v2 >> 16) & 0xffu)) ? 1u : 0u;
                uint32_t c3 = ((v1 >> 24) == (v2 >> 24)) ? 1u : 0u;
                schedule_write(cpu, 1u, dst, c0 | (c1 << 1) | (c2 << 2) | (c3 << 3), 0xffffffffu);
                return;
            }
            case 0x0760u: { /* CMPEQ2 */
                uint32_t lo = ((v1 & 0xffffu) == (v2 & 0xffffu)) ? 1u : 0u;
                uint32_t hi = ((v1 >> 16) == (v2 >> 16)) ? 1u : 0u;
                schedule_write(cpu, 1u, dst, lo | (hi << 1), 0xffffffffu);
                return;
            }
            case 0x07a0u: schedule_write(cpu, 1u, dst, (uint32_t)scst5 & v2, 0xffffffffu); return; /* AND.S imm */
            case 0x07e0u: schedule_write(cpu, 1u, dst, v1 & v2, 0xffffffffu); return; /* AND.S reg */
            case 0x0820u: { /* SADD.S */
                int sf = 0;
                uint32_t r = sat_s32((int64_t)(int32_t)v1 + (int64_t)(int32_t)v2, &sf);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            case 0x08a0u: { /* SSHL imm */
                int sf = 0;
                uint32_t r = sat_s32((int64_t)(int32_t)v2 << ucst5, &sf);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            case 0x08e0u: { /* SSHL reg */
                uint32_t c = v1 & 63u;
                int sf = 0;
                uint32_t r;
                if (c > 31u) {
                    if (v2 == 0u) r = 0u;
                    else { sf = 1; r = ((int32_t)v2 < 0) ? 0x80000000u : 0x7fffffffu; }
                } else {
                    r = sat_s32((int64_t)(int32_t)v2 << c, &sf);
                }
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                if (sf) schedule_or_ctrl(cpu, 1u, C674X_CTRL_CSR, 0x200u);
                return;
            }
            case 0x0920u:
                if (x == 0u) { /* SHRU40 imm */
                    uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
                    schedule_write_pair(cpu, 1u, 1u, pdst, p >> ucst5);
                    return;
                }
                break;
            case 0x0960u:
                if (x == 0u) { /* SHRU40 reg */
                    uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
                    uint32_t c = v1 & 63u;
                    schedule_write_pair(cpu, 1u, 1u, pdst, (c >= 40u) ? 0ULL : (p >> c));
                    return;
                }
                break;
            case 0x09a0u: schedule_write(cpu, 1u, dst, v2 >> ucst5, 0xffffffffu); return; /* SHRU imm */
            case 0x09e0u: { uint32_t c = v1 & 63u; schedule_write(cpu, 1u, dst, (c >= 32u) ? 0u : (v2 >> c), 0xffffffffu); return; } /* SHRU reg */
            case 0x0a20u:
            case 0x0a60u:
            case 0x0aa0u: { /* CMPEQDP (0xa20), CMPGTDP (0xa60), CMPLTDP (0xaa0) */
                int kind = (op == 0x0a20u) ? 0 : ((op == 0x0a60u) ? 1 : 2);
                uint32_t fl = 0u;
                uint32_t r = fp_compare_dp(read_gpr64(cpu, p1_loc, reg_override), read_gpr64(cpu, p2_x, reg_override), kind, &fl);
                unsigned d = (2u > delay_adj) ? (2u - delay_adj) : 1u;
                schedule_write(cpu, d, dst, r, 0xffffffffu);
                schedule_or_ctrl(cpu, d, C674X_CTRL_FAUCR, fl << fp_side);
                return;
            }
            case 0x0ae0u: { /* EXTU reg */
                uint32_t a = (v1 >> 5) & 31u, b = v1 & 31u;
                schedule_write(cpu, 1u, dst, (v2 << a) >> b, 0xffffffffu);
                return;
            }
            case 0x0b20u: { /* ABSDP (split 1/2) */
                uint64_t raw = read_gpr64(cpu, p2_x, NULL);
                uint32_t exp = (uint32_t)((raw >> 52) & 0x7ffu);
                uint64_t frac = raw & 0x000fffffffffffffULL;
                uint32_t fl = 0u;
                uint64_t r;
                if (exp == 2047u) {
                    if (frac != 0u) { r = 0x7fffffffffffffffULL; fl = ((frac & 0x0008000000000000ULL) != 0u) ? 2u : 0x12u; }
                    else { r = 0x7ff0000000000000ULL; fl = 0x20u; }
                } else if (exp == 0u && frac != 0u) {
                    r = 0ULL; fl = 0x88u;
                } else {
                    r = raw & 0x7fffffffffffffffULL;
                }
                schedule_write_pair(cpu, 1u, 2u, pdst, r);
                schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                return;
            }
            case 0x0b60u: { /* RCPDP (split 1/2) */
                uint32_t fl = 0u;
                uint64_t r = fp_recip_dp(read_gpr64(cpu, p2_x, NULL), 0, &fl);
                schedule_write_pair(cpu, 1u, 2u, pdst, r);
                schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                return;
            }
            case 0x0ba0u: { /* RSQRDP (split 1/2) */
                uint32_t fl = 0u;
                uint64_t r = fp_recip_dp(read_gpr64(cpu, p2_x, NULL), 1, &fl);
                schedule_write_pair(cpu, 1u, 2u, pdst, r);
                schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                return;
            }
            case 0x0be0u: { /* EXT reg */
                uint32_t a = (v1 >> 5) & 31u, b = v1 & 31u;
                schedule_write(cpu, 1u, dst, (uint32_t)((int32_t)(v2 << a) >> b), 0xffffffffu);
                return;
            }
            case 0x0c20u:
                if (x == 0u) { /* SHL40 imm */
                    uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
                    schedule_write_pair(cpu, 1u, 1u, pdst, (p << ucst5) & 0xffffffffffULL);
                    return;
                }
                break;
            case 0x0c60u:
                if (x == 0u) { /* SHL40 reg */
                    uint64_t p = read_gpr64(cpu, p2_loc, NULL) & 0xffffffffffULL;
                    uint32_t c = v1 & 63u;
                    schedule_write_pair(cpu, 1u, 1u, pdst, (c >= 40u) ? 0ULL : ((p << c) & 0xffffffffffULL));
                    return;
                }
                break;
            case 0x0ca0u: schedule_write(cpu, 1u, dst, v2 << ucst5, 0xffffffffu); return; /* SHL imm */
            case 0x0ce0u: { uint32_t c = v1 & 63u; schedule_write(cpu, 1u, dst, (c >= 32u) ? 0u : (v2 << c), 0xffffffffu); return; } /* SHL reg */
            case 0x0d20u:
                if (x == 0u) { /* SHR40 imm */
                    int64_t p = sext40(read_gpr64(cpu, p2_loc, NULL));
                    schedule_write_pair(cpu, 1u, 1u, pdst, (uint64_t)(p >> ucst5) & 0xffffffffffULL);
                    return;
                }
                break;
            case 0x0d60u:
                if (x == 0u) { /* SHR40 reg */
                    int64_t p = sext40(read_gpr64(cpu, p2_loc, NULL));
                    uint32_t c = v1 & 63u;
                    if (c >= 40u) c = 40u;
                    schedule_write_pair(cpu, 1u, 1u, pdst, (uint64_t)(p >> c) & 0xffffffffffULL);
                    return;
                }
                break;
            case 0x0da0u: schedule_write(cpu, 1u, dst, (uint32_t)((int32_t)v2 >> ucst5), 0xffffffffu); return; /* SHR imm */
            case 0x0de0u: {
                uint32_t c = v1 & 63u;
                uint32_t r = (c >= 32u) ? (((int32_t)v2 < 0) ? 0xffffffffu : 0u) : (uint32_t)((int32_t)v2 >> c);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                return;
            }
            case 0x0e20u:
            case 0x0e60u:
            case 0x0ea0u: { /* CMPEQSP (0xe20), CMPGTSP (0xe60), CMPLTSP (0xea0) */
                int kind = (op == 0x0e20u) ? 0 : ((op == 0x0e60u) ? 1 : 2);
                uint32_t fl = 0u;
                uint32_t r = fp_compare_sp(v1, v2, kind, &fl);
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                return;
            }
            case 0x0ee0u: { /* SET reg */
                uint32_t a = (v1 >> 5) & 31u, b = v1 & 31u;
                uint32_t r = (b < a) ? v2 : (v2 | ((0xffffffffu >> (31u - (b - a))) << a));
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                return;
            }
            case 0x0f20u: /* ABSSP (r1=0), UNPKLU4 (r1=2), UNPKHU4 (r1=3) */
                if (r1_idx == 0u) {
                    uint32_t exp = (v2 >> 23) & 0xffu, frac = v2 & 0x7fffffu;
                    uint32_t fl = 0u, r;
                    if (exp == 255u) {
                        if (frac != 0u) { r = 0x7fffffffu; fl = ((frac & 0x400000u) != 0u) ? 2u : 0x12u; }
                        else { r = 0x7f800000u; fl = 0x20u; }
                    } else if (exp == 0u && frac != 0u) {
                        r = 0u; fl = 0x88u;
                    } else {
                        r = v2 & 0x7fffffffu;
                    }
                    schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                    schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                    return;
                }
                if (r1_idx == 2u) { schedule_write(cpu, 1u, dst, ((v2 & 0xff00u) << 8) | (v2 & 0xffu), 0xffffffffu); return; }
                if (r1_idx == 3u) { schedule_write(cpu, 1u, dst, ((v2 >> 8) & 0x00ff0000u) | ((v2 >> 16) & 0xffu), 0xffffffffu); return; }
                break;
            case 0x0f60u:
                if (r1_idx == 0u) { /* RCPSP */
                    uint32_t fl = 0u;
                    uint32_t r = fp_recip_sp(v2, 0, &fl);
                    schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                    schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                    return;
                }
                break;
            case 0x0fa0u:
                if (r1_idx == 0u) { /* RSQRSP */
                    uint32_t fl = 0u;
                    uint32_t r = fp_recip_sp(v2, 1, &fl);
                    schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                    schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << fp_side);
                    return;
                }
                break;
            case 0x0fe0u: { /* CLR reg */
                uint32_t a = (v1 >> 5) & 31u, b = v1 & 31u;
                uint32_t r = (b < a) ? v2 : (v2 & ~((0xffffffffu >> (31u - (b - a))) << a));
                schedule_write(cpu, 1u, dst, r, 0xffffffffu);
                return;
            }
            default: break;
            }
        }
        break;
    }
    }

    fault_insn(cpu, C674X_FAULT_UNIMPL, ci->addr, w, ci->addr);
}

/* ---- Instruction Execution with Deferred DP Hazard Handling ---- */

static void execute_insn(struct c674x_cpu *cpu, const struct c674x_insn *ci,
                         const uint32_t *reg_override, uint64_t issue_cycle)
{
    if (cpu->status != C674X_OK) return;

    if (reg_override == NULL && ci->ready_cycles > 1u && ci->late_count > 0u) {
        unsigned i;
        int hazard = 0;
        for (i = 0u; i < ci->late_count; ++i) {
            if (has_pending_write_to(cpu, ci->late_regs[i], (unsigned)ci->ready_cycles - 1u)) {
                hazard = 1;
                break;
            }
        }
        if (hazard) {
            unsigned slot_idx;
            for (slot_idx = 0u; slot_idx < C674X_DEFERRED_CAP; ++slot_idx) {
                if (!cpu->deferred[slot_idx].active) {
                    struct c674x_deferred_eval *de = &cpu->deferred[slot_idx];
                    unsigned r;
                    de->insn = *ci;
                    de->issue_cycle = cpu->cycle;
                    de->eval_cycle = cpu->cycle + (uint64_t)ci->ready_cycles - 1u;
                    for (r = 0u; r < 64u; ++r) de->snap_gpr[r] = cpu->gpr[r];
                    de->active = 1u;
                    cpu->deferred_count++;
                    return;
                }
            }
            c674x_set_fault(cpu, C674X_FAULT_PIPELINE, ci->addr);
            return;
        }
    }

    if (ci->is16) {
        exec_insn16(cpu, ci);
    } else {
        unsigned delay_adj = (reg_override != NULL) ? (unsigned)(cpu->cycle - issue_cycle) : 0u;
        exec_insn32(cpu, ci, reg_override, delay_adj);
    }
}

static void run_deferred_evals(struct c674x_cpu *cpu)
{
    unsigned i;
    if (cpu->deferred_count == 0u) return;
    for (i = 0u; i < C674X_DEFERRED_CAP; ++i) {
        if (cpu->deferred[i].active && cpu->deferred[i].eval_cycle == cpu->cycle) {
            struct c674x_deferred_eval copy = cpu->deferred[i];
            cpu->deferred[i].active = 0u;
            cpu->deferred_count--;
            execute_insn(cpu, &copy.insn, copy.snap_gpr, copy.issue_cycle);
        }
    }
}

void c674x_drain_pipeline(struct c674x_cpu *cpu)
{
    unsigned guard = 0u;
    while ((cpu->total_pending_wb > 0u || cpu->deferred_count > 0u) && guard < 16u) {
        cpu->cycle++;
        cpu->active_cycles++;
        c674x_commit_writebacks(cpu);
        run_deferred_evals(cpu);
        guard++;
    }
}

/* ---- Pre-Decoded Fast Operation Compiler & Executor ---- */
/* (enum c674x_op_kind is defined in c674x.h) */

static inline uint8_t amr_flag_for_slot(uint8_t slot)
{
    uint32_t idx = slot & 31u;
    return (idx >= 4u && idx <= 7u) ? 4u : 0u;
}

static inline uint32_t l2_read32_fast(struct c674x_cpu *cpu, uint32_t addr)
{
    uint32_t a = addr & ~3u;
    uint32_t off = a - cpu->bus.l2_base;
    if (C674X_LIKELY(off <= cpu->bus.l2_size - 4u && cpu->bus.l2_ram != NULL)) {
        const uint8_t *p = cpu->bus.l2_ram + off;
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
             | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    }
    return (uint32_t)mem_read(cpu, a, 4u);
}

static inline uint64_t l2_read64_fast(struct c674x_cpu *cpu, uint32_t addr)
{
    uint32_t off = addr - cpu->bus.l2_base;
    if (C674X_LIKELY(off <= cpu->bus.l2_size - 8u && cpu->bus.l2_ram != NULL)) {
        const uint8_t *p = cpu->bus.l2_ram + off;
        uint64_t lo = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
                    | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        uint64_t hi = (uint32_t)p[4] | ((uint32_t)p[5] << 8)
                    | ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
        return (hi << 32) | lo;
    }
    return mem_read(cpu, addr, 8u);
}

static inline uint32_t l2_read16_fast(struct c674x_cpu *cpu, uint32_t addr)
{
    uint32_t off = addr - cpu->bus.l2_base;
    if (C674X_LIKELY(off <= cpu->bus.l2_size - 2u && cpu->bus.l2_ram != NULL)) {
        const uint8_t *p = cpu->bus.l2_ram + off;
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8);
    }
    return (uint32_t)mem_read(cpu, addr, 2u);
}

static inline uint32_t l2_read8_fast(struct c674x_cpu *cpu, uint32_t addr)
{
    uint32_t off = addr - cpu->bus.l2_base;
    if (C674X_LIKELY(off < cpu->bus.l2_size && cpu->bus.l2_ram != NULL)) {
        return (uint32_t)cpu->bus.l2_ram[off];
    }
    return (uint32_t)mem_read(cpu, addr, 1u);
}

static inline void l2_write32_fast(struct c674x_cpu *cpu, uint32_t addr, uint32_t val)
{
    uint32_t off = addr - cpu->bus.l2_base;
    if (C674X_LIKELY(off <= cpu->bus.l2_size - 4u && cpu->bus.l2_ram != NULL)) {
        uint8_t *p = cpu->bus.l2_ram + off;
        if (C674X_UNLIKELY(cpu->bus.on_l2_write != NULL
                           && l2_write_watched(&cpu->bus, addr, 4u))) {
            cpu->bus.on_l2_write(cpu->bus.ctx, addr, 4u, val);
            if (C674X_UNLIKELY(cpu->status != C674X_OK)) return;
        }
        cache_check_l2_write(cpu, off, 4u);
        p[0] = (uint8_t)val;
        p[1] = (uint8_t)(val >> 8);
        p[2] = (uint8_t)(val >> 16);
        p[3] = (uint8_t)(val >> 24);
        return;
    }
    mem_write(cpu, addr, 4u, val);
}

static inline void l2_write64_fast(struct c674x_cpu *cpu, uint32_t addr, uint64_t val)
{
    uint32_t off = addr - cpu->bus.l2_base;
    if (C674X_LIKELY(off <= cpu->bus.l2_size - 8u && cpu->bus.l2_ram != NULL)) {
        uint8_t *p = cpu->bus.l2_ram + off;
        unsigned i;
        if (C674X_UNLIKELY(cpu->bus.on_l2_write != NULL
                           && l2_write_watched(&cpu->bus, addr, 8u))) {
            cpu->bus.on_l2_write(cpu->bus.ctx, addr, 8u, val);
            if (C674X_UNLIKELY(cpu->status != C674X_OK)) return;
        }
        cache_check_l2_write(cpu, off, 8u);
        for (i = 0u; i < 8u; ++i) p[i] = (uint8_t)(val >> (i * 8u));
        return;
    }
    mem_write(cpu, addr, 8u, val);
}

static inline void l2_write16_fast(struct c674x_cpu *cpu, uint32_t addr, uint32_t val)
{
    uint32_t off = addr - cpu->bus.l2_base;
    if (C674X_LIKELY(off <= cpu->bus.l2_size - 2u && cpu->bus.l2_ram != NULL)) {
        uint8_t *p = cpu->bus.l2_ram + off;
        if (C674X_UNLIKELY(cpu->bus.on_l2_write != NULL
                           && l2_write_watched(&cpu->bus, addr, 2u))) {
            cpu->bus.on_l2_write(cpu->bus.ctx, addr, 2u, val & 0xffffu);
            if (C674X_UNLIKELY(cpu->status != C674X_OK)) return;
        }
        cache_check_l2_write(cpu, off, 2u);
        p[0] = (uint8_t)val;
        p[1] = (uint8_t)(val >> 8);
        return;
    }
    mem_write(cpu, addr, 2u, val & 0xffffu);
}

static inline void l2_write8_fast(struct c674x_cpu *cpu, uint32_t addr, uint32_t val)
{
    uint32_t off = addr - cpu->bus.l2_base;
    if (C674X_LIKELY(off < cpu->bus.l2_size && cpu->bus.l2_ram != NULL)) {
        if (C674X_UNLIKELY(cpu->bus.on_l2_write != NULL
                           && l2_write_watched(&cpu->bus, addr, 1u))) {
            cpu->bus.on_l2_write(cpu->bus.ctx, addr, 1u, val & 0xffu);
            if (C674X_UNLIKELY(cpu->status != C674X_OK)) return;
        }
        cache_check_l2_write(cpu, off, 1u);
        cpu->bus.l2_ram[off] = (uint8_t)val;
        return;
    }
    mem_write(cpu, addr, 1u, val & 0xffu);
}

static int compile_op(const struct c674x_insn *ci,
                      struct c674x_op *out,
                      struct c674x_insn *cold_pool,
                      uint32_t *cold_count,
                      uint32_t cold_cap)
{
    out->op = C674X_OP_NOP;
    out->pred_reg = (ci->pred_reg >= 0) ? (uint8_t)ci->pred_reg : 0xffu;
    out->pred_inv = ci->pred_inv;
    out->dst = 0u;
    out->src1 = 0u;
    out->src2 = 0u;
    out->aux = 0u;
    out->unit_bit = ci->unit_bit;
    out->imm = 0u;
    out->addr = ci->addr;

    /* Loop control / IDLE / SPMASK / NOP */
    if (ci->loop_kind != 0u
        || (ci->flags & (C674X_IF_IDLE | C674X_IF_SPKERNEL | C674X_IF_SPKERNELR | C674X_IF_SPMASK)) != 0u) {
        out->op = C674X_OP_NOP;
        return 1;
    }

    if (ci->is16) {
        uint16_t hw = (uint16_t)ci->raw;
        uint32_t s = hw & 1u;
        uint32_t low2 = (hw >> 1) & 3u;
        uint32_t rs = ci->hdr_rs;
        uint32_t br = ci->hdr_br_sat & 1u;
        uint32_t sat = (ci->hdr_br_sat >> 1) & 1u;
        uint32_t t = (hw >> 12) & 1u;
        uint32_t xside = s ^ t;

        if ((hw & 0x1fffu) == 0x0c6eu) {
            out->op = C674X_OP_NOP;
            return 1;
        }
        /* Dpp (Figure C-21): j11=0, j6:0 = 0b1110111 (hot #1 in AH065!) */
        if ((hw & 0x087fu) == 0x0077u) {
            uint32_t ucst2 = ((hw >> 13) & 1u) + 1u;
            uint32_t r4 = (hw >> 7) & 0xfu;
            uint32_t j15 = (hw >> 15) & 1u;
            uint32_t j14 = (hw >> 14) & 1u;
            out->src2 = C674X_REG_B(15u);
            if (!j15) {
                out->dst = (uint8_t)((t ? 32u : 0u) + r4);
                if (!j14) {
                    out->op = C674X_OP_STW_IMM;
                    out->imm = (uint32_t)(0u - (ucst2 << 2));
                    out->aux = 2u; /* xfer=B15, post-add -delta */
                } else {
                    out->op = C674X_OP_LDW_IMM;
                    out->imm = ucst2 << 2;
                    out->aux = 1u; /* pre-add +delta */
                }
            } else {
                out->dst = (uint8_t)((t ? 32u : 0u) + (r4 & 0x0eu));
                if (!j14) {
                    out->op = C674X_OP_STDW_IMM;
                    out->imm = (uint32_t)(0u - (ucst2 << 3));
                    out->aux = 2u;
                } else {
                    out->op = C674X_OP_LDDW_IMM;
                    out->imm = ucst2 << 3;
                    out->aux = 1u;
                }
            }
            return 1;
        }
        /* Dstk (Figure C-16): j15=1, j11=1, j10=1, s=1 */
        if (low2 == 2u && (hw & 0x8c07u) == 0x8c05u) {
            uint32_t ucst5 = (((hw >> 7) & 7u) << 2) | ((hw >> 13) & 3u);
            out->dst = creg3(t, rs, (hw >> 4) & 7u);
            out->src2 = C674X_REG_B(15u);
            out->imm = ucst5 << 2;
            out->aux = 0u;
            out->op = (((hw >> 3) & 1u) != 0u) ? C674X_OP_LDW_IMM : C674X_OP_STW_IMM;
            return 1;
        }
        /* Doff4 / Dinc / Ddec (non-DW, non-Dind, aligned kinds 0..4) */
        if (low2 == 2u) {
            uint32_t sz = (hw >> 9) & 1u;
            uint32_t dsz = ci->hdr_dsz;
            uint32_t ldst = (hw >> 3) & 1u;
            uint32_t j10 = (hw >> 10) & 1u;
            uint32_t j11 = (hw >> 11) & 1u;
            int is_dw = (sz == 0u && dsz >= 4u);
            if (!is_dw && !(j10 == 1u && j11 == 0u)) {
                int kind;
                unsigned scale;
                if (sz == 0u) {
                    kind = 0; scale = 2u;
                } else {
                    switch (dsz) {
                    case 0u: kind = 1; scale = 0u; break;
                    case 1u: kind = 2; scale = 0u; break;
                    case 2u: kind = 3; scale = 1u; break;
                    case 3u: kind = 4; scale = 1u; break;
                    case 4u: kind = 0; scale = 2u; break;
                    case 5u: kind = 2; scale = 0u; break;
                    case 6u: kind = 5; scale = 2u; break;
                    default: kind = 4; scale = 1u; break;
                    }
                }
                if (kind <= 4) {
                    static const uint8_t lops[5] = {
                        C674X_OP_LDW_IMM, C674X_OP_LDBU_IMM, C674X_OP_LDB_IMM,
                        C674X_OP_LDHU_IMM, C674X_OP_LDH_IMM
                    };
                    static const uint8_t sops[5] = {
                        C674X_OP_STW_IMM, C674X_OP_STB_IMM, C674X_OP_STB_IMM,
                        C674X_OP_STH_IMM, C674X_OP_STH_IMM
                    };
                    uint8_t ptr = (uint8_t)((s ? 32u : 0u) + 4u + ((hw >> 7) & 3u));
                    out->dst = creg3(t, rs, (hw >> 4) & 7u);
                    out->src2 = ptr;
                    out->op = ldst ? lops[kind] : sops[kind];
                    if (j10 == 0u) {
                        uint32_t ucst4 = (j11 << 3) | ((hw >> 13) & 7u);
                        out->imm = ucst4 << scale;
                        out->aux = (uint8_t)(0u | amr_flag_for_slot(ptr));
                        return 1;
                    } else {
                        /* j10=1, j11=1 (Dstk already handled above): Dinc/Ddec */
                        uint32_t ucst2 = ((hw >> 13) & 1u) + 1u;
                        uint32_t j14 = (hw >> 14) & 1u;
                        uint32_t delta = ucst2 << scale;
                        out->imm = j14 ? (uint32_t)(0u - delta) : delta;
                        out->aux = (uint8_t)((j14 ? 1u : 2u) | amr_flag_for_slot(ptr));
                        return 1;
                    }
                }
            }
        }
        /* Compact .L: L3 (non-sat), L3i, L2c */
        if (low2 == 0u) {
            uint32_t j3 = (hw >> 3) & 1u;
            uint32_t j10 = (hw >> 10) & 1u;
            uint32_t j11 = (hw >> 11) & 1u;
            if (j3 == 0u && j10 == 0u && !sat) {
                out->src1 = creg3(s, rs, (hw >> 13) & 7u);
                out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                out->dst = creg3(s, rs, (hw >> 4) & 7u);
                out->op = j11 ? C674X_OP_SUB_RR : C674X_OP_ADD_RR;
                return 1;
            }
            if (j3 == 0u && j10 == 1u) {
                static const int32_t imm_tbl[16] = {
                    8, 1, 2, 3, 4, 5, 6, 7, -8, -7, -6, -5, -4, -3, -2, -1
                };
                out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                out->dst = creg3(s, rs, (hw >> 4) & 7u);
                out->imm = (uint32_t)imm_tbl[(j11 << 3) | ((hw >> 13) & 7u)];
                out->op = C674X_OP_ADD_RI;
                return 1;
            }
            if (j3 == 1u && j10 == 1u) {
                static const uint8_t l2c_ops[8] = {
                    C674X_OP_AND_RR, C674X_OP_OR_RR, C674X_OP_XOR_RR, C674X_OP_CMPEQ_RR,
                    C674X_OP_CMPLT_RR, C674X_OP_CMPGT_RR, C674X_OP_CMPLTU_RR, C674X_OP_CMPGTU_RR
                };
                out->src1 = creg3(s, rs, (hw >> 13) & 7u);
                out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                out->dst = (uint8_t)((s ? 32u : 0u) + ((hw >> 4) & 1u));
                out->op = l2c_ops[(j11 << 2) | ((hw >> 5) & 3u)];
                return 1;
            }
        }
        /* Compact .S branches & ALU */
        if (low2 == 1u) {
            uint32_t j3 = (hw >> 3) & 1u;
            uint32_t j4 = (hw >> 4) & 1u;
            uint32_t j5 = (hw >> 5) & 1u;
            uint32_t j10 = (hw >> 10) & 1u;
            uint32_t j11 = (hw >> 11) & 1u;
            if (j3 == 1u && br) {
                uint32_t pce1 = ci->addr & ~31u;
                if (j5 == 0u && j4 == 1u) {
                    int32_t disp = sext32((hw >> 6) & 0x3ffu, 10u);
                    out->op = C674X_OP_CALLP;
                    out->dst = s ? C674X_REG_B(3u) : C674X_REG_A(3u);
                    out->imm = pce1 + ((uint32_t)disp << 2);
                    out->addr = ci->packet_next;
                    return 1;
                }
                if ((hw & 0xc000u) == 0xc000u) {
                    out->imm = pce1 + (((hw >> 6) & 0xffu) << 1);
                } else {
                    int32_t disp = sext32((hw >> 6) & 0x7fu, 7u);
                    out->imm = pce1 + ((uint32_t)disp << 1);
                }
                out->op = C674X_OP_B_IMM;
                return 1;
            }
            if (j3 == 1u && !br && j10 == 0u && (!sat || j11 != 0u)) {
                out->src1 = creg3(s, rs, (hw >> 13) & 7u);
                out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                out->dst = creg3(s, rs, (hw >> 4) & 7u);
                out->op = j11 ? C674X_OP_SUB_RR : C674X_OP_ADD_RR;
                return 1;
            }
        }
        /* Compact low2 == 3: M3 / Sx1b / Dx5p / LSDmvto / LSDmvfr / Dx2op / Dx5 / Lx5 / Sx5 / LSDx1c / LSDx1 */
        if (low2 == 3u) {
            if ((hw & 0x001eu) == 0x001eu) {
                /* M3 (Figure E-5): MPY/MPYH/MPYLH/MPYHL (non-sat) */
                if (!sat) {
                    static const uint8_t m3_ops[4] = {
                        C674X_OP_MPY, C674X_OP_MPYH, C674X_OP_MPYLH, C674X_OP_MPYHL
                    };
                    out->src1 = creg3(s, rs, (hw >> 13) & 7u);
                    out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                    out->dst = creg_pair2(s, rs, (hw >> 10) & 3u);
                    out->op = m3_ops[(hw >> 5) & 3u];
                    return 1;
                }
                if (*cold_count >= cold_cap) return 0;
                out->op = C674X_OP_COLD16;
                out->imm = *cold_count;
                cold_pool[(*cold_count)++] = *ci;
                return 1;
            }
            if ((hw & 0x187eu) == 0x006eu) {
                /* Sx1b (Figure F-32): BNOP RB710, CN3 */
                out->op = C674X_OP_B_REG;
                out->src2 = (uint8_t)(32u + ((hw >> 7) & 0xfu));
                return 1;
            }
            if ((hw & 0x1c7eu) == 0x0c76u) {
                /* Dx5p (Figure C-19): ADDAW / SUBAW B15, ucst5, B15 */
                uint32_t ucst5 = (((hw >> 8) & 3u) << 3) | ((hw >> 13) & 7u);
                uint32_t delta = ucst5 << 2;
                out->src2 = C674X_REG_B(15u);
                out->dst = C674X_REG_B(15u);
                out->imm = ((hw >> 7) & 1u) ? (uint32_t)(0u - delta) : delta;
                out->op = C674X_OP_ADD_RI;
                return 1;
            }
            if (((hw >> 5) & 1u) == 0u) {
                /* LSDmvto (j6=0) / LSDmvfr (j6=1) */
                if (((hw >> 6) & 1u) == 0u) {
                    out->src2 = (uint8_t)((xside ? 32u : 0u) + ((hw >> 7) & 31u));
                    out->dst = creg3(s, rs, (hw >> 13) & 7u);
                } else {
                    out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                    out->dst = (uint8_t)((s ? 32u : 0u) + ((((hw >> 10) & 3u) << 3) | ((hw >> 13) & 7u)));
                }
                out->op = C674X_OP_MV;
                return 1;
            }
            /* j5 == 1, j2 == 1, j1 == 1 */
            {
                uint32_t j6 = (hw >> 6) & 1u;
                uint32_t u = (hw >> 3) & 3u;
                uint32_t j10 = (hw >> 10) & 1u;
                uint32_t j11 = (hw >> 11) & 1u;
                if (j6 == 0u) {
                    if (u == 2u) {
                        if (j10 == 0u) {
                            uint8_t r15 = creg3(s, rs, (hw >> 13) & 7u);
                            out->src1 = r15;
                            out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                            out->dst = r15;
                            out->op = j11 ? C674X_OP_SUB_RR : C674X_OP_ADD_RR;
                            return 1;
                        } else {
                            uint32_t ucst5 = (((hw >> 11) & 3u) << 3) | ((hw >> 13) & 7u);
                            out->src2 = C674X_REG_B(15u);
                            out->dst = creg3(s, rs, (hw >> 7) & 7u);
                            out->imm = ucst5 << 2;
                            out->op = C674X_OP_ADD_RI;
                            return 1;
                        }
                    }
                    if (u == 0u && j10 == 1u) {
                        uint32_t raw5 = (t << 4) | (j11 << 3) | ((hw >> 13) & 7u);
                        out->dst = creg3(s, rs, (hw >> 7) & 7u);
                        out->imm = (uint32_t)sext32(raw5, 5u);
                        out->op = C674X_OP_MVK;
                        return 1;
                    }
                    if (u == 0u && j10 == 0u && t == 0u) {
                        out->src2 = creg3(s, rs, (hw >> 7) & 7u);
                        out->dst = (uint8_t)((s ? 32u : 0u) + j11);
                        out->imm = (hw >> 13) & 7u;
                        out->op = C674X_OP_CMPEQ_RI;
                        return 1;
                    }
                    if (u == 1u) {
                        if (j10 == 0u) {
                            uint8_t r15 = creg3(s, rs, (hw >> 13) & 7u);
                            out->src1 = r15;
                            out->src2 = creg3(xside, rs, (hw >> 7) & 7u);
                            out->dst = r15;
                            out->op = j11 ? C674X_OP_SUB_RR : C674X_OP_ADD_RR;
                            return 1;
                        } else {
                            uint32_t ucst5 = (((hw >> 11) & 3u) << 3) | ((hw >> 13) & 7u);
                            uint8_t r97 = creg3(s, rs, (hw >> 7) & 7u);
                            out->src2 = r97;
                            out->dst = r97;
                            out->imm = ucst5;
                            out->op = C674X_OP_ADD_RI;
                            return 1;
                        }
                    }
                } else {
                    if (t == 0u && j11 == 1u && j10 == 0u) {
                        /* LSDx1c */
                        out->dst = creg3(s, rs, (hw >> 7) & 7u);
                        out->imm = (hw >> 13) & 1u;
                        out->op = C674X_OP_MVK;
                        return 1;
                    }
                    if (t == 1u && j11 == 1u && j10 == 0u) {
                        uint32_t op13 = (hw >> 13) & 7u;
                        uint8_t r97 = creg3(s, rs, (hw >> 7) & 7u);
                        if (op13 == 0u || op13 == 1u) {
                            out->dst = r97; out->imm = op13; out->op = C674X_OP_MVK; return 1;
                        }
                        if (op13 == 2u && (u == 0u || u == 1u)) {
                            out->dst = r97; out->src2 = r97; out->imm = 0u; out->op = C674X_OP_SUB_IR; return 1;
                        }
                        if (op13 == 3u) {
                            out->dst = r97; out->src2 = r97; out->imm = 0xffffffffu; out->op = C674X_OP_ADD_RI; return 1;
                        }
                        if (op13 == 5u) {
                            out->dst = r97; out->src2 = r97; out->imm = 1u; out->op = C674X_OP_ADD_RI; return 1;
                        }
                        if (op13 == 7u) {
                            out->dst = r97; out->src2 = r97; out->imm = 1u; out->op = C674X_OP_XOR_RI; return 1;
                        }
                    }
                }
            }
        }

        /* Fallback to exact exec_insn16 */
        if (*cold_count >= cold_cap) return 0;
        out->op = C674X_OP_COLD16;
        out->imm = *cold_count;
        cold_pool[(*cold_count)++] = *ci;
        return 1;
    }

    /* ---- Standard 32-bit Instruction Pre-Decode ---- */
    {
        uint32_t w = ci->raw;
        uint32_t creg = (w >> 29) & 7u;
        uint32_t z = (w >> 28) & 1u;
        uint32_t s = (w >> 1) & 1u;
        uint32_t x = (w >> 12) & 1u;
        uint32_t low3 = (w >> 2) & 7u;
        uint32_t rd_idx = bits_u32(w, 23u, 5u);
        uint32_t r2_idx = bits_u32(w, 18u, 5u);
        uint32_t r1_idx = bits_u32(w, 13u, 5u);
        uint8_t dst = (uint8_t)((s ? 32u : 0u) + rd_idx);
        uint8_t s1_loc = (uint8_t)((s ? 32u : 0u) + r1_idx);
        uint8_t s1_x   = (uint8_t)(((s ^ x) ? 32u : 0u) + r1_idx);
        uint8_t s2_loc = (uint8_t)((s ? 32u : 0u) + r2_idx);
        uint8_t s2_x   = (uint8_t)(((s ^ x) ? 32u : 0u) + r2_idx);
        uint8_t p2_x   = (uint8_t)(((s ^ x) ? 32u : 0u) + (r2_idx & 0x1eu));
        uint8_t pdst   = (uint8_t)((s ? 32u : 0u) + (rd_idx & 0x1eu));
        int32_t scst5  = sext32(r1_idx, 5u);
        uint32_t ucst5 = r1_idx;
        int unpred_ext = (creg == 0u && z == 1u);

        if ((w & 0xfffe1ffcu) == 0u) {
            out->op = C674X_OP_NOP;
            return 1;
        }
        if (unpred_ext) {
            out->pred_reg = 0xffu;
            out->pred_inv = 0u;
        }

        switch (low3) {
        case 1u:
        case 5u:
        {
            /* Short .D loads & stores (constant-offset forms only; reg-offset falls back cleanly) */
            uint32_t mode = (w >> 9) & 15u;
            uint32_t op = (w >> 4) & 7u;
            uint32_t bit8 = (w >> 8) & 1u;
            if ((mode & 4u) == 0u && bit8 == 0u) {
                /* Constant offset ucst5, aligned standard load/store */
                uint32_t y = (w >> 7) & 1u;
                uint8_t base = (uint8_t)((y ? 32u : 0u) + r2_idx);
                uint8_t dslot = dst;
                uint32_t scale = 0u;
                uint8_t fast_op = 0u;
                int ok = 1;
                if (low3 == 1u) {
                    switch (op) {
                    case 0u: fast_op = C674X_OP_LDHU_IMM; scale = 1u; break;
                    case 2u: fast_op = C674X_OP_LDB_IMM;  scale = 0u; break;
                    case 4u: fast_op = C674X_OP_LDH_IMM;  scale = 1u; break;
                    case 6u: fast_op = C674X_OP_LDW_IMM;  scale = 2u; break;
                    default: ok = 0; break;
                    }
                } else {
                    switch (op) {
                    case 1u: fast_op = C674X_OP_LDBU_IMM; scale = 0u; break;
                    case 3u: fast_op = C674X_OP_STB_IMM;  scale = 0u; break;
                    case 5u: fast_op = C674X_OP_STH_IMM;  scale = 1u; break;
                    case 7u: fast_op = C674X_OP_STW_IMM;  scale = 2u; break;
                    default: ok = 0; break;
                    }
                }
                if (ok) {
                    uint32_t delta = ucst5 << scale;
                    uint8_t amode = 0u;
                    int neg = ((mode & 1u) == 0u);
                    if ((mode & 8u) == 0u) {
                        amode = 0u;
                    } else if ((mode & 2u) == 0u) {
                        amode = 1u; /* pre-modify */
                    } else {
                        amode = 2u; /* post-modify */
                    }
                    out->op = fast_op;
                    out->dst = dslot;
                    out->src2 = base;
                    out->imm = neg ? (uint32_t)(0u - delta) : delta;
                    out->aux = (uint8_t)(amode | amr_flag_for_slot(base));
                    return 1;
                }
            } else if ((mode & 4u) == 0u && bit8 == 1u && low3 == 1u && (op == 4u || op == 6u)) {
                /* Aligned LDDW (op=6) / STDW (op=4) with constant offset */
                uint32_t y = (w >> 7) & 1u;
                uint8_t base = (uint8_t)((y ? 32u : 0u) + r2_idx);
                uint32_t delta = ucst5 << 3;
                uint8_t amode = ((mode & 8u) == 0u) ? 0u : (((mode & 2u) == 0u) ? 1u : 2u);
                int neg = ((mode & 1u) == 0u);
                out->op = (op == 6u) ? C674X_OP_LDDW_IMM : C674X_OP_STDW_IMM;
                out->dst = pdst;
                out->src2 = base;
                out->imm = neg ? (uint32_t)(0u - delta) : delta;
                out->aux = (uint8_t)(amode | amr_flag_for_slot(base));
                return 1;
            }
            break;
        }
        case 3u:
        case 7u:
        {
            uint8_t base = ((w >> 7) & 1u) ? C674X_REG_B(15u) : C674X_REG_B(14u);
            uint32_t off15 = bits_u32(w, 8u, 15u);
            uint32_t op = (w >> 4) & 7u;
            if (low3 == 7u && unpred_ext) {
                unsigned sh = (op == 3u) ? 0u : ((op == 5u) ? 1u : 2u);
                out->op = C674X_OP_ADD_RI;
                out->dst = dst;
                out->src2 = base;
                out->imm = off15 << sh;
                return 1;
            }
            out->dst = dst;
            out->src2 = base;
            out->aux = 0u;
            if (low3 == 3u) {
                switch (op) {
                case 0u: out->op = C674X_OP_LDHU_IMM; out->imm = off15 << 1; return 1;
                case 2u: out->op = C674X_OP_LDB_IMM;  out->imm = off15;      return 1;
                case 4u: out->op = C674X_OP_LDH_IMM;  out->imm = off15 << 1; return 1;
                case 6u: out->op = C674X_OP_LDW_IMM;  out->imm = off15 << 2; return 1;
                default: break;
                }
            } else {
                switch (op) {
                case 1u: out->op = C674X_OP_LDBU_IMM; out->imm = off15;      return 1;
                case 3u: out->op = C674X_OP_STB_IMM;  out->imm = off15;      return 1;
                case 5u: out->op = C674X_OP_STH_IMM;  out->imm = off15 << 1; return 1;
                case 7u: out->op = C674X_OP_STW_IMM;  out->imm = off15 << 2; return 1;
                default: break;
                }
            }
            break;
        }
        case 2u:
        {
            uint32_t op7 = w & 0x0000007cu;
            if (op7 == 0x28u) {
                out->op = C674X_OP_MVK;
                out->dst = dst;
                out->imm = (uint32_t)sext32(bits_u32(w, 7u, 16u), 16u);
                return 1;
            }
            if (op7 == 0x68u) {
                out->op = C674X_OP_MVKH;
                out->dst = dst;
                out->imm = bits_u32(w, 7u, 16u) << 16;
                return 1;
            }
            {
                uint32_t op8 = w & 0x000000fcu;
                out->dst = dst;
                out->src2 = s2_loc;
                out->src1 = (uint8_t)bits_u32(w, 13u, 5u);
                out->aux = (uint8_t)bits_u32(w, 8u, 5u);
                if (op8 == 0x08u) { out->op = C674X_OP_EXTU_I; return 1; }
                if (op8 == 0x48u) { out->op = C674X_OP_EXT_I;  return 1; }
                if (op8 == 0x88u) { out->op = C674X_OP_SET_I;  return 1; }
                if (op8 == 0xc8u) { out->op = C674X_OP_CLR_I;  return 1; }
            }
            break;
        }
        case 4u:
        {
            if ((w & 0x0000007cu) == 0x00000010u) {
                int32_t disp = sext32(bits_u32(w, 7u, 21u), 21u);
                out->imm = (ci->addr & ~31u) + ((uint32_t)disp << 2);
                if (unpred_ext) {
                    out->op = C674X_OP_CALLP;
                    out->dst = s ? C674X_REG_B(3u) : C674X_REG_A(3u);
                    out->addr = ci->packet_next;
                } else {
                    out->op = C674X_OP_B_IMM;
                }
                return 1;
            }
            if ((w & 0x0000007cu) == 0x00000050u) {
                out->op = C674X_OP_ADD_RI;
                out->dst = dst;
                out->src2 = dst;
                out->imm = (uint32_t)sext32(bits_u32(w, 7u, 16u), 16u);
                return 1;
            }
            if ((w & 0x00000ffcu) == 0x00000d70u) {
                out->op = C674X_OP_SUB_RR;
                out->dst = dst;
                out->src1 = s2_x;
                out->src2 = s1_loc;
                return 1;
            }
            if ((w & 0x00000ffcu) == 0x000005f0u && !unpred_ext) {
                out->op = C674X_OP_MPYSP2DP;
                out->dst = pdst;
                out->src1 = s1_loc;
                out->src2 = s2_x;
                out->aux = (uint8_t)(s ? 16u : 0u);
                return 1;
            }
            break;
        }
        case 6u:
        {
            uint32_t op = w & 0x00000ffcu;
            out->dst = dst;
            out->src1 = s1_loc;
            out->src2 = s2_x;
            out->aux = (uint8_t)(s ? 16u : 0u);
            switch (op) {
            case 0x0058u:
                if (scst5 == 0) { out->op = C674X_OP_MV; return 1; }
                out->op = C674X_OP_ADD_RI; out->imm = (uint32_t)scst5; return 1;
            case 0x0078u: out->op = C674X_OP_ADD_RR; return 1;
            case 0x0098u: out->op = C674X_OP_SUB2; return 1;
            case 0x00b8u: out->op = C674X_OP_ADD2; return 1;
            case 0x00d8u: out->op = C674X_OP_SUB_IR; out->imm = (uint32_t)scst5; return 1;
            case 0x00f8u: out->op = C674X_OP_SUB_RR; return 1;
            case 0x02f8u: out->op = C674X_OP_SUB_RR; out->src1 = s1_x; out->src2 = s2_loc; return 1;
            case 0x0138u: out->op = C674X_OP_DPSP; out->src2 = p2_x; return 1;
            case 0x0218u:
            case 0x0e18u: out->op = C674X_OP_ADDSP; return 1;
            case 0x0238u:
            case 0x0e38u: out->op = C674X_OP_SUBSP; return 1;
            case 0x02b8u: out->op = C674X_OP_SUBSP; out->src1 = s1_x; out->src2 = s2_loc; return 1;
            /* Note: 0x0eb8 (reverse SUBSP.S) falls through to C674X_OP_COLD32 so
             * fp_addsub_sp(..., rev=1) preserves src1/src2 NaN/denormal FADCR flags. */
            case 0x0358u:
                if (r1_idx == 5u) {
                    out->op = C674X_OP_MVK;
                    out->imm = (uint32_t)sext32(r2_idx, 5u);
                    return 1;
                }
                break;
            case 0x0738u: out->op = C674X_OP_INTDP; out->dst = pdst; return 1;
            case 0x0958u: out->op = C674X_OP_INTSP; return 1;
            case 0x08d8u: out->op = C674X_OP_CMPGT_RI; out->imm = (uint32_t)scst5; return 1;
            case 0x08f8u: out->op = C674X_OP_CMPGT_RR; return 1;
            case 0x09d8u: out->op = C674X_OP_CMPGTU_RI; out->imm = ucst5; return 1;
            case 0x09f8u: out->op = C674X_OP_CMPGTU_RR; return 1;
            case 0x0a58u: out->op = C674X_OP_CMPEQ_RI; out->imm = (uint32_t)scst5; return 1;
            case 0x0a78u: out->op = C674X_OP_CMPEQ_RR; return 1;
            case 0x0ad8u: out->op = C674X_OP_CMPLT_RI; out->imm = (uint32_t)scst5; return 1;
            case 0x0af8u: out->op = C674X_OP_CMPLT_RR; return 1;
            case 0x0bd8u: out->op = C674X_OP_CMPLTU_RI; out->imm = ucst5; return 1;
            case 0x0bf8u: out->op = C674X_OP_CMPLTU_RR; return 1;
            case 0x0d58u: out->op = C674X_OP_LMBD_I; out->imm = ucst5 & 1u; return 1;
            case 0x0d78u: out->op = C674X_OP_LMBD_R; return 1;
            case 0x0dd8u: out->op = C674X_OP_XOR_RI; out->imm = (uint32_t)scst5; return 1;
            case 0x0df8u: out->op = C674X_OP_XOR_RR; return 1;
            case 0x0f58u: out->op = C674X_OP_AND_RI; out->imm = (uint32_t)scst5; return 1;
            case 0x0f78u: out->op = C674X_OP_AND_RR; return 1;
            case 0x0f98u: out->op = C674X_OP_ANDN_RR; return 1;
            case 0x0fd8u:
                if (scst5 == 0) { out->op = C674X_OP_MV; return 1; }
                out->op = C674X_OP_OR_RI; out->imm = (uint32_t)scst5; return 1;
            case 0x0ff8u: out->op = C674X_OP_OR_RR; return 1;
            default: break;
            }
            break;
        }
        case 0u:
        {
            if ((w & 0x0f83effeu) == 0x00000362u || (w & 0x0f830ffeu) == 0x00800362u) {
                /* B.S2 Src2 / BNOP.S2 Src2 (note: B IRP/NRP have different op 0x00e2 so won't match) */
                out->op = C674X_OP_B_REG;
                out->src2 = s2_x;
                return 1;
            }
            if ((w & 0x00001ffcu) == 0x00000120u) {
                int32_t disp = sext32(bits_u32(w, 16u, 12u), 12u);
                unsigned sh = ((ci->hdr_br_sat & 8u) != 0u) ? 1u : 2u;
                out->op = C674X_OP_B_IMM;
                out->imm = (ci->addr & ~31u) + ((uint32_t)disp << sh);
                return 1;
            }
            if ((w & 0x00001ffeu) == 0x00000162u) {
                int32_t disp = sext32(bits_u32(w, 16u, 7u), 7u);
                out->op = C674X_OP_MVK;
                out->dst = dst;
                out->imm = (ci->addr & ~31u) + ((uint32_t)disp << 2);
                return 1;
            }
            if ((w & 0x007c1ffcu) == 0x00000040u) {
                out->op = C674X_OP_MVK;
                out->dst = dst;
                out->imm = (uint32_t)scst5;
                return 1;
            }
            {
                uint32_t op = w & 0x00000ffcu;
                out->dst = dst;
                out->src1 = s1_loc;
                out->src2 = s2_x;
                out->aux = (uint8_t)(s ? 16u : 0u);
                switch (op) {
                case 0x0840u: if (!x) { out->op = C674X_OP_ADD_RR; out->src2 = s2_loc; return 1; } break;
                case 0x08c0u: if (!x) { out->op = C674X_OP_SUB_RR; out->src1 = s2_loc; out->src2 = s1_loc; return 1; } break;
                case 0x0940u: if (!x) { out->op = C674X_OP_ADD_RI; out->src2 = s2_loc; out->imm = ucst5; return 1; } break;
                case 0x09c0u: if (!x) { out->op = C674X_OP_ADD_RI; out->src2 = s2_loc; out->imm = 0u - ucst5; return 1; } break;
                case 0x0080u: out->op = C674X_OP_MPYH; return 1;
                case 0x0480u: out->op = C674X_OP_MPYHL; return 1;
                case 0x0800u: out->op = C674X_OP_MPY32; return 1;
                case 0x0880u: out->op = C674X_OP_MPYLH; return 1;
                case 0x0c80u: out->op = C674X_OP_MPY; return 1;
                case 0x0e00u: out->op = C674X_OP_MPYSP; return 1;
                case 0x0f80u: out->op = C674X_OP_MPYU; return 1;
                case 0x0060u: out->op = C674X_OP_ADD2; return 1;
                case 0x00a0u: out->op = C674X_OP_SPDP; out->dst = pdst; return 1;
                case 0x01a0u:
                    if (scst5 == 0) { out->op = C674X_OP_MV; return 1; }
                    out->op = C674X_OP_ADD_RI; out->imm = (uint32_t)scst5; return 1;
                case 0x01e0u: out->op = C674X_OP_ADD_RR; return 1;
                case 0x02a0u: out->op = C674X_OP_XOR_RI; out->imm = (uint32_t)scst5; return 1;
                case 0x02e0u: out->op = C674X_OP_XOR_RR; return 1;
                case 0x0460u: out->op = C674X_OP_SUB2; return 1;
                case 0x05a0u: out->op = C674X_OP_SUB_IR; out->imm = (uint32_t)scst5; return 1;
                case 0x05e0u: out->op = C674X_OP_SUB_RR; return 1;
                case 0x06a0u:
                    if (scst5 == 0) { out->op = C674X_OP_MV; return 1; }
                    out->op = C674X_OP_OR_RI; out->imm = (uint32_t)scst5; return 1;
                case 0x06e0u: out->op = C674X_OP_OR_RR; return 1;
                case 0x07a0u: out->op = C674X_OP_AND_RI; out->imm = (uint32_t)scst5; return 1;
                case 0x07e0u: out->op = C674X_OP_AND_RR; return 1;
                case 0x09a0u: out->op = C674X_OP_SHRU_RI; out->imm = ucst5; return 1;
                case 0x09e0u: out->op = C674X_OP_SHRU_RR; return 1;
                case 0x0ca0u: out->op = C674X_OP_SHL_RI; out->imm = ucst5; return 1;
                case 0x0ce0u: out->op = C674X_OP_SHL_RR; return 1;
                case 0x0da0u: out->op = C674X_OP_SHR_RI; out->imm = ucst5; return 1;
                case 0x0de0u: out->op = C674X_OP_SHR_RR; return 1;
                default: break;
                }
            }
            break;
        }
        default: break;
        }

        if (*cold_count >= cold_cap) return 0;
        out->op = C674X_OP_COLD32;
        out->imm = *cold_count;
        cold_pool[(*cold_count)++] = *ci;
        return 1;
    }
}

static inline uint32_t calc_ldst_addr(const struct c674x_cpu *cpu,
                                      const struct c674x_op *op,
                                      uint8_t *e1_reg,
                                      uint32_t *e1_val,
                                      unsigned *e1_n)
{
    uint32_t base = cpu->gpr[op->src2];
    uint32_t eff;
    uint8_t mode = op->aux & 3u;
    if (C674X_UNLIKELY((op->aux & 4u) != 0u && cpu->ctrl[C674X_CTRL_AMR] != 0u)) {
        eff = wrap_address(cpu, base, op->imm, (unsigned)(op->src2 & 31u), (unsigned)(op->src2 >> 5));
    } else {
        eff = base + op->imm;
    }
    if (mode == 0u) return eff;
    e1_reg[*e1_n] = op->src2;
    e1_val[*e1_n] = eff;
    (*e1_n)++;
    return (mode == 1u) ? eff : base;
}

static inline void commit_e1_writes(struct c674x_cpu *cpu,
                                    const uint8_t *e1_reg,
                                    const uint32_t *e1_val,
                                    unsigned e1_n)
{
    uint32_t next_slot = (uint32_t)((cpu->cycle + 1ULL) & C674X_WB_RING_MASK);
    unsigned k;
    if (C674X_LIKELY((cpu->wb_mask & (uint16_t)(1u << next_slot)) == 0u)) {
        for (k = 0u; k < e1_n; ++k) {
            cpu->gpr[e1_reg[k]] = e1_val[k];
        }
    } else {
        for (k = 0u; k < e1_n; ++k) {
            schedule_gpr_write(cpu, 1u, e1_reg[k], e1_val[k]);
        }
    }
}

/* Shared pre-decoded op-case macro body so exec_op_list (switch) and
 * c674x_run_cycles (zero-call computed-goto / switch) share 100% identical semantics. */
#define C674X_OP_DISPATCH_CASES(OP_CASE, OP_NEXT, OP_PUSH_E1, OP_FAULT_RET) \
    OP_CASE(NOP) \
        OP_NEXT(); \
    OP_CASE(COLD32) { \
        if (e1_n > 0u) { \
            unsigned k; \
            for (k = 0u; k < e1_n; ++k) schedule_gpr_write(cpu, 1u, e1_reg[k], e1_val[k]); \
            e1_n = 0u; \
        } \
        execute_insn(cpu, &cold_pool[op->imm], NULL, cpu->cycle); \
        if (C674X_UNLIKELY(cpu->status != C674X_OK)) { OP_FAULT_RET; } \
        OP_NEXT(); \
    } \
    OP_CASE(COLD16) { \
        if (e1_n > 0u) { \
            unsigned k; \
            for (k = 0u; k < e1_n; ++k) schedule_gpr_write(cpu, 1u, e1_reg[k], e1_val[k]); \
            e1_n = 0u; \
        } \
        exec_insn16(cpu, &cold_pool[op->imm]); \
        if (C674X_UNLIKELY(cpu->status != C674X_OK)) { OP_FAULT_RET; } \
        OP_NEXT(); \
    } \
    OP_CASE(MV) \
        OP_PUSH_E1(op->dst, gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(MVK) \
        OP_PUSH_E1(op->dst, op->imm); \
        OP_NEXT(); \
    OP_CASE(MVKH) \
        OP_PUSH_E1(op->dst, (gpr[op->dst] & 0xffffu) | op->imm); \
        OP_NEXT(); \
    OP_CASE(ADD_RR) \
        OP_PUSH_E1(op->dst, gpr[op->src1] + gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(ADD_RI) \
        OP_PUSH_E1(op->dst, gpr[op->src2] + op->imm); \
        OP_NEXT(); \
    OP_CASE(SUB_RR) \
        OP_PUSH_E1(op->dst, gpr[op->src1] - gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(SUB_IR) \
        OP_PUSH_E1(op->dst, op->imm - gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(AND_RR) \
        OP_PUSH_E1(op->dst, gpr[op->src1] & gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(AND_RI) \
        OP_PUSH_E1(op->dst, gpr[op->src2] & op->imm); \
        OP_NEXT(); \
    OP_CASE(ANDN_RR) \
        OP_PUSH_E1(op->dst, gpr[op->src1] & ~gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(OR_RR) \
        OP_PUSH_E1(op->dst, gpr[op->src1] | gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(OR_RI) \
        OP_PUSH_E1(op->dst, gpr[op->src2] | op->imm); \
        OP_NEXT(); \
    OP_CASE(XOR_RR) \
        OP_PUSH_E1(op->dst, gpr[op->src1] ^ gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(XOR_RI) \
        OP_PUSH_E1(op->dst, gpr[op->src2] ^ op->imm); \
        OP_NEXT(); \
    OP_CASE(SHL_RI) \
        OP_PUSH_E1(op->dst, gpr[op->src2] << op->imm); \
        OP_NEXT(); \
    OP_CASE(SHL_RR) { \
        uint32_t c = gpr[op->src1] & 63u; \
        OP_PUSH_E1(op->dst, (c >= 32u) ? 0u : (gpr[op->src2] << c)); \
        OP_NEXT(); \
    } \
    OP_CASE(SHR_RI) \
        OP_PUSH_E1(op->dst, (uint32_t)((int32_t)gpr[op->src2] >> op->imm)); \
        OP_NEXT(); \
    OP_CASE(SHR_RR) { \
        uint32_t c = gpr[op->src1] & 63u; \
        uint32_t v = gpr[op->src2]; \
        OP_PUSH_E1(op->dst, (c >= 32u) ? (((int32_t)v < 0) ? 0xffffffffu : 0u) : (uint32_t)((int32_t)v >> c)); \
        OP_NEXT(); \
    } \
    OP_CASE(SHRU_RI) \
        OP_PUSH_E1(op->dst, gpr[op->src2] >> op->imm); \
        OP_NEXT(); \
    OP_CASE(SHRU_RR) { \
        uint32_t c = gpr[op->src1] & 63u; \
        OP_PUSH_E1(op->dst, (c >= 32u) ? 0u : (gpr[op->src2] >> c)); \
        OP_NEXT(); \
    } \
    OP_CASE(EXT_I) \
        OP_PUSH_E1(op->dst, (uint32_t)((int32_t)(gpr[op->src2] << op->src1) >> op->aux)); \
        OP_NEXT(); \
    OP_CASE(EXTU_I) \
        OP_PUSH_E1(op->dst, (gpr[op->src2] << op->src1) >> op->aux); \
        OP_NEXT(); \
    OP_CASE(SET_I) { \
        uint32_t v = gpr[op->src2]; \
        uint32_t a = op->src1, b = op->aux; \
        OP_PUSH_E1(op->dst, (b < a) ? v : (v | ((0xffffffffu >> (31u - (b - a))) << a))); \
        OP_NEXT(); \
    } \
    OP_CASE(CLR_I) { \
        uint32_t v = gpr[op->src2]; \
        uint32_t a = op->src1, b = op->aux; \
        OP_PUSH_E1(op->dst, (b < a) ? v : (v & ~((0xffffffffu >> (31u - (b - a))) << a))); \
        OP_NEXT(); \
    } \
    OP_CASE(CMPEQ_RR) \
        OP_PUSH_E1(op->dst, (gpr[op->src1] == gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPEQ_RI) \
        OP_PUSH_E1(op->dst, (op->imm == gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPLT_RR) \
        OP_PUSH_E1(op->dst, ((int32_t)gpr[op->src1] < (int32_t)gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPLT_RI) \
        OP_PUSH_E1(op->dst, ((int32_t)op->imm < (int32_t)gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPGT_RR) \
        OP_PUSH_E1(op->dst, ((int32_t)gpr[op->src1] > (int32_t)gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPGT_RI) \
        OP_PUSH_E1(op->dst, ((int32_t)op->imm > (int32_t)gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPLTU_RR) \
        OP_PUSH_E1(op->dst, (gpr[op->src1] < gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPLTU_RI) \
        OP_PUSH_E1(op->dst, (op->imm < gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPGTU_RR) \
        OP_PUSH_E1(op->dst, (gpr[op->src1] > gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(CMPGTU_RI) \
        OP_PUSH_E1(op->dst, (op->imm > gpr[op->src2]) ? 1u : 0u); \
        OP_NEXT(); \
    OP_CASE(ADD2) { \
        uint32_t a = gpr[op->src1], b = gpr[op->src2]; \
        OP_PUSH_E1(op->dst, (((a & 0xffffu) + (b & 0xffffu)) & 0xffffu) | (((a >> 16) + (b >> 16)) << 16)); \
        OP_NEXT(); \
    } \
    OP_CASE(SUB2) { \
        uint32_t a = gpr[op->src1], b = gpr[op->src2]; \
        OP_PUSH_E1(op->dst, (((a & 0xffffu) - (b & 0xffffu)) & 0xffffu) | (((a >> 16) - (b >> 16)) << 16)); \
        OP_NEXT(); \
    } \
    OP_CASE(LMBD_I) { \
        uint32_t v = gpr[op->src2]; \
        OP_PUSH_E1(op->dst, (op->imm != 0u) ? clz32(v) : clz32(~v)); \
        OP_NEXT(); \
    } \
    OP_CASE(LMBD_R) { \
        uint32_t v = gpr[op->src2]; \
        OP_PUSH_E1(op->dst, ((gpr[op->src1] & 1u) != 0u) ? clz32(v) : clz32(~v)); \
        OP_NEXT(); \
    } \
    OP_CASE(LDW_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        schedule_gpr_write(cpu, 5u, op->dst, l2_read32_fast(cpu, a)); \
        OP_NEXT(); \
    } \
    OP_CASE(LDH_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        schedule_gpr_write(cpu, 5u, op->dst, (uint32_t)sext32(l2_read16_fast(cpu, a), 16u)); \
        OP_NEXT(); \
    } \
    OP_CASE(LDHU_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        schedule_gpr_write(cpu, 5u, op->dst, l2_read16_fast(cpu, a)); \
        OP_NEXT(); \
    } \
    OP_CASE(LDB_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        schedule_gpr_write(cpu, 5u, op->dst, (uint32_t)sext32(l2_read8_fast(cpu, a), 8u)); \
        OP_NEXT(); \
    } \
    OP_CASE(LDBU_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        schedule_gpr_write(cpu, 5u, op->dst, l2_read8_fast(cpu, a)); \
        OP_NEXT(); \
    } \
    OP_CASE(LDDW_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        uint64_t dv = l2_read64_fast(cpu, a); \
        schedule_gpr_write(cpu, 5u, op->dst, (uint32_t)dv); \
        schedule_gpr_write(cpu, 5u, (uint8_t)(op->dst + 1u), (uint32_t)(dv >> 32)); \
        OP_NEXT(); \
    } \
    OP_CASE(STW_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        l2_write32_fast(cpu, a, gpr[op->dst]); \
        if (C674X_UNLIKELY(cpu->status != C674X_OK)) { OP_FAULT_RET; } \
        OP_NEXT(); \
    } \
    OP_CASE(STH_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        l2_write16_fast(cpu, a, gpr[op->dst]); \
        if (C674X_UNLIKELY(cpu->status != C674X_OK)) { OP_FAULT_RET; } \
        OP_NEXT(); \
    } \
    OP_CASE(STB_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        l2_write8_fast(cpu, a, gpr[op->dst]); \
        if (C674X_UNLIKELY(cpu->status != C674X_OK)) { OP_FAULT_RET; } \
        OP_NEXT(); \
    } \
    OP_CASE(STDW_IMM) { \
        uint32_t a = calc_ldst_addr(cpu, op, e1_reg, e1_val, &e1_n); \
        uint64_t val = ((uint64_t)gpr[op->dst + 1u] << 32) | (uint64_t)gpr[op->dst]; \
        l2_write64_fast(cpu, a, val); \
        if (C674X_UNLIKELY(cpu->status != C674X_OK)) { OP_FAULT_RET; } \
        OP_NEXT(); \
    } \
    OP_CASE(MPY32) \
        schedule_gpr_write(cpu, 4u, op->dst, gpr[op->src1] * gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(MPY) \
        schedule_gpr_write(cpu, 2u, op->dst, \
                           (uint32_t)(sext32(gpr[op->src1], 16u) * sext32(gpr[op->src2], 16u))); \
        OP_NEXT(); \
    OP_CASE(MPYU) \
        schedule_gpr_write(cpu, 2u, op->dst, \
                           (gpr[op->src1] & 0xffffu) * (gpr[op->src2] & 0xffffu)); \
        OP_NEXT(); \
    OP_CASE(MPYH) \
        schedule_gpr_write(cpu, 2u, op->dst, \
                           (uint32_t)(((int32_t)gpr[op->src1] >> 16) * ((int32_t)gpr[op->src2] >> 16))); \
        OP_NEXT(); \
    OP_CASE(MPYHL) \
        schedule_gpr_write(cpu, 2u, op->dst, \
                           (uint32_t)(((int32_t)gpr[op->src1] >> 16) * sext32(gpr[op->src2], 16u))); \
        OP_NEXT(); \
    OP_CASE(MPYLH) \
        schedule_gpr_write(cpu, 2u, op->dst, \
                           (uint32_t)(sext32(gpr[op->src1], 16u) * ((int32_t)gpr[op->src2] >> 16))); \
        OP_NEXT(); \
    OP_CASE(ADDSP) { \
        uint32_t a = gpr[op->src1], b = gpr[op->src2]; \
        uint32_t ae = (a >> 23) & 0xffu, be = (b >> 23) & 0xffu; \
        if (C674X_LIKELY(((cpu->ctrl[C674X_CTRL_FADCR] | cpu->ctrl[C674X_CTRL_FMCR]) & 0x06000600u) == 0u \
                         && (ae != 0u || (a & 0x7fffffu) == 0u) && ae != 255u \
                         && (be != 0u || (b & 0x7fffffu) == 0u) && be != 255u)) { \
            double da = (double)u32_to_f32(a), db = (double)u32_to_f32(b); \
            double sum = da + db; \
            uint32_t r = f32_to_u32((float)sum); \
            uint32_t re = (r >> 23) & 0xffu; \
            if (C674X_LIKELY((re != 0u || ((r & 0x7fffffu) == 0u && sum == 0.0)) && re != 255u)) { \
                schedule_gpr_write(cpu, 4u, op->dst, r); \
                if (C674X_UNLIKELY((double)u32_to_f32(r) != sum \
                                   || (da != 0.0 && db != 0.0 && (sum == da || sum == db)))) { \
                    schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, 0x80u << op->aux); \
                } \
                OP_NEXT(); \
            } \
        } \
        { \
            uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + op->aux)) & 3u; \
            uint32_t fl = 0u; \
            uint32_t r = fp_addsub_sp(a, b, rm, 0, 0, &fl); \
            schedule_gpr_write(cpu, 4u, op->dst, r); \
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << op->aux); \
        } \
        OP_NEXT(); \
    } \
    OP_CASE(SUBSP) { \
        uint32_t a = gpr[op->src1], b = gpr[op->src2]; \
        uint32_t ae = (a >> 23) & 0xffu, be = (b >> 23) & 0xffu; \
        if (C674X_LIKELY(((cpu->ctrl[C674X_CTRL_FADCR] | cpu->ctrl[C674X_CTRL_FMCR]) & 0x06000600u) == 0u \
                         && (ae != 0u || (a & 0x7fffffu) == 0u) && ae != 255u \
                         && (be != 0u || (b & 0x7fffffu) == 0u) && be != 255u)) { \
            double da = (double)u32_to_f32(a), db = (double)u32_to_f32(b); \
            double sum = da - db; \
            uint32_t r = f32_to_u32((float)sum); \
            uint32_t re = (r >> 23) & 0xffu; \
            if (C674X_LIKELY((re != 0u || ((r & 0x7fffffu) == 0u && sum == 0.0)) && re != 255u)) { \
                schedule_gpr_write(cpu, 4u, op->dst, r); \
                if (C674X_UNLIKELY((double)u32_to_f32(r) != sum \
                                   || (da != 0.0 && db != 0.0 && (sum == da || sum == -db)))) { \
                    schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, 0x80u << op->aux); \
                } \
                OP_NEXT(); \
            } \
        } \
        { \
            uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + op->aux)) & 3u; \
            uint32_t fl = 0u; \
            uint32_t r = fp_addsub_sp(a, b, rm, 1, 0, &fl); \
            schedule_gpr_write(cpu, 4u, op->dst, r); \
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << op->aux); \
        } \
        OP_NEXT(); \
    } \
    OP_CASE(MPYSP) { \
        uint32_t a = gpr[op->src1], b = gpr[op->src2]; \
        uint32_t ae = (a >> 23) & 0xffu, be = (b >> 23) & 0xffu; \
        if (C674X_LIKELY(((cpu->ctrl[C674X_CTRL_FADCR] | cpu->ctrl[C674X_CTRL_FMCR]) & 0x06000600u) == 0u \
                         && (ae != 0u || (a & 0x7fffffu) == 0u) && ae != 255u \
                         && (be != 0u || (b & 0x7fffffu) == 0u) && be != 255u)) { \
            double prod = (double)u32_to_f32(a) * (double)u32_to_f32(b); \
            uint32_t r = f32_to_u32((float)prod); \
            uint32_t re = (r >> 23) & 0xffu; \
            if (C674X_LIKELY((re != 0u || ((r & 0x7fffffu) == 0u && prod == 0.0)) && re != 255u)) { \
                schedule_gpr_write(cpu, 4u, op->dst, r); \
                if (C674X_UNLIKELY((double)u32_to_f32(r) != prod)) { \
                    schedule_or_ctrl(cpu, 4u, C674X_CTRL_FMCR, 0x80u << op->aux); \
                } \
                OP_NEXT(); \
            } \
        } \
        { \
            uint32_t rm = (cpu->ctrl[C674X_CTRL_FMCR] >> (9u + op->aux)) & 3u; \
            uint32_t fl = 0u; \
            uint32_t r = fp_mpysp(a, b, rm, &fl); \
            schedule_gpr_write(cpu, 4u, op->dst, r); \
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FMCR, fl << op->aux); \
        } \
        OP_NEXT(); \
    } \
    OP_CASE(MPYSP2DP) { \
        uint32_t a = gpr[op->src1], b = gpr[op->src2]; \
        uint32_t ae = (a >> 23) & 0xffu, be = (b >> 23) & 0xffu; \
        if (C674X_LIKELY((ae != 0u || (a & 0x7fffffu) == 0u) && ae != 255u \
                         && (be != 0u || (b & 0x7fffffu) == 0u) && be != 255u)) { \
            uint64_t r = f64_to_u64((double)u32_to_f32(a) * (double)u32_to_f32(b)); \
            schedule_gpr_write(cpu, 4u, op->dst, (uint32_t)r); \
            schedule_gpr_write(cpu, 5u, (uint8_t)(op->dst + 1u), (uint32_t)(r >> 32)); \
        } else { \
            uint32_t fl = 0u; \
            uint64_t r = fp_mpysp2dp(a, b, &fl); \
            schedule_gpr_write(cpu, 4u, op->dst, (uint32_t)r); \
            schedule_gpr_write(cpu, 5u, (uint8_t)(op->dst + 1u), (uint32_t)(r >> 32)); \
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FMCR, fl << op->aux); \
        } \
        OP_NEXT(); \
    } \
    OP_CASE(SPDP) { \
        uint32_t v2 = gpr[op->src2]; \
        uint32_t exp = (v2 >> 23) & 0xffu, frac = v2 & 0x7fffffu; \
        if (C674X_LIKELY((exp != 0u || frac == 0u) && exp != 255u)) { \
            uint64_t r = f64_to_u64((double)u32_to_f32(v2)); \
            schedule_gpr_write(cpu, 1u, op->dst, (uint32_t)r); \
            schedule_gpr_write(cpu, 2u, (uint8_t)(op->dst + 1u), (uint32_t)(r >> 32)); \
        } else { \
            uint32_t sign = v2 & 0x80000000u, fl = 0u; \
            uint64_t r; \
            if (exp == 255u) { \
                if (frac != 0u) { r = 0x7fffffffffffffffULL; fl = ((frac & 0x400000u) != 0u) ? 2u : 0x12u; } \
                else { r = ((uint64_t)sign << 32) | 0x7ff0000000000000ULL; fl = 0x20u; } \
            } else { \
                r = (uint64_t)sign << 32; fl = 0x88u; \
            } \
            schedule_write_pair(cpu, 1u, 2u, op->dst, r); \
            schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << op->aux); \
        } \
        OP_NEXT(); \
    } \
    OP_CASE(DPSP) { \
        uint64_t raw = ((uint64_t)gpr[op->src2 + 1u] << 32) | (uint64_t)gpr[op->src2]; \
        uint32_t exp = (uint32_t)((raw >> 52) & 0x7ffu); \
        uint64_t frac = raw & 0x000fffffffffffffULL; \
        if (C674X_LIKELY(((cpu->ctrl[C674X_CTRL_FADCR] | cpu->ctrl[C674X_CTRL_FMCR]) & 0x06000600u) == 0u \
                         && (exp != 0u || frac == 0u) && exp != 2047u)) { \
            double d = u64_to_f64(raw); \
            uint32_t r = f32_to_u32((float)d); \
            uint32_t re = (r >> 23) & 0xffu; \
            if (C674X_LIKELY((re != 0u || ((r & 0x7fffffu) == 0u && d == 0.0)) && re != 255u)) { \
                schedule_gpr_write(cpu, 4u, op->dst, r); \
                if (C674X_UNLIKELY((double)u32_to_f32(r) != d)) { \
                    schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, 0x80u << op->aux); \
                } \
                OP_NEXT(); \
            } \
        } \
        { \
            uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + op->aux)) & 3u; \
            uint32_t sign_sp = (uint32_t)(raw >> 32) & 0x80000000u; \
            uint32_t fl = 0u, r; \
            if (exp == 2047u) { \
                if (frac != 0u) { r = 0x7fffffffu; fl = ((frac & 0x0008000000000000ULL) != 0u) ? 2u : 0x12u; } \
                else { r = sign_sp | 0x7f800000u; fl = 0x20u; } \
            } else if (exp == 0u && frac != 0u) { \
                r = sign_sp; fl = 0x88u; \
            } else { \
                r = fp_round_dp_to_sp(u64_to_f64(raw), rm, &fl); \
            } \
            schedule_gpr_write(cpu, 4u, op->dst, r); \
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << op->aux); \
        } \
        OP_NEXT(); \
    } \
    OP_CASE(INTSP) { \
        uint32_t v2 = gpr[op->src2]; \
        if (C674X_LIKELY(((cpu->ctrl[C674X_CTRL_FADCR] | cpu->ctrl[C674X_CTRL_FMCR]) & 0x06000600u) == 0u)) { \
            double d = (double)(int32_t)v2; \
            uint32_t r = f32_to_u32((float)d); \
            schedule_gpr_write(cpu, 4u, op->dst, r); \
            if (C674X_UNLIKELY((double)u32_to_f32(r) != d)) { \
                schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, 0x80u << op->aux); \
            } \
        } else { \
            uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + op->aux)) & 3u; \
            uint32_t fl = 0u; \
            uint32_t r = fp_round_dp_to_sp((double)(int32_t)v2, rm, &fl); \
            schedule_gpr_write(cpu, 4u, op->dst, r); \
            schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << op->aux); \
        } \
        OP_NEXT(); \
    } \
    OP_CASE(INTDP) { \
        uint64_t r = f64_to_u64((double)(int32_t)gpr[op->src2]); \
        schedule_gpr_write(cpu, 4u, op->dst, (uint32_t)r); \
        schedule_gpr_write(cpu, 5u, (uint8_t)(op->dst + 1u), (uint32_t)(r >> 32)); \
        OP_NEXT(); \
    } \
    OP_CASE(B_IMM) \
        schedule_branch(cpu, op->imm); \
        OP_NEXT(); \
    OP_CASE(B_REG) \
        schedule_branch(cpu, gpr[op->src2]); \
        OP_NEXT(); \
    OP_CASE(CALLP) \
        OP_PUSH_E1(op->dst, op->addr); \
        schedule_branch(cpu, op->imm); \
        OP_NEXT();

static void exec_op_list(struct c674x_cpu *cpu,
                         const struct c674x_op *ops,
                         uint8_t count,
                         const struct c674x_insn *cold_pool,
                         uint8_t *e1_reg,
                         uint32_t *e1_val,
                         unsigned *e1_n_io)
{
    uint32_t *gpr = cpu->gpr;
    unsigned e1_n = *e1_n_io;
    uint8_t idx;
    const struct c674x_op *op;

#define SW_CASE(name) case C674X_OP_##name:
#define SW_NEXT() break
#define SW_PUSH_E1(reg, val) do { e1_reg[e1_n] = (reg); e1_val[e1_n] = (val); e1_n++; } while (0)
#define SW_FAULT_RET *e1_n_io = e1_n; return

    for (idx = 0u; idx < count; ++idx) {
        op = &ops[idx];
        if (op->op == C674X_OP_END) break;
        if (op->op == C674X_OP_SKIP_IF_FALSE) {
            if (((gpr[op->pred_reg] != 0u) ^ op->pred_inv) == 0u) ++idx;
            continue;
        }
        if (op->pred_reg != 0xffu && (((gpr[op->pred_reg] != 0u) ^ op->pred_inv) == 0u)) continue;
        switch (op->op) {
        C674X_OP_DISPATCH_CASES(SW_CASE, SW_NEXT, SW_PUSH_E1, SW_FAULT_RET)
        default: break;
        }
    }
#undef SW_CASE
#undef SW_NEXT
#undef SW_PUSH_E1
#undef SW_FAULT_RET
    *e1_n_io = e1_n;
}

/* ---- Halfword-Indexed Execute-Packet Cache ---- */

static void cache_mark_code_addr(struct c674x_pkt_cache *cache, uint32_t l2_base, uint32_t addr)
{
    uint32_t off = addr - l2_base;
    uint32_t pg = off >> 9;
    if (pg < 512u) {
        cache->code_page_mask[pg >> 6] |= (1ULL << (pg & 63u));
    }
}

static C674X_NOINLINE const struct c674x_cached_pkt *cache_compile_miss(struct c674x_cpu *cpu, uint32_t pc)
{
    struct c674x_pkt_cache *cache = cpu->cache;
    uint32_t off = pc - cpu->bus.l2_base;
    uint32_t hw_idx;
    uint16_t slot;
    struct c674x_packet pkt;
    struct c674x_cached_pkt *cp;
    uint8_t i;

    if (C674X_UNLIKELY(cache == NULL || (off & 1u) != 0u || (off >> 1) >= C674X_L2_HW_COUNT)) {
        return NULL;
    }
    hw_idx = off >> 1;

    if (!fetch_packet(cpu, pc, &pkt)) {
        return NULL;
    }
    if (cache->pkt_count >= C674X_PKT_POOL_CAP
        || cache->op_count + (uint32_t)pkt.count * 2u + 2u > C674X_OP_POOL_CAP
        || cache->cold_count + pkt.count + 2u > C674X_COLD_POOL_CAP) {
        c674x_cache_invalidate(cpu);
    }

    slot = (uint16_t)cache->pkt_count++;
    cp = &cache->pkts[slot];
    cp->next_pc = pkt.next_pc;
    cp->op_start = cache->op_count;
    cp->span = pkt.span;
    cp->spmask_bits = pkt.spmask_bits;
    cp->sploop_idx = pkt.sploop_idx;
    cp->idle_idx = pkt.idle_idx;
    cp->has_ctrl = (uint8_t)(((pkt.idle_idx >= 0) ? 1u : 0u) | ((pkt.sploop_idx >= 0) ? 2u : 0u));
    cp->cold_ctrl_idx = 0u;

    for (i = 0u; i < pkt.count; ++i) {
        const struct c674x_insn *ci = &pkt.insns[i];
        struct c674x_op tmp;
        if (!compile_op(ci, &tmp, cache->cold_insns, &cache->cold_count, C674X_COLD_POOL_CAP)) {
            c674x_cache_invalidate(cpu);
            return NULL;
        }
        if (tmp.op != C674X_OP_NOP) {
            if (tmp.pred_reg != 0xffu && tmp.op != C674X_OP_COLD32 && tmp.op != C674X_OP_COLD16) {
                struct c674x_op *pred_op = &cache->ops[cache->op_count++];
                pred_op->op = C674X_OP_SKIP_IF_FALSE;
                pred_op->pred_reg = tmp.pred_reg;
                pred_op->pred_inv = tmp.pred_inv;
                tmp.pred_reg = 0xffu;
            }
            cache->ops[cache->op_count++] = tmp;
        }
        cache_mark_code_addr(cache, cpu->bus.l2_base, ci->addr);
        cache_mark_code_addr(cache, cpu->bus.l2_base, (ci->addr & ~31u) + 28u);
    }
    cp->count = (uint8_t)(cache->op_count - cp->op_start);
    cache->ops[cache->op_count++].op = C674X_OP_END;
    if (pkt.sploop_idx >= 0) {
        cp->cold_ctrl_idx = (uint16_t)cache->cold_count;
        cache->cold_insns[cache->cold_count++] = pkt.insns[(uint8_t)pkt.sploop_idx];
    } else if (pkt.idle_idx >= 0) {
        cp->cold_ctrl_idx = (uint16_t)cache->cold_count;
        cache->cold_insns[cache->cold_count++] = pkt.insns[(uint8_t)pkt.idle_idx];
    }
    cache_mark_code_addr(cache, cpu->bus.l2_base, pc);
    cache->pkt_idx[hw_idx] = slot;
    return cp;
}

static inline const struct c674x_cached_pkt *cache_lookup_or_compile(struct c674x_cpu *cpu, uint32_t pc)
{
    struct c674x_pkt_cache *cache = cpu->cache;
    uint32_t off = pc - cpu->bus.l2_base;
    if (C674X_LIKELY(cache != NULL && off < cpu->bus.l2_size && (off & 1u) == 0u)) {
        uint16_t slot = cache->pkt_idx[off >> 1];
        if (C674X_LIKELY(slot != 0xffffu)) {
            return &cache->pkts[slot];
        }
    }
    return cache_compile_miss(cpu, pc);
}

/* ---- SPLOOP / SPLOOPD / SPLOOPW Loop Buffer ---- */

static int32_t spkernel_fetch_delay(unsigned ii, unsigned encoded)
{
    unsigned cycle_bits = (ii == 1u) ? 0u : (ii == 2u) ? 1u : (ii <= 4u) ? 2u : (ii <= 8u) ? 3u : 4u;
    unsigned cyc = encoded & ((1u << cycle_bits) - 1u);
    unsigned stage = 0u;
    unsigned bit;
    for (bit = 0u; bit < 6u - cycle_bits; ++bit) {
        stage |= ((encoded >> (5u - bit)) & 1u) << bit;
    }
    return (int32_t)(stage * ii + cyc);
}

static C674X_NOINLINE int compile_sploop_tpl(struct c674x_cpu *cpu,
                                             const struct c674x_insn *sl,
                                             uint32_t body_start_pc,
                                             struct c674x_sploop_tpl *tpl)
{
    uint32_t cur = body_start_pc;
    uint8_t dynlen = 0u;
    int found_kernel = 0;
    int32_t fetch_delay = 0;
    uint8_t immediate_reload = 0u;
    uint32_t cold_cnt = 0u;
    int32_t ii = (int32_t)sl->loop_ii;

    while (dynlen < C674X_LOOP_MAX_CYC) {
        struct c674x_packet pkt;
        struct c674x_loop_cycle *lc;
        uint8_t i, pad;

        if (!fetch_packet(cpu, cur, &pkt)) return 0;
        if (cpu->cache != NULL) {
            cache_mark_code_addr(cpu->cache, cpu->bus.l2_base, cur);
            cache_mark_code_addr(cpu->cache, cpu->bus.l2_base, (cur & ~31u) + 28u);
        }
        lc = &tpl->cycles[dynlen++];
        lc->count = 0u;
        lc->mask = pkt.spmask_bits;

        for (i = 0u; i < pkt.count; ++i) {
            const struct c674x_insn *ci = &pkt.insns[i];
            if ((ci->flags & C674X_IF_SPKERNEL) != 0u) {
                found_kernel = 1;
                fetch_delay = spkernel_fetch_delay(sl->loop_ii, ci->spkernel_kfstg);
                continue;
            }
            if ((ci->flags & C674X_IF_SPKERNELR) != 0u) {
                found_kernel = 1;
                immediate_reload = 1u;
                fetch_delay = 0;
                continue;
            }
            if ((ci->flags & C674X_IF_SPMASK) != 0u) continue;
            if (lc->count < C674X_LOOP_MAX_OPS) {
                uint8_t slot_i = lc->count++;
                lc->ops[slot_i] = *ci;
                if (!compile_op(ci, &lc->compiled[slot_i], tpl->loop_cold, &cold_cnt, C674X_LOOP_COLD_CAP)) {
                    cold_cnt = C674X_LOOP_COLD_CAP + 1u;
                }
            }
        }
        for (pad = 1u; pad < pkt.span && dynlen < C674X_LOOP_MAX_CYC; ++pad) {
            tpl->cycles[dynlen].count = 0u;
            tpl->cycles[dynlen].mask = 0u;
            dynlen++;
        }
        cur = pkt.next_pc;
        if (found_kernel) break;
    }

    if (!found_kernel) {
        fault_insn(cpu, C674X_FAULT_DECODE, sl->addr, sl->raw, sl->addr);
        return 0;
    }

    tpl->body_start_pc = body_start_pc;
    tpl->post_body_pc = cur;
    tpl->fetch_delay = fetch_delay;
    tpl->ii = sl->loop_ii;
    tpl->immediate_reload = immediate_reload;
    tpl->dynlen = dynlen;
    tpl->loop_cold_count = (uint8_t)(cold_cnt <= C674X_LOOP_COLD_CAP ? cold_cnt : 0u);
    tpl->steady_ready = 0u;

    if (cold_cnt <= C674X_LOOP_COLD_CAP && sl->loop_ii <= C674X_LOOP_MAX_II) {
        int ok = 1;
        int32_t ph;
        for (ph = 0; ph < ii; ++ph) {
            uint8_t sc = 0u;
            int32_t s;
            for (s = ph; s < (int32_t)dynlen; s += ii) {
                const struct c674x_loop_cycle *lc = &tpl->cycles[s];
                uint8_t j;
                for (j = 0u; j < lc->count; ++j) {
                    const struct c674x_insn *ci = &lc->ops[j];
                    struct c674x_op tmp;
                    if ((ci->unit_bit & lc->mask) != 0u || (ci->flags & C674X_IF_BNOP) != 0u) {
                        continue;
                    }
                    tmp = lc->compiled[j];
                    if (tmp.op == C674X_OP_NOP) continue;
                    if (tmp.pred_reg != 0xffu && tmp.op != C674X_OP_COLD32 && tmp.op != C674X_OP_COLD16) {
                        if (sc + 3u > C674X_LOOP_STEADY_CAP) { ok = 0; break; }
                        tpl->steady_ops[ph][sc].op = C674X_OP_SKIP_IF_FALSE;
                        tpl->steady_ops[ph][sc].pred_reg = tmp.pred_reg;
                        tpl->steady_ops[ph][sc].pred_inv = tmp.pred_inv;
                        sc++;
                        tmp.pred_reg = 0xffu;
                    } else if (sc + 2u > C674X_LOOP_STEADY_CAP) {
                        ok = 0; break;
                    }
                    tpl->steady_ops[ph][sc++] = tmp;
                }
                if (!ok) break;
            }
            if (!ok) break;
            tpl->steady_count[ph] = sc;
            tpl->steady_ops[ph][sc].op = C674X_OP_END;
        }
        if (ok) tpl->steady_ready = 1u;
    }
    tpl->valid = 1u;
    return 1;
}

static int launch_sploop(struct c674x_cpu *cpu, const struct c674x_insn *sl, uint32_t body_start_pc)
{
    struct c674x_active_loop *al = &cpu->loop;
    const struct c674x_sploop_tpl *tpl = NULL;

    if (C674X_LIKELY(cpu->cache != NULL)) {
        struct c674x_pkt_cache *cache = cpu->cache;
        uint32_t k;
        for (k = 0u; k < cache->sploop_tpl_count; ++k) {
            if (cache->sploop_tpls[k].valid
                && cache->sploop_tpls[k].body_start_pc == body_start_pc
                && cache->sploop_tpls[k].ii == sl->loop_ii) {
                tpl = &cache->sploop_tpls[k];
                break;
            }
        }
        if (tpl == NULL) {
            uint32_t slot = (cache->sploop_tpl_count < C674X_SPLOOP_CACHE_CAP)
                                ? cache->sploop_tpl_count++
                                : (body_start_pc >> 2) % C674X_SPLOOP_CACHE_CAP;
            if (!compile_sploop_tpl(cpu, sl, body_start_pc, &cache->sploop_tpls[slot])) {
                return 0;
            }
            tpl = &cache->sploop_tpls[slot];
        }
    } else {
        if (!compile_sploop_tpl(cpu, sl, body_start_pc, &al->inline_tpl)) {
            return 0;
        }
        tpl = &al->inline_tpl;
    }

    {
        uint32_t start_ilc = cpu->pipe_ilc;
        uint8_t init_zero = (sl->loop_kind == 1u && start_ilc == 0u) ? 1u : 0u;
        int32_t ii = (int32_t)sl->loop_ii;
        int32_t loading_stages = ((int32_t)tpl->dynlen + ii - 1) / ii;
        int32_t last_loading_boundary = loading_stages * ii - 1;

        if (sl->loop_kind == 1u && !init_zero) {
            start_ilc--;
            cpu->ctrl[C674X_CTRL_ILC] = start_ilc;
            cpu->pipe_ilc = start_ilc;
        }

        al->active = 1u;
        al->kind = sl->loop_kind;
        al->ii = sl->loop_ii;
        al->pred_reg = sl->pred_reg;
        al->pred_inv = sl->pred_inv;
        al->immediate_reload = tpl->immediate_reload;
        al->initially_zero = init_zero;
        al->post_body_started = 0u;
        al->dynlen = tpl->dynlen;
        al->steady_ready = tpl->steady_ready;
        al->ph = 0u;
        al->post_body_pc = tpl->post_body_pc;
        al->fetch_delay = tpl->fetch_delay;
        al->t = 0;
        al->ilc = start_ilc;
        al->post_body_nop_remaining = 0u;
        al->tpl = tpl;
        if (init_zero) {
            al->final_iteration = -1;
            al->drain_end = last_loading_boundary;
            al->first_post_body_cycle = last_loading_boundary + 1;
        } else {
            al->final_iteration = 0x7fffffff;
            al->drain_end = 0x7fffffff;
            al->first_post_body_cycle = 0x7fffffff;
        }
    }
    return 1;
}

static C674X_NOINLINE void step_loop_cycle_slow(struct c674x_cpu *cpu,
                                                uint8_t *e1_reg,
                                                uint32_t *e1_val,
                                                unsigned *e1_n_io)
{
    struct c674x_active_loop *al = &cpu->loop;
    const struct c674x_sploop_tpl *tpl = al->tpl;
    int32_t t = al->t;
    int32_t ii = (int32_t)al->ii;
    int32_t dynlen = (int32_t)al->dynlen;
    const struct c674x_cached_pkt *cached_post = NULL;
    struct c674x_packet post_pkt;
    int has_post_pkt = 0;
    uint8_t post_mask = 0u;
    int32_t s;
    unsigned e1_n = *e1_n_io;
    struct c674x_op batch[32];
    uint8_t batch_n = 0u;

    if (t >= al->first_post_body_cycle) {
        if (!al->post_body_started) {
            al->post_body_started = 1u;
            cpu->pc = al->post_body_pc;
        }
        if (al->post_body_nop_remaining > 0u) {
            al->post_body_nop_remaining--;
        } else {
            if (cpu->cache != NULL) {
                cached_post = cache_lookup_or_compile(cpu, cpu->pc);
                if (cached_post != NULL) {
                    has_post_pkt = 1;
                    post_mask = cached_post->spmask_bits;
                } else if (cpu->status != C674X_OK) {
                    return;
                }
            }
            if (!has_post_pkt) {
                if (!fetch_packet(cpu, cpu->pc, &post_pkt)) return;
                has_post_pkt = 1;
                post_mask = post_pkt.spmask_bits;
            }
        }
    }

    for (s = (int32_t)al->ph; s <= t && s < dynlen; s += ii) {
        int32_t iter = (t - s) / ii;
        const struct c674x_loop_cycle *lc;
        uint8_t i;
        if (iter > al->final_iteration) continue;
        lc = &tpl->cycles[s];
        if (s == t) {
            if (!al->initially_zero) {
                if (al->steady_ready && lc->count > 0u) {
                    for (i = 0u; i < lc->count && batch_n < 32u; ++i) {
                        batch[batch_n++] = lc->compiled[i];
                    }
                } else {
                    for (i = 0u; i < lc->count; ++i) {
                        execute_insn(cpu, &lc->ops[i], NULL, cpu->cycle);
                    }
                }
            } else if (lc->mask != 0u) {
                for (i = 0u; i < lc->count; ++i) {
                    if ((lc->ops[i].unit_bit & lc->mask) != 0u) {
                        execute_insn(cpu, &lc->ops[i], NULL, cpu->cycle);
                    }
                }
            }
        } else {
            for (i = 0u; i < lc->count; ++i) {
                const struct c674x_insn *ci = &lc->ops[i];
                if ((ci->unit_bit & lc->mask) != 0u || (ci->flags & C674X_IF_BNOP) != 0u) continue;
                if (post_mask != 0u && (ci->unit_bit & post_mask) != 0u) continue;
                if (al->steady_ready && batch_n < 32u) {
                    batch[batch_n++] = lc->compiled[i];
                } else {
                    execute_insn(cpu, ci, NULL, cpu->cycle);
                }
            }
        }
        if (cpu->status != C674X_OK) { *e1_n_io = e1_n; return; }
    }
    if (batch_n > 0u) {
        exec_op_list(cpu, batch, batch_n, tpl->loop_cold, e1_reg, e1_val, &e1_n);
        if (cpu->status != C674X_OK) { *e1_n_io = e1_n; return; }
    }

    if (has_post_pkt) {
        cpu->packets_executed++;
        if (cached_post != NULL) {
            if (cached_post->count > 0u) {
                exec_op_list(cpu, &cpu->cache->ops[cached_post->op_start], cached_post->count,
                             cpu->cache->cold_insns, e1_reg, e1_val, &e1_n);
                if (cpu->status != C674X_OK) { *e1_n_io = e1_n; return; }
            }
            cpu->pc = cached_post->next_pc;
            if (cached_post->span > 1u) al->post_body_nop_remaining = (uint32_t)cached_post->span - 1u;
        } else {
            uint8_t i;
            if (e1_n > 0u) {
                unsigned k;
                for (k = 0u; k < e1_n; ++k) schedule_gpr_write(cpu, 1u, e1_reg[k], e1_val[k]);
                e1_n = 0u;
            }
            for (i = 0u; i < post_pkt.count; ++i) {
                if ((post_pkt.insns[i].flags & C674X_IF_SPMASK) == 0u) {
                    execute_insn(cpu, &post_pkt.insns[i], NULL, cpu->cycle);
                    if (cpu->status != C674X_OK) { *e1_n_io = e1_n; return; }
                }
            }
            cpu->pc = post_pkt.next_pc;
            if (post_pkt.span > 1u) al->post_body_nop_remaining = (uint32_t)post_pkt.span - 1u;
        }
    }
    *e1_n_io = e1_n;
}

static inline void finish_loop_cycle_tail(struct c674x_cpu *cpu,
                                          const uint8_t *e1_reg,
                                          const uint32_t *e1_val,
                                          unsigned e1_n)
{
    struct c674x_active_loop *al = &cpu->loop;
    int32_t t = al->t;
    uint8_t next_ph = (uint8_t)(al->ph + 1u);

    if (next_ph == al->ii) {
        next_ph = 0u;
        if (!al->initially_zero && al->final_iteration == 0x7fffffff) {
            int32_t ii = (int32_t)al->ii;
            int32_t dynlen = (int32_t)al->dynlen;
            if (al->kind == 3u) { /* SPLOOPW */
                if (!eval_pred(cpu, al->pred_reg, al->pred_inv, NULL)) {
                    int32_t fi = t / ii;
                    int32_t de = fi * ii + dynlen - 1;
                    al->final_iteration = fi;
                    al->drain_end = (de > t) ? de : t;
                    al->first_post_body_cycle = t + 1 + al->fetch_delay;
                }
            } else if (al->kind == 1u || (al->kind == 2u && t >= 3)) {
                if (al->kind == 2u && t < 3 + ii) {
                    al->ilc = cpu->pipe_ilc;
                }
                if (al->ilc > 0u) {
                    al->ilc--;
                    cpu->ctrl[C674X_CTRL_ILC] = al->ilc;
                    cpu->pipe_ilc = al->ilc;
                } else {
                    int32_t fi = t / ii;
                    int32_t de = fi * ii + dynlen - 1;
                    al->final_iteration = fi;
                    al->drain_end = (de > t) ? de : t;
                    al->first_post_body_cycle = t + 1 + al->fetch_delay;
                }
            }
        }
    }

    if (e1_n > 0u) {
        commit_e1_writes(cpu, e1_reg, e1_val, e1_n);
    }

    al->ph = next_ph;
    al->t = t + 1;
    if (C674X_UNLIKELY(t >= al->drain_end)) {
        if (!al->post_body_started) {
            cpu->pc = al->post_body_pc;
        } else {
            cpu->nop_remaining = al->post_body_nop_remaining;
        }
        al->active = 0u;
    }
}

static inline void step_loop_cycle(struct c674x_cpu *cpu)
{
    struct c674x_active_loop *al = &cpu->loop;
    const struct c674x_sploop_tpl *tpl = al->tpl;
    int32_t t = al->t;
    int32_t dynlen = (int32_t)al->dynlen;
    uint8_t e1_reg[32];
    uint32_t e1_val[32];
    unsigned e1_n = 0u;

    if (C674X_LIKELY(al->steady_ready && t >= dynlen
                     && al->final_iteration == 0x7fffffff
                     && !al->initially_zero && !al->post_body_started)) {
        uint8_t ph = al->ph;
        uint8_t cnt = tpl->steady_count[ph];

        if (cnt > 0u) {
            exec_op_list(cpu, tpl->steady_ops[ph], cnt, tpl->loop_cold, e1_reg, e1_val, &e1_n);
            if (C674X_UNLIKELY(cpu->status != C674X_OK)) return;
        }
    } else {
        step_loop_cycle_slow(cpu, e1_reg, e1_val, &e1_n);
        if (C674X_UNLIKELY(cpu->status != C674X_OK)) return;
    }

    finish_loop_cycle_tail(cpu, e1_reg, e1_val, e1_n);
}

/* ---- Interrupt Acceptance ---- */

static void accept_interrupt(struct c674x_cpu *cpu, unsigned n)
{
    uint32_t gie;
    c674x_drain_pipeline(cpu);
    cpu->ctrl[C674X_CTRL_IFR] &= ~(1u << n);
    cpu->ctrl[C674X_CTRL_ITSR] = cpu->ctrl[C674X_CTRL_TSR];
    gie = cpu->ctrl[C674X_CTRL_CSR] & 1u;
    cpu->ctrl[C674X_CTRL_CSR] = (cpu->ctrl[C674X_CTRL_CSR] & ~3u) | (gie << 1);
    cpu->ctrl[C674X_CTRL_TSR] &= ~1u;
    cpu->ctrl[C674X_CTRL_IRP] = cpu->pc;
    cpu->pc = (cpu->ctrl[C674X_CTRL_ISTP] & 0xfffffc00u) | (n << 5);
    if (cpu->bus.on_irq_accept != NULL) {
        cpu->bus.on_irq_accept(cpu->bus.ctx, n);
    }
}

/* ---- Execute One Packet (Cached Fast Path or Uncached Fallback) ---- */

static C674X_NOINLINE int execute_packet_uncached(struct c674x_cpu *cpu)
{
    struct c674x_packet pkt;
    uint8_t i;

    if (!fetch_packet(cpu, cpu->pc, &pkt)) {
        return cpu->status;
    }
    cpu->packets_executed++;
    for (i = 0u; i < pkt.count; ++i) {
        execute_insn(cpu, &pkt.insns[i], NULL, cpu->cycle);
        if (cpu->status != C674X_OK) return cpu->status;
    }
    if (pkt.idle_idx >= 0) {
        const struct c674x_insn *idle_ci = &pkt.insns[(uint8_t)pkt.idle_idx];
        if (eval_pred(cpu, idle_ci->pred_reg, idle_ci->pred_inv, NULL)) {
            c674x_drain_pipeline(cpu);
            if ((cpu->ctrl[C674X_CTRL_CSR] & 1u) == 0u
                || (cpu->ctrl[C674X_CTRL_IER] & 0xfff0u) == 0u) {
                fault_insn(cpu, C674X_FAULT_IDLE_DEADLOCK, cpu->pc, idle_ci->raw, cpu->pc);
                return cpu->status;
            }
            cpu->pc = pkt.next_pc;
            cpu->in_idle = 1u;
            cpu->status = C674X_IDLE;
            return C674X_IDLE;
        }
    }
    if (pkt.sploop_idx >= 0) {
        const struct c674x_insn *sl = &pkt.insns[(uint8_t)pkt.sploop_idx];
        if (sl->loop_kind == 3u || eval_pred(cpu, sl->pred_reg, sl->pred_inv, NULL)) {
            if (!launch_sploop(cpu, sl, pkt.next_pc)) {
                return cpu->status;
            }
            cpu->pc = pkt.next_pc;
            cpu->cycle++;
            cpu->active_cycles++;
            return C674X_OK;
        }
    }
    cpu->pc = pkt.next_pc;
    if (pkt.span > 1u) {
        cpu->nop_remaining = (uint32_t)pkt.span - 1u;
    }
    cpu->cycle++;
    cpu->active_cycles++;
    return C674X_OK;
}

static C674X_NOINLINE int handle_cached_ctrl(struct c674x_cpu *cpu,
                                             uint8_t has_ctrl,
                                             uint16_t cold_ctrl,
                                             uint32_t next_pc,
                                             uint8_t span,
                                             int ctrl_pred_ok)
{
    if ((has_ctrl & 1u) != 0u) {
        const struct c674x_insn *idle_ci = &cpu->cache->cold_insns[cold_ctrl];
        if (ctrl_pred_ok) {
            c674x_drain_pipeline(cpu);
            if ((cpu->ctrl[C674X_CTRL_CSR] & 1u) == 0u
                || (cpu->ctrl[C674X_CTRL_IER] & 0xfff0u) == 0u) {
                fault_insn(cpu, C674X_FAULT_IDLE_DEADLOCK, cpu->pc, idle_ci->raw, cpu->pc);
                return cpu->status;
            }
            cpu->pc = next_pc;
            cpu->in_idle = 1u;
            cpu->status = C674X_IDLE;
            return C674X_IDLE;
        }
    }
    if ((has_ctrl & 2u) != 0u) {
        struct c674x_insn sl = cpu->cache->cold_insns[cold_ctrl];
        if (sl.loop_kind == 3u || ctrl_pred_ok) {
            if (!launch_sploop(cpu, &sl, next_pc)) {
                return cpu->status;
            }
            cpu->pc = next_pc;
            cpu->cycle++;
            cpu->active_cycles++;
            return C674X_OK;
        }
    }
    cpu->pc = next_pc;
    if (span > 1u) {
        cpu->nop_remaining = (uint32_t)span - 1u;
    }
    cpu->cycle++;
    cpu->active_cycles++;
    return C674X_OK;
}

static inline int check_guard_pc(struct c674x_cpu *cpu)
{
    uint32_t pc = cpu->pc;
    unsigned i;
    if (C674X_LIKELY(cpu->guard_pc_count == 0u || pc < cpu->guard_pc_min || pc > cpu->guard_pc_max)) {
        return 0;
    }
    for (i = 0u; i < cpu->guard_pc_count; ++i) {
        if (cpu->guard_pcs[i] == pc) {
            if (cpu->bus.on_guard_pc != NULL) {
                cpu->bus.on_guard_pc(cpu->bus.ctx, pc);
            } else {
                c674x_set_fault(cpu, C674X_FAULT_FLASH_WRITE, pc);
            }
            return 1;
        }
    }
    return 0;
}

static inline int execute_packet_at_pc(struct c674x_cpu *cpu)
{
    if (C674X_UNLIKELY(!cpu->watch_pc_hit && cpu->watch_pc != 0u && cpu->pc == cpu->watch_pc)) {
        cpu->watch_pc_hit = 1u;
        cpu->watch_pc_cycle = (int64_t)cpu->cycle;
    }
    if (C674X_UNLIKELY(check_guard_pc(cpu))) {
        return cpu->status;
    }

    if (C674X_LIKELY(cpu->cache != NULL)) {
        const struct c674x_cached_pkt *cp = cache_lookup_or_compile(cpu, cpu->pc);
        if (C674X_LIKELY(cp != NULL)) {
            uint8_t e1_reg[16];
            uint32_t e1_val[16];
            unsigned e1_n = 0u;
            const struct c674x_pkt_cache *cache = cpu->cache;
            uint32_t next_pc = cp->next_pc;
            uint8_t span = cp->span;
            uint8_t has_ctrl = cp->has_ctrl;
            uint16_t cold_ctrl = cp->cold_ctrl_idx;

            cpu->packets_executed++;
            if (cp->count > 0u) {
                exec_op_list(cpu, &cache->ops[cp->op_start], cp->count,
                             cache->cold_insns, e1_reg, e1_val, &e1_n);
                if (C674X_UNLIKELY(cpu->status != C674X_OK)) return cpu->status;
            }
            if (C674X_UNLIKELY(has_ctrl != 0u)) {
                const struct c674x_insn *cci = &cpu->cache->cold_insns[cold_ctrl];
                int ctrl_pred_ok = eval_pred(cpu, cci->pred_reg, cci->pred_inv, NULL);
                if (e1_n > 0u) commit_e1_writes(cpu, e1_reg, e1_val, e1_n);
                return handle_cached_ctrl(cpu, has_ctrl, cold_ctrl, next_pc, span, ctrl_pred_ok);
            }
            if (e1_n > 0u) commit_e1_writes(cpu, e1_reg, e1_val, e1_n);

            cpu->pc = next_pc;
            if (span > 1u) {
                cpu->nop_remaining = (uint32_t)span - 1u;
            }
            cpu->cycle++;
            cpu->active_cycles++;
            return C674X_OK;
        }
        if (cpu->status != C674X_OK) return cpu->status;
    }

    return execute_packet_uncached(cpu);
}

static inline void apply_branch_landings(struct c674x_cpu *cpu)
{
    uint8_t k = 0u;
    while (k < cpu->br_count) {
        if (cpu->br_cycle[k] == cpu->cycle) {
            cpu->pc = cpu->br_target[k];
            cpu->nop_remaining = 0u;
            cpu->br_count--;
            cpu->br_cycle[k] = cpu->br_cycle[cpu->br_count];
            cpu->br_target[k] = cpu->br_target[cpu->br_count];
        } else {
            k++;
        }
    }
}

/* ---- Single-Cycle Execution Step ---- */

int c674x_step_cycle(struct c674x_cpu *cpu)
{
    if (C674X_UNLIKELY(cpu->status != C674X_OK && cpu->status != C674X_IDLE)) {
        return cpu->status;
    }

    if (C674X_UNLIKELY(cpu->in_idle)) {
        if ((cpu->ctrl[C674X_CTRL_IFR] & cpu->ctrl[C674X_CTRL_IER] & 0xfff0u) == 0u) {
            cpu->cycle++;
            cpu->idle_cycles++;
            return C674X_IDLE;
        }
        cpu->in_idle = 0u;
        cpu->status = C674X_OK;
    }

    c674x_commit_writebacks(cpu);
    if (C674X_UNLIKELY(cpu->deferred_count != 0u)) {
        run_deferred_evals(cpu);
        if (cpu->status != C674X_OK) return cpu->status;
    }

    if (C674X_UNLIKELY(cpu->br_count != 0u)) {
        apply_branch_landings(cpu);
    }

    if (C674X_UNLIKELY(cpu->loop.active)) {
        step_loop_cycle(cpu);
        if (cpu->status != C674X_OK) return cpu->status;
        cpu->cycle++;
        cpu->active_cycles++;
        return C674X_OK;
    }

    if (cpu->nop_remaining > 0u) {
        cpu->nop_remaining--;
        cpu->cycle++;
        cpu->active_cycles++;
        return C674X_OK;
    }

    if (C674X_UNLIKELY(cpu->br_count == 0u && (cpu->ctrl[C674X_CTRL_CSR] & 1u) != 0u)) {
        uint32_t pending = cpu->ctrl[C674X_CTRL_IFR] & cpu->ctrl[C674X_CTRL_IER] & 0xfff0u;
        if (C674X_UNLIKELY(pending != 0u)) {
            accept_interrupt(cpu, ctz32(pending));
            return cpu->status;
        }
    }

    return execute_packet_at_pc(cpu);
}

/* ---- Batch Execution Loop with Inlined Zero-Call Dispatch & O(1) NOP Skipping ---- */

#if C674X_USE_COMPUTED_GOTO
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#endif

int c674x_run_cycles(struct c674x_cpu *cpu, uint64_t cycle_limit)
{
    uint32_t *const gpr = cpu->gpr;
    struct c674x_pkt_cache *const cache = cpu->cache;
    const uint32_t l2_base = cpu->bus.l2_base;
    const uint32_t l2_size = cpu->bus.l2_size;
    uint8_t e1_reg[32];
    uint32_t e1_val[32];

#if C674X_USE_COMPUTED_GOTO
    static const void *const dispatch[C674X_OP_COUNT] = {
        &&L_OPS_DONE, &&L_SKIP_IF_FALSE,
        &&L_NOP, &&L_COLD32, &&L_COLD16,
        &&L_MV, &&L_MVK, &&L_MVKH,
        &&L_ADD_RR, &&L_ADD_RI, &&L_SUB_RR, &&L_SUB_IR,
        &&L_AND_RR, &&L_AND_RI, &&L_ANDN_RR,
        &&L_OR_RR, &&L_OR_RI, &&L_XOR_RR, &&L_XOR_RI,
        &&L_SHL_RI, &&L_SHL_RR, &&L_SHR_RI, &&L_SHR_RR, &&L_SHRU_RI, &&L_SHRU_RR,
        &&L_EXT_I, &&L_EXTU_I, &&L_SET_I, &&L_CLR_I,
        &&L_CMPEQ_RR, &&L_CMPEQ_RI, &&L_CMPLT_RR, &&L_CMPLT_RI,
        &&L_CMPGT_RR, &&L_CMPGT_RI, &&L_CMPLTU_RR, &&L_CMPLTU_RI,
        &&L_CMPGTU_RR, &&L_CMPGTU_RI,
        &&L_ADD2, &&L_SUB2, &&L_LMBD_I, &&L_LMBD_R,
        &&L_LDW_IMM, &&L_LDH_IMM, &&L_LDHU_IMM, &&L_LDB_IMM, &&L_LDBU_IMM, &&L_LDDW_IMM,
        &&L_STW_IMM, &&L_STH_IMM, &&L_STB_IMM, &&L_STDW_IMM,
        &&L_MPY32, &&L_MPY, &&L_MPYU, &&L_MPYH, &&L_MPYHL, &&L_MPYLH,
        &&L_ADDSP, &&L_SUBSP, &&L_MPYSP, &&L_MPYSP2DP, &&L_SPDP, &&L_DPSP, &&L_INTSP, &&L_INTDP,
        &&L_B_IMM, &&L_B_REG, &&L_CALLP
    };
#endif

    cpu->run_limit = cycle_limit;

    if (C674X_UNLIKELY(cpu->status != C674X_OK && cpu->status != C674X_IDLE)) {
        return cpu->status;
    }

    if (C674X_UNLIKELY(cpu->in_idle)) {
        if ((cpu->ctrl[C674X_CTRL_IFR] & cpu->ctrl[C674X_CTRL_IER] & 0xfff0u) == 0u) {
            return C674X_IDLE;
        }
        cpu->in_idle = 0u;
        cpu->status = C674X_OK;
    }

    while (cpu->cycle < cpu->run_limit) {
        const struct c674x_insn *cold_pool;
        const struct c674x_cached_pkt *cp = NULL;
        int is_loop = 0;
        unsigned e1_n = 0u;
        const struct c674x_op *op;

        if (C674X_UNLIKELY(cpu->aot_run != NULL && cpu->cache != NULL)) {
            int can_aot = 1;
            if (cpu->loop.active != 0u) {
                can_aot = (cpu->loop.steady_ready != 0u
                           && cpu->loop.final_iteration == 0x7fffffff
                           && cpu->loop.initially_zero == 0u
                           && cpu->loop.post_body_started == 0u
                           && cpu->br_count == 0u);
            } else if (cpu->ctrl[C674X_CTRL_AMR] != 0u
                       || ((cpu->ctrl[C674X_CTRL_FADCR] | cpu->ctrl[C674X_CTRL_FMCR]) & 0x06000600u) != 0u
                       || cpu->deferred_count != 0u
                       || cpu->wb_slow_mask != 0u
                       || cpu->br_count != 0u) {
                can_aot = 0;
            } else if (cpu->nop_remaining == 0u && cpu->aot_pkt_hw_mask != NULL) {
                uint32_t off = cpu->pc - cpu->bus.l2_base;
                if (off >= cpu->bus.l2_size || (off & 1u) != 0u) {
                    can_aot = 0;
                } else {
                    uint32_t hw = off >> 1;
                    can_aot = ((cpu->aot_pkt_hw_mask[hw >> 6] & (1ULL << (hw & 63u))) != 0ULL);
                }
            }
            if (can_aot) {
                int aot_rc = cpu->aot_run(cpu, cpu->run_limit);
                if (C674X_LIKELY(aot_rc != -1)) {
                    return aot_rc;
                }
                if (C674X_UNLIKELY(cpu->cycle >= cpu->run_limit)) {
                    return cpu->status;
                }
            }
        }

        /* 1. Commit scheduled register writebacks & deferred DP evaluations */
        commit_wb_fast(cpu);
        if (C674X_UNLIKELY(cpu->deferred_count != 0u)) {
            run_deferred_evals(cpu);
            if (cpu->status != C674X_OK) return cpu->status;
        }

        /* 2. Apply any branch landing on this cycle */
        if (C674X_UNLIKELY(cpu->br_count != 0u)) {
            apply_branch_landings(cpu);
        }

        /* 3. Active SPLOOP execution path */
        if (C674X_UNLIKELY(cpu->loop.active)) {
            struct c674x_active_loop *al = &cpu->loop;
            if (C674X_LIKELY(al->steady_ready && al->t >= (int32_t)al->dynlen
                             && al->final_iteration == 0x7fffffff
                             && !al->initially_zero && !al->post_body_started)) {
                const struct c674x_sploop_tpl *tpl = al->tpl;
                uint8_t ph = al->ph;
                if (tpl->steady_count[ph] == 0u) {
                    finish_loop_cycle_tail(cpu, e1_reg, e1_val, 0u);
                    cpu->cycle++;
                    cpu->active_cycles++;
                    continue;
                }
                op = tpl->steady_ops[ph];
                cold_pool = tpl->loop_cold;
                is_loop = 1;
                goto L_RUN_OPS;
            }
            step_loop_cycle_slow(cpu, e1_reg, e1_val, &e1_n);
            if (C674X_UNLIKELY(cpu->status != C674X_OK)) return cpu->status;
            finish_loop_cycle_tail(cpu, e1_reg, e1_val, e1_n);
            cpu->cycle++;
            cpu->active_cycles++;
            continue;
        }

        /* 4. Multi-cycle NOP / CALLP / BNOP / PROT stall with O(1) cycle skip */
        if (cpu->nop_remaining > 0u) {
            uint64_t skip = (uint64_t)cpu->nop_remaining;
            uint64_t rem = cpu->run_limit - cpu->cycle;
            if (skip > rem) skip = rem;

            if (skip > 1u && cpu->wb_mask != 0u) {
                uint32_t rot = (uint32_t)(cpu->cycle & 15u);
                uint32_t m = ((uint32_t)cpu->wb_mask >> rot)
                           | (((uint32_t)cpu->wb_mask << (16u - rot)) & 0xffffu);
                if (m != 0u) {
                    uint64_t dist = (uint64_t)ctz32(m);
                    if (dist < skip) skip = dist;
                }
            }
            if (skip > 1u && cpu->br_count != 0u) {
                uint8_t k;
                for (k = 0u; k < cpu->br_count; ++k) {
                    if (cpu->br_cycle[k] > cpu->cycle) {
                        uint64_t dist = cpu->br_cycle[k] - cpu->cycle;
                        if (dist < skip) skip = dist;
                    } else {
                        skip = 1u;
                    }
                }
            }
            if (skip > 1u && cpu->deferred_count != 0u) {
                skip = 1u;
            }

            cpu->nop_remaining -= (uint32_t)skip;
            cpu->cycle += skip;
            cpu->active_cycles += skip;
            continue;
        }

        /* 5. Optional breakpoint stop */
        if (C674X_UNLIKELY(cpu->stop_on_breakpoint && cpu->pc == cpu->breakpoint_pc)) {
            return C674X_OK;
        }

        /* 6. Interrupt acceptance at execute-packet boundary */
        if (cpu->br_count == 0u && (cpu->ctrl[C674X_CTRL_CSR] & 1u) != 0u) {
            uint32_t pending = cpu->ctrl[C674X_CTRL_IFR] & cpu->ctrl[C674X_CTRL_IER] & 0xfff0u;
            if (C674X_UNLIKELY(pending != 0u)) {
                accept_interrupt(cpu, ctz32(pending));
                continue;
            }
        }

        /* 7. Watchpoint, guarded-PC check & inline cached packet fetch */
        if (C674X_UNLIKELY(!cpu->watch_pc_hit && cpu->watch_pc != 0u && cpu->pc == cpu->watch_pc)) {
            cpu->watch_pc_hit = 1u;
            cpu->watch_pc_cycle = (int64_t)cpu->cycle;
        }
        if (C674X_UNLIKELY(check_guard_pc(cpu))) {
            return cpu->status;
        }

        if (C674X_LIKELY(cache != NULL)) {
            uint32_t off = cpu->pc - l2_base;
            if (C674X_LIKELY(off < l2_size && (off & 1u) == 0u)) {
                uint16_t slot = cache->pkt_idx[off >> 1];
                cp = C674X_LIKELY(slot != 0xffffu) ? &cache->pkts[slot] : cache_compile_miss(cpu, cpu->pc);
            } else {
                cp = cache_compile_miss(cpu, cpu->pc);
            }
            if (C674X_LIKELY(cp != NULL)) {
                cpu->packets_executed++;
                if (cp->count == 0u) goto L_PKT_FINISH;
                op = &cache->ops[cp->op_start];
                cold_pool = cache->cold_insns;
                goto L_RUN_OPS;
            }
            if (cpu->status != C674X_OK) return cpu->status;
        }

        {
            int st = execute_packet_uncached(cpu);
            if (C674X_UNLIKELY(st != C674X_OK)) return st;
            continue;
        }

L_RUN_OPS:
#if C674X_USE_COMPUTED_GOTO
#define RUN_CASE(name) L_##name:
#define RUN_NEXT() do { ++op; goto *dispatch[op->op]; } while (0)
#define RUN_PUSH_E1(reg, val) do { e1_reg[e1_n] = (reg); e1_val[e1_n] = (val); e1_n++; } while (0)
#define RUN_FAULT_RET return cpu->status

        goto *dispatch[op->op];
L_SKIP_IF_FALSE:
        op += (((gpr[op->pred_reg] != 0u) ^ op->pred_inv) == 0u) ? 2 : 1;
        goto *dispatch[op->op];
        C674X_OP_DISPATCH_CASES(RUN_CASE, RUN_NEXT, RUN_PUSH_E1, RUN_FAULT_RET)
L_OPS_DONE:
#else
#define RUN_CASE(name) case C674X_OP_##name:
#define RUN_NEXT() break
#define RUN_PUSH_E1(reg, val) do { e1_reg[e1_n] = (reg); e1_val[e1_n] = (val); e1_n++; } while (0)
#define RUN_FAULT_RET return cpu->status

        for (;; ++op) {
            switch (op->op) {
            case C674X_OP_END: goto L_SW_DONE;
            case C674X_OP_SKIP_IF_FALSE:
                if (((gpr[op->pred_reg] != 0u) ^ op->pred_inv) == 0u) ++op;
                break;
            C674X_OP_DISPATCH_CASES(RUN_CASE, RUN_NEXT, RUN_PUSH_E1, RUN_FAULT_RET)
            default: break;
            }
        }
L_SW_DONE:
#endif
#undef RUN_CASE
#undef RUN_NEXT
#undef RUN_PUSH_E1
#undef RUN_FAULT_RET

        if (is_loop) {
            finish_loop_cycle_tail(cpu, e1_reg, e1_val, e1_n);
            cpu->cycle++;
            cpu->active_cycles++;
            continue;
        }

L_PKT_FINISH:
        if (C674X_UNLIKELY(cp->has_ctrl != 0u)) {
            const struct c674x_insn *cci = &cpu->cache->cold_insns[cp->cold_ctrl_idx];
            int ctrl_pred_ok = eval_pred(cpu, cci->pred_reg, cci->pred_inv, NULL);
            if (e1_n > 0u) commit_e1_writes(cpu, e1_reg, e1_val, e1_n);
            {
                int st = handle_cached_ctrl(cpu, cp->has_ctrl, cp->cold_ctrl_idx, cp->next_pc, cp->span, ctrl_pred_ok);
                if (C674X_UNLIKELY(st != C674X_OK)) return st;
                continue;
            }
        }
        if (e1_n > 0u) commit_e1_writes(cpu, e1_reg, e1_val, e1_n);
        cpu->pc = cp->next_pc;
        if (cp->span > 1u) {
            cpu->nop_remaining = (uint32_t)cp->span - 1u;
        }
        cpu->cycle++;
        cpu->active_cycles++;
    }

    return cpu->status;
}

#if C674X_USE_COMPUTED_GOTO
#pragma GCC diagnostic pop
#endif

/* ---- Speculative Decode & Runtime Helpers for Tier 3 Static AOT ---- */

int c674x_decode_packet_ops(struct c674x_cpu *cpu, uint32_t pc, struct c674x_decoded_pkt *out)
{
    uint8_t saved_status = cpu->status;
    uint32_t saved_fpc = cpu->fault_pc;
    uint32_t saved_fop = cpu->fault_opcode;
    uint32_t saved_faddr = cpu->fault_addr;
    struct c674x_packet pkt;
    uint32_t cold_cnt = 0u;
    uint8_t i;
    int ok = 1;

    if (!fetch_packet(cpu, pc, &pkt)) {
        ok = 0;
    } else {
        out->pc = pc;
        out->next_pc = pkt.next_pc;
        out->op_count = 0u;
        out->span = pkt.span;
        out->spmask_bits = pkt.spmask_bits;
        out->has_ctrl = (uint8_t)(((pkt.idle_idx >= 0) ? 1u : 0u) | ((pkt.sploop_idx >= 0) ? 2u : 0u));
        out->raw_count = pkt.count;
        for (i = 0u; i < pkt.count; ++i) {
            const struct c674x_insn *ci = &pkt.insns[i];
            struct c674x_op tmp;
            out->insn_addrs[i] = ci->addr;
            if (!compile_op(ci, &tmp, out->cold_insns, &cold_cnt, 10u)) {
                ok = 0;
                break;
            }
            if (tmp.op != C674X_OP_NOP) {
                if (out->op_count >= 16u) {
                    ok = 0;
                    break;
                }
                out->ops[out->op_count++] = tmp;
            }
        }
        out->cold_count = (uint8_t)cold_cnt;
        if (pkt.sploop_idx >= 0) {
            out->ctrl_insn = pkt.insns[(uint8_t)pkt.sploop_idx];
        } else if (pkt.idle_idx >= 0) {
            out->ctrl_insn = pkt.insns[(uint8_t)pkt.idle_idx];
        }
    }

    cpu->status = saved_status;
    cpu->fault_pc = saved_fpc;
    cpu->fault_opcode = saved_fop;
    cpu->fault_addr = saved_faddr;
    return ok;
}

int c674x_decode_sploop_tpl(struct c674x_cpu *cpu,
                            const struct c674x_insn *sl,
                            uint32_t body_start_pc,
                            struct c674x_sploop_tpl *tpl)
{
    uint8_t saved_status = cpu->status;
    uint32_t saved_fpc = cpu->fault_pc;
    uint32_t saved_fop = cpu->fault_opcode;
    uint32_t saved_faddr = cpu->fault_addr;
    struct c674x_pkt_cache *saved_cache = cpu->cache;
    int ok;

    /* Avoid mutating live packet cache during static AOT discovery */
    cpu->cache = NULL;
    ok = compile_sploop_tpl(cpu, sl, body_start_pc, tpl);
    cpu->cache = saved_cache;

    cpu->status = saved_status;
    cpu->fault_pc = saved_fpc;
    cpu->fault_opcode = saved_fop;
    cpu->fault_addr = saved_faddr;
    return ok;
}

void c674x_rt_exec_cold32(struct c674x_cpu *cpu, const struct c674x_insn *ci)
{
    execute_insn(cpu, ci, NULL, cpu->cycle);
}

void c674x_rt_exec_cold16(struct c674x_cpu *cpu, const struct c674x_insn *ci)
{
    exec_insn16(cpu, ci);
}

int c674x_rt_handle_ctrl(struct c674x_cpu *cpu,
                         uint8_t has_ctrl,
                         const struct c674x_insn *ctrl_ci,
                         uint32_t next_pc,
                         uint8_t span)
{
    if ((has_ctrl & 1u) != 0u) {
        if (eval_pred(cpu, ctrl_ci->pred_reg, ctrl_ci->pred_inv, NULL)) {
            c674x_drain_pipeline(cpu);
            if ((cpu->ctrl[C674X_CTRL_CSR] & 1u) == 0u
                || (cpu->ctrl[C674X_CTRL_IER] & 0xfff0u) == 0u) {
                fault_insn(cpu, C674X_FAULT_IDLE_DEADLOCK, cpu->pc, ctrl_ci->raw, cpu->pc);
                return cpu->status;
            }
            cpu->pc = next_pc;
            cpu->in_idle = 1u;
            cpu->status = C674X_IDLE;
            return C674X_IDLE;
        }
    }
    if ((has_ctrl & 2u) != 0u) {
        struct c674x_insn sl = *ctrl_ci;
        if (sl.loop_kind == 3u || eval_pred(cpu, sl.pred_reg, sl.pred_inv, NULL)) {
            if (!launch_sploop(cpu, &sl, next_pc)) {
                return cpu->status;
            }
            cpu->pc = next_pc;
            cpu->cycle++;
            cpu->active_cycles++;
            return C674X_OK;
        }
    }
    cpu->pc = next_pc;
    if (span > 1u) {
        cpu->nop_remaining = (uint32_t)span - 1u;
    }
    cpu->cycle++;
    cpu->active_cycles++;
    return C674X_OK;
}

void c674x_rt_accept_irq(struct c674x_cpu *cpu, unsigned irq_num)
{
    accept_interrupt(cpu, irq_num);
}

void c674x_rt_fp_slow_sp(struct c674x_cpu *cpu,
                         uint8_t op_kind,
                         uint32_t a,
                         uint32_t b,
                         uint8_t dst,
                         uint8_t aux)
{
    uint32_t fl = 0u;
    if (op_kind == C674X_OP_ADDSP || op_kind == C674X_OP_SUBSP) {
        uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + aux)) & 3u;
        uint32_t r = fp_addsub_sp(a, b, rm, (op_kind == C674X_OP_SUBSP) ? 1 : 0, 0, &fl);
        schedule_gpr_write(cpu, 4u, dst, r);
        schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << aux);
    } else if (op_kind == C674X_OP_MPYSP) {
        uint32_t rm = (cpu->ctrl[C674X_CTRL_FMCR] >> (9u + aux)) & 3u;
        uint32_t r = fp_mpysp(a, b, rm, &fl);
        schedule_gpr_write(cpu, 4u, dst, r);
        schedule_or_ctrl(cpu, 4u, C674X_CTRL_FMCR, fl << aux);
    } else if (op_kind == C674X_OP_MPYSP2DP) {
        uint64_t r = fp_mpysp2dp(a, b, &fl);
        schedule_gpr_write(cpu, 4u, dst, (uint32_t)r);
        schedule_gpr_write(cpu, 5u, (uint8_t)(dst + 1u), (uint32_t)(r >> 32));
        schedule_or_ctrl(cpu, 4u, C674X_CTRL_FMCR, fl << aux);
    } else if (op_kind == C674X_OP_SPDP) {
        uint32_t exp = (b >> 23) & 0xffu, frac = b & 0x7fffffu;
        uint32_t sign = b & 0x80000000u;
        uint64_t r;
        if (exp == 255u) {
            if (frac != 0u) {
                r = 0x7fffffffffffffffULL;
                fl = ((frac & 0x400000u) != 0u) ? 2u : 0x12u;
            } else {
                r = ((uint64_t)sign << 32) | 0x7ff0000000000000ULL;
                fl = 0x20u;
            }
        } else {
            r = (uint64_t)sign << 32;
            fl = 0x88u;
        }
        schedule_write_pair(cpu, 1u, 2u, dst, r);
        schedule_or_ctrl(cpu, 1u, C674X_CTRL_FAUCR, fl << aux);
    } else if (op_kind == C674X_OP_INTSP) {
        uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + aux)) & 3u;
        uint32_t r = fp_round_dp_to_sp((double)(int32_t)b, rm, &fl);
        schedule_gpr_write(cpu, 4u, dst, r);
        schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << aux);
    }
}

void c674x_rt_fp_slow_dpsp(struct c674x_cpu *cpu, uint64_t raw, uint8_t dst, uint8_t aux)
{
    uint32_t exp = (uint32_t)((raw >> 52) & 0x7ffu);
    uint64_t frac = raw & 0x000fffffffffffffULL;
    uint32_t rm = (cpu->ctrl[C674X_CTRL_FADCR] >> (9u + aux)) & 3u;
    uint32_t sign_sp = (uint32_t)(raw >> 32) & 0x80000000u;
    uint32_t fl = 0u, r;
    if (exp == 2047u) {
        if (frac != 0u) {
            r = 0x7fffffffu;
            fl = ((frac & 0x0008000000000000ULL) != 0u) ? 2u : 0x12u;
        } else {
            r = sign_sp | 0x7f800000u;
            fl = 0x20u;
        }
    } else if (exp == 0u && frac != 0u) {
        r = sign_sp;
        fl = 0x88u;
    } else {
        r = fp_round_dp_to_sp(u64_to_f64(raw), rm, &fl);
    }
    schedule_gpr_write(cpu, 4u, dst, r);
    schedule_or_ctrl(cpu, 4u, C674X_CTRL_FADCR, fl << aux);
}

void c674x_rt_check_l2_write(struct c674x_cpu *cpu, uint32_t off, uint32_t size)
{
    cache_check_l2_write(cpu, off, size);
}
