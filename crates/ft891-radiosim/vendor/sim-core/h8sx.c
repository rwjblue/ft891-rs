/* Clean-room MIT C99 H8SX/1653 CPU core implementation.
 *
 * Implements the Renesas H8/300H base ISA plus the H8SX extensions used by
 * FT-891 MAIN 01-10, PANEL 01-01, and H8SX GCC / assembly patches.
 * Zero OS/libc runtime dependencies (freestanding C99).
 */
#include "h8sx.h"

#define ADDR_MASK 0x00ffffffu

/* --- Bus access --- */

static inline int fast_ram_unwatched(const struct h8sx_bus *bus, uint32_t addr, uint32_t width)
{
    return bus->fast_ram_watch_lo >= bus->fast_ram_watch_hi
        || addr + width <= bus->fast_ram_watch_lo
        || addr >= bus->fast_ram_watch_hi;
}

static inline uint8_t raw_read8(struct h8sx_cpu *c, uint32_t addr)
{
    addr &= ADDR_MASK;
    if (c->bus.fast_flash != NULL && addr < c->bus.fast_flash_size) {
        return c->bus.fast_flash[addr];
    }
    if (c->bus.fast_ram != NULL
        && addr >= c->bus.fast_ram_base
        && (addr - c->bus.fast_ram_base) < c->bus.fast_ram_size) {
        return c->bus.fast_ram[addr - c->bus.fast_ram_base];
    }
    return c->bus.read8(c->bus.ctx, addr);
}

static inline void raw_write8(struct h8sx_cpu *c, uint32_t addr, uint8_t val)
{
    addr &= ADDR_MASK;
    if (c->bus.fast_ram != NULL
        && addr >= c->bus.fast_ram_base
        && (addr - c->bus.fast_ram_base) < c->bus.fast_ram_size
        && fast_ram_unwatched(&c->bus, addr, 1u)) {
        c->bus.fast_ram[addr - c->bus.fast_ram_base] = val;
        return;
    }
    c->bus.write8(c->bus.ctx, addr, val);
}

static inline uint16_t raw_read16(struct h8sx_cpu *c, uint32_t addr)
{
    addr &= ADDR_MASK;
    if (c->bus.fast_flash != NULL
        && c->bus.fast_flash_size >= 2u
        && addr <= c->bus.fast_flash_size - 2u) {
        const uint8_t *p = c->bus.fast_flash + addr;
        return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
    }
    if (c->bus.fast_ram != NULL
        && addr >= c->bus.fast_ram_base
        && c->bus.fast_ram_size >= 2u
        && (addr - c->bus.fast_ram_base) <= c->bus.fast_ram_size - 2u) {
        const uint8_t *p = c->bus.fast_ram + (addr - c->bus.fast_ram_base);
        return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
    }
    if (c->bus.read16) {
        return c->bus.read16(c->bus.ctx, addr);
    }
    {
        uint16_t hi = raw_read8(c, addr);
        uint16_t lo = raw_read8(c, addr + 1u);
        return (uint16_t)((hi << 8) | lo);
    }
}

static inline void raw_write16(struct h8sx_cpu *c, uint32_t addr, uint16_t val)
{
    addr &= ADDR_MASK;
    if (c->bus.fast_ram != NULL
        && addr >= c->bus.fast_ram_base
        && c->bus.fast_ram_size >= 2u
        && (addr - c->bus.fast_ram_base) <= c->bus.fast_ram_size - 2u
        && fast_ram_unwatched(&c->bus, addr, 2u)) {
        uint8_t *p = c->bus.fast_ram + (addr - c->bus.fast_ram_base);
        p[0] = (uint8_t)(val >> 8);
        p[1] = (uint8_t)(val & 0xffu);
        return;
    }
    if (c->bus.write16) {
        c->bus.write16(c->bus.ctx, addr, val);
        return;
    }
    raw_write8(c, addr, (uint8_t)(val >> 8));
    raw_write8(c, addr + 1u, (uint8_t)(val & 0xffu));
}

static inline uint32_t raw_read32(struct h8sx_cpu *c, uint32_t addr)
{
    addr &= ADDR_MASK;
    if (c->bus.fast_flash != NULL
        && c->bus.fast_flash_size >= 4u
        && addr <= c->bus.fast_flash_size - 4u) {
        const uint8_t *p = c->bus.fast_flash + addr;
        return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16)
             | ((uint32_t)p[2] << 8) | p[3];
    }
    if (c->bus.fast_ram != NULL
        && addr >= c->bus.fast_ram_base
        && c->bus.fast_ram_size >= 4u
        && (addr - c->bus.fast_ram_base) <= c->bus.fast_ram_size - 4u) {
        const uint8_t *p = c->bus.fast_ram + (addr - c->bus.fast_ram_base);
        return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16)
             | ((uint32_t)p[2] << 8) | p[3];
    }
    {
        uint32_t hi = raw_read16(c, addr);
        uint32_t lo = raw_read16(c, addr + 2u);
        return (hi << 16) | lo;
    }
}

static inline void raw_write32(struct h8sx_cpu *c, uint32_t addr, uint32_t val)
{
    addr &= ADDR_MASK;
    if (c->bus.fast_ram != NULL
        && addr >= c->bus.fast_ram_base
        && c->bus.fast_ram_size >= 4u
        && (addr - c->bus.fast_ram_base) <= c->bus.fast_ram_size - 4u
        && fast_ram_unwatched(&c->bus, addr, 4u)) {
        uint8_t *p = c->bus.fast_ram + (addr - c->bus.fast_ram_base);
        p[0] = (uint8_t)(val >> 24);
        p[1] = (uint8_t)(val >> 16);
        p[2] = (uint8_t)(val >> 8);
        p[3] = (uint8_t)(val & 0xffu);
        return;
    }
    raw_write16(c, addr, (uint16_t)(val >> 16));
    raw_write16(c, addr + 2u, (uint16_t)(val & 0xffffu));
}

uint8_t h8sx_read8(struct h8sx_cpu *c, uint32_t addr)
{
    return raw_read8(c, addr);
}

void h8sx_write8(struct h8sx_cpu *c, uint32_t addr, uint8_t val)
{
    raw_write8(c, addr, val);
}

uint16_t h8sx_read16(struct h8sx_cpu *c, uint32_t addr)
{
    return raw_read16(c, addr);
}

void h8sx_write16(struct h8sx_cpu *c, uint32_t addr, uint16_t val)
{
    raw_write16(c, addr, val);
}

uint32_t h8sx_read32(struct h8sx_cpu *c, uint32_t addr)
{
    return raw_read32(c, addr);
}

void h8sx_write32(struct h8sx_cpu *c, uint32_t addr, uint32_t val)
{
    raw_write32(c, addr, val);
}

#if !defined(__wasm__)

/* --- Opt-in execution observer --- */

static inline int obs_addr_in_range(uint32_t addr, uint32_t lo, uint32_t hi)
{
    return addr >= lo && addr < hi;
}

static void obs_emit(struct h8sx_observer *obs, struct h8sx_obs_event *ev)
{
    ev->board = obs->board;
    ev->seq = obs->total_matched;
    obs->total_matched++;
    if (obs->emitted >= obs->max_events) {
        obs->dropped++;
        return;
    }
    if (obs->capacity == 0u || obs->events == NULL) {
        if (obs->on_flush != NULL) {
            obs->emitted++;
            obs->on_flush(obs->on_flush_ctx, ev, 1u);
        } else {
            obs->dropped++;
        }
        return;
    }
    if (obs->count >= obs->capacity) {
        if (obs->on_flush != NULL) {
            obs->on_flush(obs->on_flush_ctx, obs->events, obs->count);
            obs->count = 0u;
        } else {
            obs->dropped++;
            return;
        }
    }
    obs->events[obs->count++] = *ev;
    obs->emitted++;
}

static uint32_t obs_kind_flag(uint8_t kind)
{
    switch (kind) {
    case H8SX_OBS_DATA_READ:   return H8SX_OBS_WATCH_READ;
    case H8SX_OBS_DATA_WRITE:  return H8SX_OBS_WATCH_WRITE;
    case H8SX_OBS_VECTOR_READ: return H8SX_OBS_WATCH_VECTOR;
    case H8SX_OBS_EXC_READ:    return H8SX_OBS_WATCH_EXC;
    case H8SX_OBS_EXC_WRITE:   return H8SX_OBS_WATCH_EXC;
    default:                   return 0u;
    }
}

static int obs_match_mem(const struct h8sx_observer *obs,
                         uint32_t kind_flag,
                         uint32_t pc,
                         uint32_t addr,
                         uint8_t width)
{
    size_t i;
    for (i = 0u; i < obs->rule_count; ++i) {
        const struct h8sx_obs_rule *r = &obs->rules[i];
        if ((r->flags & kind_flag) == 0u) {
            continue;
        }
        if ((r->flags & H8SX_OBS_WATCH_ORIGIN) != 0u) {
            if (obs_addr_in_range(pc, r->lo, r->hi)) {
                return 1;
            }
        }
        if ((r->flags & H8SX_OBS_WATCH_DEST) != 0u) {
            uint8_t b;
            for (b = 0u; b < width; ++b) {
                uint32_t byte_addr = (addr + (uint32_t)b) & ADDR_MASK;
                if (obs_addr_in_range(byte_addr, r->lo, r->hi)) {
                    return 1;
                }
            }
        }
    }
    return 0;
}

static void obs_mem(struct h8sx_cpu *c,
                    uint8_t kind,
                    uint32_t addr,
                    uint8_t width,
                    uint32_t value)
{
    struct h8sx_observer *obs = c->observer;
    uint32_t kind_flag = obs_kind_flag(kind);
    struct h8sx_obs_event ev;
    unsigned i;

    if (obs == NULL || (obs->active_mask & kind_flag) == 0u) {
        return;
    }
    addr &= ADDR_MASK;
    if (!obs_match_mem(obs, kind_flag, c->exec_pc, addr, width)) {
        return;
    }
    ev.seq = 0u;
    ev.insn = c->insns;
    ev.fg_insn = c->fg_insns;
    ev.pc = c->exec_pc;
    ev.addr = addr;
    ev.value = value;
    for (i = 0u; i < 7u; ++i) {
        ev.er[i] = 0u;
    }
    ev.er[7] = c->er[7];
    ev.board = obs->board;
    ev.kind = kind;
    ev.width = width;
    ev.ccr = 0u;
    ev.exr = 0u;
    ev.flags = c->in_delay_slot ? H8SX_OBS_FLAG_DELAY_SLOT : 0u;
    ev.irq_depth = c->irq_depth;
    ev.aux = 0u;
    obs_emit(obs, &ev);
}

static int obs_match_edge(const struct h8sx_observer *obs,
                          uint32_t from_pc,
                          uint32_t to_pc,
                          int boundary_only)
{
    size_t i;
    if ((obs->active_mask & H8SX_OBS_WATCH_CONTROL_ALL) != 0u) {
        return 1;
    }
    for (i = 0u; i < obs->rule_count; ++i) {
        const struct h8sx_obs_rule *r = &obs->rules[i];
        int in_from, in_to;
        if ((r->flags & H8SX_OBS_WATCH_CONTROL) == 0u) {
            continue;
        }
        in_from = obs_addr_in_range(from_pc, r->lo, r->hi);
        in_to = obs_addr_in_range(to_pc, r->lo, r->hi);
        if (boundary_only) {
            if (in_from != in_to) {
                return 1;
            }
        } else {
            if (in_from || in_to) {
                return 1;
            }
        }
    }
    return 0;
}

static void obs_edge(struct h8sx_cpu *c,
                     uint8_t kind,
                     uint32_t from_pc,
                     uint32_t to_pc,
                     uint32_t value,
                     uint16_t aux,
                     int boundary_only)
{
    struct h8sx_observer *obs = c->observer;
    struct h8sx_obs_event ev;
    unsigned i;

    if (obs == NULL
        || (obs->active_mask & (H8SX_OBS_WATCH_CONTROL | H8SX_OBS_WATCH_CONTROL_ALL)) == 0u) {
        return;
    }
    from_pc &= ADDR_MASK;
    to_pc &= ADDR_MASK;
    if (!obs_match_edge(obs, from_pc, to_pc, boundary_only)) {
        return;
    }
    ev.seq = 0u;
    ev.insn = c->insns;
    ev.fg_insn = c->fg_insns;
    ev.pc = from_pc;
    ev.addr = to_pc;
    ev.value = value;
    for (i = 0u; i < 8u; ++i) {
        ev.er[i] = c->er[i];
    }
    ev.board = obs->board;
    ev.kind = kind;
    ev.width = 0u;
    ev.ccr = c->ccr;
    ev.exr = c->exr;
    ev.flags = (uint8_t)(H8SX_OBS_FLAG_HAS_REGS
                         | (c->in_delay_slot ? H8SX_OBS_FLAG_DELAY_SLOT : 0u));
    ev.irq_depth = c->irq_depth;
    ev.aux = aux;
    obs_emit(obs, &ev);
}

void h8sx_obs_init(struct h8sx_observer *obs,
                   uint8_t board,
                   const struct h8sx_obs_rule *rules,
                   size_t rule_count,
                   struct h8sx_obs_event *events,
                   size_t capacity,
                   uint64_t max_events)
{
    size_t i;
    uint32_t mask = 0u;
    if (obs == NULL) {
        return;
    }
    obs->board = board;
    obs->rules = rules;
    obs->rule_count = rule_count;
    obs->events = events;
    obs->capacity = capacity;
    obs->count = 0u;
    obs->max_events = max_events;
    obs->emitted = 0u;
    obs->total_matched = 0u;
    obs->dropped = 0u;
    obs->on_flush = NULL;
    obs->on_flush_ctx = NULL;
    for (i = 0u; i < rule_count; ++i) {
        mask |= rules[i].flags;
    }
    obs->active_mask = mask;
}

void h8sx_obs_flush(struct h8sx_observer *obs)
{
    if (obs == NULL) {
        return;
    }
    if (obs->on_flush != NULL && obs->count > 0u) {
        obs->on_flush(obs->on_flush_ctx, obs->events, obs->count);
        obs->count = 0u;
    }
}

void h8sx_set_observer(struct h8sx_cpu *c, struct h8sx_observer *obs)
{
    if (c != NULL) {
        c->observer = obs;
    }
}

void h8sx_obs_record_syscall(struct h8sx_cpu *c,
                             uint32_t from_pc,
                             uint32_t to_pc,
                             uint32_t fd)
{
    if (c != NULL && c->observer != NULL) {
        obs_edge(c, H8SX_OBS_EDGE_SYSCALL, from_pc, to_pc, 0u, (uint16_t)(fd & 0xffffu), 0);
    }
}

static inline uint8_t obs_read8(struct h8sx_cpu *c, uint32_t addr)
{
    uint8_t v = raw_read8(c, addr);
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_READ) != 0u) {
        obs_mem(c, H8SX_OBS_DATA_READ, addr, 1u, (uint32_t)v);
    }
    return v;
}

static inline void obs_write8(struct h8sx_cpu *c, uint32_t addr, uint8_t val)
{
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_WRITE) != 0u) {
        obs_mem(c, H8SX_OBS_DATA_WRITE, addr, 1u, (uint32_t)val);
    }
    raw_write8(c, addr, val);
}

static inline uint16_t obs_read16(struct h8sx_cpu *c, uint32_t addr)
{
    uint16_t v = raw_read16(c, addr);
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_READ) != 0u) {
        obs_mem(c, H8SX_OBS_DATA_READ, addr, 2u, (uint32_t)v);
    }
    return v;
}

static inline void obs_write16(struct h8sx_cpu *c, uint32_t addr, uint16_t val)
{
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_WRITE) != 0u) {
        obs_mem(c, H8SX_OBS_DATA_WRITE, addr, 2u, (uint32_t)val);
    }
    raw_write16(c, addr, val);
}

static inline uint32_t obs_read32(struct h8sx_cpu *c, uint32_t addr)
{
    uint32_t v = raw_read32(c, addr);
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_READ) != 0u) {
        obs_mem(c, H8SX_OBS_DATA_READ, addr, 4u, v);
    }
    return v;
}

static inline void obs_write32(struct h8sx_cpu *c, uint32_t addr, uint32_t val)
{
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_WRITE) != 0u) {
        obs_mem(c, H8SX_OBS_DATA_WRITE, addr, 4u, val);
    }
    raw_write32(c, addr, val);
}

static inline uint32_t vec_read32(struct h8sx_cpu *c, uint32_t addr)
{
    uint32_t v = raw_read32(c, addr);
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_VECTOR) != 0u) {
        obs_mem(c, H8SX_OBS_VECTOR_READ, addr, 4u, v);
    }
    return v;
}

static inline void exc_push16(struct h8sx_cpu *c, uint16_t v)
{
    c->er[7] -= 2u;
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_EXC) != 0u) {
        obs_mem(c, H8SX_OBS_EXC_WRITE, c->er[7], 2u, (uint32_t)v);
    }
    raw_write16(c, c->er[7], v);
}

static inline uint16_t exc_pop16(struct h8sx_cpu *c)
{
    uint32_t sp = c->er[7];
    uint16_t v = raw_read16(c, sp);
    c->er[7] += 2u;
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_EXC) != 0u) {
        obs_mem(c, H8SX_OBS_EXC_READ, sp, 2u, (uint32_t)v);
    }
    return v;
}

static inline void exc_push32(struct h8sx_cpu *c, uint32_t v)
{
    c->er[7] -= 4u;
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_EXC) != 0u) {
        obs_mem(c, H8SX_OBS_EXC_WRITE, c->er[7], 4u, v);
    }
    raw_write32(c, c->er[7], v);
}

static inline uint32_t exc_pop32(struct h8sx_cpu *c)
{
    uint32_t sp = c->er[7];
    uint32_t v = raw_read32(c, sp);
    c->er[7] += 4u;
    if (c->observer != NULL && (c->observer->active_mask & H8SX_OBS_WATCH_EXC) != 0u) {
        obs_mem(c, H8SX_OBS_EXC_READ, sp, 4u, v);
    }
    return v;
}

/* Inline internal data bus accesses inside this TU (observed when enabled). */
#define h8sx_read8 obs_read8
#define h8sx_write8 obs_write8
#define h8sx_read16 obs_read16
#define h8sx_write16 obs_write16
#define h8sx_read32 obs_read32
#define h8sx_write32 obs_write32

#else /* defined(__wasm__) */

static inline uint32_t vec_read32(struct h8sx_cpu *c, uint32_t addr)
{
    return raw_read32(c, addr);
}

static inline void exc_push16(struct h8sx_cpu *c, uint16_t v)
{
    c->er[7] -= 2u;
    raw_write16(c, c->er[7], v);
}

static inline uint16_t exc_pop16(struct h8sx_cpu *c)
{
    uint16_t v = raw_read16(c, c->er[7]);
    c->er[7] += 2u;
    return v;
}

static inline void exc_push32(struct h8sx_cpu *c, uint32_t v)
{
    c->er[7] -= 4u;
    raw_write32(c, c->er[7], v);
}

static inline uint32_t exc_pop32(struct h8sx_cpu *c)
{
    uint32_t v = raw_read32(c, c->er[7]);
    c->er[7] += 4u;
    return v;
}

#define h8sx_read8 raw_read8
#define h8sx_write8 raw_write8
#define h8sx_read16 raw_read16
#define h8sx_write16 raw_write16
#define h8sx_read32 raw_read32
#define h8sx_write32 raw_write32

#endif /* !defined(__wasm__) */

static inline uint16_t fetch16(struct h8sx_cpu *c)
{
    uint32_t pc = c->pc;
    uint16_t w;
    if (c->bus.fast_flash != NULL
        && c->bus.fast_flash_size >= 2u
        && pc <= c->bus.fast_flash_size - 2u) {
        const uint8_t *p = c->bus.fast_flash + pc;
        w = (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
    } else {
        w = raw_read16(c, pc);
    }
    c->pc = (pc + 2u) & ADDR_MASK;
    return w;
}

static inline uint32_t fetch32(struct h8sx_cpu *c)
{
    uint32_t hi = fetch16(c);
    uint32_t lo = fetch16(c);
    return (hi << 16) | lo;
}

static inline void push32(struct h8sx_cpu *c, uint32_t v)
{
    c->er[7] -= 4u;
    h8sx_write32(c, c->er[7], v);
}

static inline uint32_t pop32(struct h8sx_cpu *c)
{
    uint32_t v = h8sx_read32(c, c->er[7]);
    c->er[7] += 4u;
    return v;
}

static inline uint32_t sext16_addr(uint16_t a)
{
    return (uint32_t)(int32_t)(int16_t)a & ADDR_MASK;
}

static inline uint32_t aa8_addr(const struct h8sx_cpu *c, uint8_t a)
{
    return ((c->sbr & 0xffffff00u) | (uint32_t)a) & ADDR_MASK;
}

/* --- Flag helpers --- */

static inline void set_nz_v0_8(struct h8sx_cpu *c, uint8_t r)
{
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
    if (r & 0x80u) f |= H8SX_CCR_N;
    if (r == 0u) f |= H8SX_CCR_Z;
    c->ccr = f;
}

static inline void set_nz_v0_16(struct h8sx_cpu *c, uint16_t r)
{
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
    if (r & 0x8000u) f |= H8SX_CCR_N;
    if (r == 0u) f |= H8SX_CCR_Z;
    c->ccr = f;
}

static inline void set_nz_v0_32(struct h8sx_cpu *c, uint32_t r)
{
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
    if (r & 0x80000000u) f |= H8SX_CCR_N;
    if (r == 0u) f |= H8SX_CCR_Z;
    c->ccr = f;
}

static inline uint8_t alu_add8(struct h8sx_cpu *c, uint8_t d, uint8_t s,
                               uint8_t cin, int sticky_z)
{
    uint16_t res = (uint16_t)d + (uint16_t)s + (uint16_t)cin;
    uint8_t r = (uint8_t)res;
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_H | H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V | H8SX_CCR_C));
    if (((d & 0x0fu) + (s & 0x0fu) + cin) > 0x0fu) f |= H8SX_CCR_H;
    if (r & 0x80u) f |= H8SX_CCR_N;
    if (sticky_z) {
        if (r == 0u && (c->ccr & H8SX_CCR_Z)) f |= H8SX_CCR_Z;
    } else if (r == 0u) {
        f |= H8SX_CCR_Z;
    }
    if ((~(d ^ s) & (d ^ r)) & 0x80u) f |= H8SX_CCR_V;
    if (res & 0x100u) f |= H8SX_CCR_C;
    c->ccr = f;
    return r;
}

static inline uint16_t alu_add16(struct h8sx_cpu *c, uint16_t d, uint16_t s,
                                 uint16_t cin, int sticky_z)
{
    uint32_t res = (uint32_t)d + (uint32_t)s + (uint32_t)cin;
    uint16_t r = (uint16_t)res;
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_H | H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V | H8SX_CCR_C));
    if (((d & 0x0fffu) + (s & 0x0fffu) + cin) > 0x0fffu) f |= H8SX_CCR_H;
    if (r & 0x8000u) f |= H8SX_CCR_N;
    if (sticky_z) {
        if (r == 0u && (c->ccr & H8SX_CCR_Z)) f |= H8SX_CCR_Z;
    } else if (r == 0u) {
        f |= H8SX_CCR_Z;
    }
    if ((~(d ^ s) & (d ^ r)) & 0x8000u) f |= H8SX_CCR_V;
    if (res & 0x10000u) f |= H8SX_CCR_C;
    c->ccr = f;
    return r;
}

static inline uint32_t alu_add32(struct h8sx_cpu *c, uint32_t d, uint32_t s,
                                 uint32_t cin, int sticky_z)
{
    uint64_t res = (uint64_t)d + (uint64_t)s + (uint64_t)cin;
    uint32_t r = (uint32_t)res;
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_H | H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V | H8SX_CCR_C));
    if (((d & 0x0fffffffu) + (s & 0x0fffffffu) + cin) > 0x0fffffffu) f |= H8SX_CCR_H;
    if (r & 0x80000000u) f |= H8SX_CCR_N;
    if (sticky_z) {
        if (r == 0u && (c->ccr & H8SX_CCR_Z)) f |= H8SX_CCR_Z;
    } else if (r == 0u) {
        f |= H8SX_CCR_Z;
    }
    if ((~(d ^ s) & (d ^ r)) & 0x80000000u) f |= H8SX_CCR_V;
    if (res >> 32) f |= H8SX_CCR_C;
    c->ccr = f;
    return r;
}

static inline uint8_t alu_sub8(struct h8sx_cpu *c, uint8_t d, uint8_t s,
                               uint8_t bin, int sticky_z)
{
    uint16_t res = (uint16_t)d - (uint16_t)s - (uint16_t)bin;
    uint8_t r = (uint8_t)res;
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_H | H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V | H8SX_CCR_C));
    if ((int)(d & 0x0fu) - (int)(s & 0x0fu) - (int)bin < 0) f |= H8SX_CCR_H;
    if (r & 0x80u) f |= H8SX_CCR_N;
    if (sticky_z) {
        if (r == 0u && (c->ccr & H8SX_CCR_Z)) f |= H8SX_CCR_Z;
    } else if (r == 0u) {
        f |= H8SX_CCR_Z;
    }
    if (((d ^ s) & (d ^ r)) & 0x80u) f |= H8SX_CCR_V;
    if (res & 0x100u) f |= H8SX_CCR_C;
    c->ccr = f;
    return r;
}

static inline uint16_t alu_sub16(struct h8sx_cpu *c, uint16_t d, uint16_t s,
                                 uint16_t bin, int sticky_z)
{
    uint32_t res = (uint32_t)d - (uint32_t)s - (uint32_t)bin;
    uint16_t r = (uint16_t)res;
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_H | H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V | H8SX_CCR_C));
    if ((int32_t)(d & 0x0fffu) - (int32_t)(s & 0x0fffu) - (int32_t)bin < 0) f |= H8SX_CCR_H;
    if (r & 0x8000u) f |= H8SX_CCR_N;
    if (sticky_z) {
        if (r == 0u && (c->ccr & H8SX_CCR_Z)) f |= H8SX_CCR_Z;
    } else if (r == 0u) {
        f |= H8SX_CCR_Z;
    }
    if (((d ^ s) & (d ^ r)) & 0x8000u) f |= H8SX_CCR_V;
    if (res & 0x10000u) f |= H8SX_CCR_C;
    c->ccr = f;
    return r;
}

static inline uint32_t alu_sub32(struct h8sx_cpu *c, uint32_t d, uint32_t s,
                                 uint32_t bin, int sticky_z)
{
    uint64_t res = (uint64_t)d - (uint64_t)s - (uint64_t)bin;
    uint32_t r = (uint32_t)res;
    uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_H | H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V | H8SX_CCR_C));
    if ((int64_t)(d & 0x0fffffffu) - (int64_t)(s & 0x0fffffffu) - (int64_t)bin < 0) {
        f |= H8SX_CCR_H;
    }
    if (r & 0x80000000u) f |= H8SX_CCR_N;
    if (sticky_z) {
        if (r == 0u && (c->ccr & H8SX_CCR_Z)) f |= H8SX_CCR_Z;
    } else if (r == 0u) {
        f |= H8SX_CCR_Z;
    }
    if (((d ^ s) & (d ^ r)) & 0x80000000u) f |= H8SX_CCR_V;
    if (res >> 32) f |= H8SX_CCR_C;
    c->ccr = f;
    return r;
}

static uint8_t alu_daa(struct h8sx_cpu *c, uint8_t v)
{
    uint8_t hi = (uint8_t)((v >> 4) & 0x0fu);
    uint8_t lo = (uint8_t)(v & 0x0fu);
    int cy = (c->ccr & H8SX_CCR_C) != 0;
    int hf = (c->ccr & H8SX_CCR_H) != 0;
    uint8_t add = 0u;
    int new_c = cy;

    if (!cy) {
        if (!hf) {
            if (hi <= 8u && lo >= 10u) {
                add = 0x06u;
            } else if (hi >= 10u && lo <= 9u) {
                add = 0x60u;
                new_c = 1;
            } else if (hi >= 9u && lo >= 10u) {
                add = 0x66u;
                new_c = 1;
            }
        } else {
            if (hi <= 9u && lo <= 3u) {
                add = 0x06u;
            } else if (hi >= 10u && lo <= 3u) {
                add = 0x66u;
                new_c = 1;
            }
        }
    } else {
        if (!hf) {
            if (hi <= 2u && lo <= 9u) {
                add = 0x60u;
                new_c = 1;
            } else if (hi <= 2u && lo >= 10u) {
                add = 0x66u;
                new_c = 1;
            }
        } else {
            if (hi <= 3u && lo <= 3u) {
                add = 0x66u;
                new_c = 1;
            }
        }
    }
    v = (uint8_t)(v + add);
    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_C))
                       | ((v & 0x80u) ? H8SX_CCR_N : 0u)
                       | ((v == 0u) ? H8SX_CCR_Z : 0u)
                       | (new_c ? H8SX_CCR_C : 0u));
    return v;
}

static uint8_t alu_das(struct h8sx_cpu *c, uint8_t v)
{
    int cy = (c->ccr & H8SX_CCR_C) != 0;
    int hf = (c->ccr & H8SX_CCR_H) != 0;
    uint8_t sub = 0u;

    if (!cy && hf) sub = 0x06u;
    else if (cy && !hf) sub = 0x60u;
    else if (cy && hf) sub = 0x66u;

    v = (uint8_t)(v - sub);
    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                       | ((v & 0x80u) ? H8SX_CCR_N : 0u)
                       | ((v == 0u) ? H8SX_CCR_Z : 0u));
    return v;
}

static int cond_true(const struct h8sx_cpu *c, unsigned cc)
{
    int C = (c->ccr & H8SX_CCR_C) != 0;
    int V = (c->ccr & H8SX_CCR_V) != 0;
    int Z = (c->ccr & H8SX_CCR_Z) != 0;
    int N = (c->ccr & H8SX_CCR_N) != 0;
    switch (cc & 0x0fu) {
    case 0x0: return 1;               /* BRA */
    case 0x1: return 0;               /* BRN */
    case 0x2: return !(C || Z);       /* BHI */
    case 0x3: return (C || Z);        /* BLS */
    case 0x4: return !C;              /* BCC / BHS */
    case 0x5: return C;               /* BCS / BLO */
    case 0x6: return !Z;              /* BNE */
    case 0x7: return Z;               /* BEQ */
    case 0x8: return !V;              /* BVC */
    case 0x9: return V;               /* BVS */
    case 0xa: return !N;              /* BPL */
    case 0xb: return N;               /* BMI */
    case 0xc: return (N == V);        /* BGE */
    case 0xd: return (N != V);        /* BLT */
    case 0xe: return (!Z && (N == V));/* BGT */
    case 0xf: return (Z || (N != V)); /* BLE */
    }
    return 0;
}

/* --- Shift / rotate helper --- */

static uint32_t do_shift(struct h8sx_cpu *c, uint32_t val, int bits,
                         int op, int count)
{
    /* op: 0=SHLL, 1=SHAL, 2=SHLR, 3=SHAR, 4=ROTXL, 5=ROTL, 6=ROTXR, 7=ROTR */
    uint32_t mask = (bits == 8) ? 0xffu : (bits == 16) ? 0xffffu : 0xffffffffu;
    uint32_t msb = 1u << (bits - 1);
    int carry = (c->ccr & H8SX_CCR_C) != 0;
    int ovf = 0;

    val &= mask;
    for (int i = 0; i < count; ++i) {
        int old_msb = (val & msb) != 0;
        int old_lsb = (val & 1u) != 0;
        switch (op) {
        case 0: /* SHLL */
            carry = old_msb;
            val = (val << 1) & mask;
            break;
        case 1: /* SHAL */
            carry = old_msb;
            val = (val << 1) & mask;
            if (((val & msb) != 0) != old_msb) ovf = 1;
            break;
        case 2: /* SHLR */
            carry = old_lsb;
            val = (val >> 1) & mask;
            break;
        case 3: /* SHAR */
            carry = old_lsb;
            val = ((val >> 1) | (old_msb ? msb : 0u)) & mask;
            break;
        case 4: /* ROTXL */
            val = ((val << 1) | (carry ? 1u : 0u)) & mask;
            carry = old_msb;
            break;
        case 5: /* ROTL */
            carry = old_msb;
            val = ((val << 1) | (old_msb ? 1u : 0u)) & mask;
            break;
        case 6: /* ROTXR */
            val = ((val >> 1) | (carry ? msb : 0u)) & mask;
            carry = old_lsb;
            break;
        case 7: /* ROTR */
            carry = old_lsb;
            val = ((val >> 1) | (old_lsb ? msb : 0u)) & mask;
            break;
        }
    }

    {
        uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V | H8SX_CCR_C));
        if (val & msb) f |= H8SX_CCR_N;
        if (val == 0u) f |= H8SX_CCR_Z;
        if (ovf) f |= H8SX_CCR_V;
        if (carry) f |= H8SX_CCR_C;
        c->ccr = f;
    }
    return val;
}

/* --- Bit operations on an 8-bit value (register or memory byte) --- */

static int exec_bitop_byte(struct h8sx_cpu *c, uint8_t op, uint8_t b1,
                           uint8_t *val, int *modified)
{
    unsigned bit;
    int inv = (b1 & 0x80u) != 0;
    uint8_t mask;
    *modified = 0;

    switch (op) {
    case 0x60: /* BSET Rn, dst */
        bit = h8sx_get_r8(c, (b1 >> 4) & 0x0fu) & 7u;
        *val |= (uint8_t)(1u << bit);
        *modified = 1;
        return 1;
    case 0x61: /* BNOT Rn, dst */
        bit = h8sx_get_r8(c, (b1 >> 4) & 0x0fu) & 7u;
        *val ^= (uint8_t)(1u << bit);
        *modified = 1;
        return 1;
    case 0x62: /* BCLR Rn, dst */
        bit = h8sx_get_r8(c, (b1 >> 4) & 0x0fu) & 7u;
        *val &= (uint8_t)~(1u << bit);
        *modified = 1;
        return 1;
    case 0x63: /* BTST Rn, dst */
        bit = h8sx_get_r8(c, (b1 >> 4) & 0x0fu) & 7u;
        if (*val & (1u << bit)) c->ccr &= (uint8_t)~H8SX_CCR_Z;
        else c->ccr |= H8SX_CCR_Z;
        return 1;
    case 0x67: /* BST / BIST #imm3, dst */
        bit = (b1 >> 4) & 7u;
        mask = (uint8_t)(1u << bit);
        if ((((c->ccr & H8SX_CCR_C) != 0) ^ inv) != 0) *val |= mask;
        else *val &= (uint8_t)~mask;
        *modified = 1;
        return 1;
    case 0x70: /* BSET #imm3, dst */
        bit = (b1 >> 4) & 7u;
        *val |= (uint8_t)(1u << bit);
        *modified = 1;
        return 1;
    case 0x71: /* BNOT #imm3, dst */
        bit = (b1 >> 4) & 7u;
        *val ^= (uint8_t)(1u << bit);
        *modified = 1;
        return 1;
    case 0x72: /* BCLR #imm3, dst */
        bit = (b1 >> 4) & 7u;
        *val &= (uint8_t)~(1u << bit);
        *modified = 1;
        return 1;
    case 0x73: /* BTST #imm3, dst */
        bit = (b1 >> 4) & 7u;
        if (*val & (1u << bit)) c->ccr &= (uint8_t)~H8SX_CCR_Z;
        else c->ccr |= H8SX_CCR_Z;
        return 1;
    case 0x74: /* BOR / BIOR #imm3, src */
        bit = (b1 >> 4) & 7u;
        if ((((*val >> bit) & 1u) ^ (unsigned)inv) != 0u) c->ccr |= H8SX_CCR_C;
        return 1;
    case 0x75: /* BXOR / BIXOR #imm3, src */
        bit = (b1 >> 4) & 7u;
        if ((((*val >> bit) & 1u) ^ (unsigned)inv) != 0u) c->ccr ^= H8SX_CCR_C;
        return 1;
    case 0x76: /* BAND / BIAND #imm3, src */
        bit = (b1 >> 4) & 7u;
        if ((((*val >> bit) & 1u) ^ (unsigned)inv) == 0u) c->ccr &= (uint8_t)~H8SX_CCR_C;
        return 1;
    case 0x77: /* BLD / BILD #imm3, src */
        bit = (b1 >> 4) & 7u;
        if ((((*val >> bit) & 1u) ^ (unsigned)inv) != 0u) c->ccr |= H8SX_CCR_C;
        else c->ccr &= (uint8_t)~H8SX_CCR_C;
        return 1;
    }
    return 0;
}

/* Execute trailing 16-bit op2 on a memory byte address (used by 7c..7f and 6a 10/18/30/38). */
static int exec_mem_op2(struct h8sx_cpu *c, uint32_t addr, uint16_t op2, int rmw)
{
    uint8_t op = (uint8_t)(op2 >> 8);
    uint8_t b1 = (uint8_t)(op2 & 0xffu);
    uint8_t v = h8sx_read8(c, addr);
    int mod = 0;

    if (exec_bitop_byte(c, op, b1, &v, &mod)) {
        if (mod) {
            h8sx_write8(c, addr, v);
        }
        return 1;
    }

    /* H8SX ALU ops on @aa:16/@aa:32 via 6a 10/18/30/38:
     *   6a 38 <aa:32> a0 <imm8>  -> cmp.b #imm8, @aa:32
     *   6a 38 <aa:32> 1c <rs>0   -> cmp.b Rs, @aa:32  (rmw=1: mem is dst)
     *   6a 30 <aa:32> 1c 0<rd>   -> cmp.b @aa:32, Rd  (rmw=0: mem is src)
     *   6a 30 <aa:32> 08 0<rd>   -> add.b @aa:32, Rd
     *   6a 30 <aa:32> 18 0<rd>   -> sub.b @aa:32, Rd
     *   6a 30 <aa:32> 14 0<rd>   -> or.b  @aa:32, Rd
     *   6a 30 <aa:32> 15 0<rd>   -> xor.b @aa:32, Rd
     *   6a 30 <aa:32> 16 0<rd>   -> and.b @aa:32, Rd
     */
    if (rmw) {
        switch (op) {
        case 0xa0: /* cmp.b #imm8, @ea */
            (void)alu_sub8(c, v, b1, 0u, 0);
            return 1;
        case 0x80: /* add.b #imm8, @ea */
            h8sx_write8(c, addr, alu_add8(c, v, b1, 0u, 0));
            return 1;
        case 0x90: /* addx.b #imm8, @ea */
            h8sx_write8(c, addr, alu_add8(c, v, b1, (c->ccr & H8SX_CCR_C) ? 1u : 0u, 1));
            return 1;
        case 0xb0: /* subx.b #imm8, @ea */
            h8sx_write8(c, addr, alu_sub8(c, v, b1, (c->ccr & H8SX_CCR_C) ? 1u : 0u, 1));
            return 1;
        case 0xc0: /* or.b #imm8, @ea */
            v |= b1;
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return 1;
        case 0xd0: /* xor.b #imm8, @ea */
            v ^= b1;
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return 1;
        case 0xe0: /* and.b #imm8, @ea */
            v &= b1;
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return 1;
        case 0x1c: /* cmp.b Rs, @ea */
            (void)alu_sub8(c, v, h8sx_get_r8(c, b1 >> 4), 0u, 0);
            return 1;
        case 0x08: /* add.b Rs, @ea */
            h8sx_write8(c, addr, alu_add8(c, v, h8sx_get_r8(c, b1 >> 4), 0u, 0));
            return 1;
        case 0x18: /* sub.b Rs, @ea */
            h8sx_write8(c, addr, alu_sub8(c, v, h8sx_get_r8(c, b1 >> 4), 0u, 0));
            return 1;
        case 0x14: /* or.b Rs, @ea */
            v |= h8sx_get_r8(c, b1 >> 4);
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return 1;
        case 0x15: /* xor.b Rs, @ea */
            v ^= h8sx_get_r8(c, b1 >> 4);
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return 1;
        case 0x16: /* and.b Rs, @ea */
            v &= h8sx_get_r8(c, b1 >> 4);
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return 1;
        }
    } else {
        unsigned rd = b1 & 0x0fu;
        uint8_t r = h8sx_get_r8(c, rd);
        switch (op) {
        case 0x1c: /* cmp.b @ea, Rd */
            (void)alu_sub8(c, r, v, 0u, 0);
            return 1;
        case 0x08: /* add.b @ea, Rd */
            h8sx_set_r8(c, rd, alu_add8(c, r, v, 0u, 0));
            return 1;
        case 0x18: /* sub.b @ea, Rd */
            h8sx_set_r8(c, rd, alu_sub8(c, r, v, 0u, 0));
            return 1;
        case 0x14: /* or.b @ea, Rd */
            r |= v;
            set_nz_v0_8(c, r);
            h8sx_set_r8(c, rd, r);
            return 1;
        case 0x15: /* xor.b @ea, Rd */
            r ^= v;
            set_nz_v0_8(c, r);
            h8sx_set_r8(c, rd, r);
            return 1;
        case 0x16: /* and.b @ea, Rd */
            r &= v;
            set_nz_v0_8(c, r);
            h8sx_set_r8(c, rd, r);
            return 1;
        }
    }
    return 0;
}

/* Decode generalized H8SX memory EA descriptor byte (used by 01 7d, 01 78, 79 74, 7a 74, 01 5e, 01 0e, etc.). */
static int decode_h8sx_ea(struct h8sx_cpu *c, uint8_t desc, uint32_t step,
                          uint32_t *out_addr, int *post_reg, int32_t *post_delta)
{
    unsigned hi = (desc >> 4) & 0x0fu;
    unsigned reg = desc & 7u;
    *post_reg = -1;
    *post_delta = 0;

    switch (hi) {
    case 0x0: /* @ERn */
    case 0x1: /* @(1*step:2, ERn) */
    case 0x2: /* @(2*step:2, ERn) */
    case 0x3: /* @(3*step:2, ERn) */
        *out_addr = (c->er[reg] + (uint32_t)(hi * step)) & ADDR_MASK;
        return 1;
    case 0x4:
        if ((desc & 0x0fu) == 0x0u) {
            *out_addr = sext16_addr(fetch16(c));
            return 1;
        }
        if ((desc & 0x0fu) == 0x8u) {
            *out_addr = fetch32(c) & ADDR_MASK;
            return 1;
        }
        return 0;
    case 0x8: /* @ERn+ */
        *out_addr = c->er[reg] & ADDR_MASK;
        *post_reg = (int)reg;
        *post_delta = (int32_t)step;
        return 1;
    case 0x9: /* @ERn- */
        *out_addr = c->er[reg] & ADDR_MASK;
        *post_reg = (int)reg;
        *post_delta = -(int32_t)step;
        return 1;
    case 0xa: /* @+ERn */
        c->er[reg] += step;
        *out_addr = c->er[reg] & ADDR_MASK;
        return 1;
    case 0xb: /* @-ERn */
        c->er[reg] -= step;
        *out_addr = c->er[reg] & ADDR_MASK;
        return 1;
    case 0xc: /* 0xc0..0xc7: @(d:16, ERn); 0xc8..0xcf: @(d:32, ERn) */
        if (desc & 0x08u) {
            *out_addr = (c->er[reg] + fetch32(c)) & ADDR_MASK;
        } else {
            *out_addr = (c->er[reg] + (uint32_t)(int32_t)(int16_t)fetch16(c)) & ADDR_MASK;
        }
        return 1;
    case 0xd: /* RnL.B */
    case 0xe: { /* Rn.W: both index forms scale by the operand width */
        uint32_t index = c->er[reg] & (hi == 0xdu ? 0xffu : 0xffffu);
        uint32_t disp = (desc & 8u) ? fetch32(c) : (uint32_t)(int32_t)(int16_t)fetch16(c);
        *out_addr = (disp + index * step) & ADDR_MASK;
        return 1;
    }
    }
    return 0;
}

static inline void apply_post(struct h8sx_cpu *c, int post_reg, int32_t delta)
{
    if (post_reg >= 0) {
        c->er[post_reg] += (uint32_t)delta;
    }
}

static void exec_rte(struct h8sx_cpu *c)
{
    if (c->intm == 2u) {
        uint16_t exr_word = exc_pop16(c);
        c->exr = (uint8_t)(exr_word >> 8);
    }
    {
        uint32_t ccr_pc = exc_pop32(c);
        c->ccr = (uint8_t)(ccr_pc >> 24);
        c->pc = ccr_pc & ADDR_MASK;
    }
}

static int fault_unimpl(struct h8sx_cpu *c, uint32_t insn_pc, uint16_t w0)
{
    c->fault_pc = insn_pc;
    c->fault_word = w0;
    c->pc = insn_pc;
    c->status = H8SX_FAULT_UNIMPL;
    return H8SX_FAULT_UNIMPL;
}

/* --- Prefix 0x01 decoder --- */

static int exec_prefix_01(struct h8sx_cpu *c, uint32_t insn_pc, uint16_t w0)
{
    uint8_t b1 = (uint8_t)(w0 & 0xffu);

    /* 01 80: SLEEP */
    if (b1 == 0x80u) {
        c->sleeping = 1u;
        c->status = H8SX_SLEEP;
        if (c->bus.on_sleep) {
            (void)c->bus.on_sleep(c);
        }
        return H8SX_SLEEP;
    }

    /* 01 10 / 01 20 / 01 30: LDM.L / STM.L (2, 3, or 4 registers) */
    if (b1 == 0x10u || b1 == 0x20u || b1 == 0x30u) {
        uint16_t w1 = fetch16(c);
        unsigned count = (unsigned)(b1 >> 4) + 1u; /* 2, 3, or 4 */
        if ((w1 & 0xfff8u) == 0x6d70u) {
            /* LDM.L @SP+, (ERs..ERe): w1 low 3 bits = ERe */
            unsigned e = w1 & 7u;
            for (unsigned i = 0; i < count; ++i) {
                c->er[(e - i) & 7u] = pop32(c);
            }
            return H8SX_OK;
        }
        if ((w1 & 0xfff8u) == 0x6df0u) {
            /* STM.L (ERs..ERe), @-SP: w1 low 3 bits = ERs */
            unsigned s = w1 & 7u;
            for (unsigned i = 0; i < count; ++i) {
                push32(c, c->er[(s + i) & 7u]);
            }
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 01 00: 32-bit MOV.L memory transfers */
    if (b1 == 0x00u) {
        uint16_t w1 = fetch16(c);
        uint8_t op = (uint8_t)(w1 >> 8);
        uint8_t arg = (uint8_t)(w1 & 0xffu);
        if (op == 0x69u) {
            /* mov.l @ERs, ERd / mov.l ERs, @ERd */
            unsigned ra = (arg >> 4) & 7u;
            unsigned rb = arg & 7u;
            if ((arg & 0x80u) == 0u) {
                uint32_t v = h8sx_read32(c, c->er[ra]);
                set_nz_v0_32(c, v);
                c->er[rb] = v;
            } else {
                uint32_t v = c->er[rb];
                set_nz_v0_32(c, v);
                h8sx_write32(c, c->er[ra], v);
            }
            return H8SX_OK;
        }
        if (op == 0x6bu) {
            /* mov.l @aa:16 / @aa:32 <-> ERd */
            unsigned rd = arg & 7u;
            uint32_t addr = (arg & 0x20u) ? (fetch32(c) & ADDR_MASK)
                                          : sext16_addr(fetch16(c));
            if ((arg & 0x80u) == 0u) {
                uint32_t v = h8sx_read32(c, addr);
                set_nz_v0_32(c, v);
                c->er[rd] = v;
            } else {
                uint32_t v = c->er[rd];
                set_nz_v0_32(c, v);
                h8sx_write32(c, addr, v);
            }
            return H8SX_OK;
        }
        if (op == 0x6du) {
            /* mov.l @ERs+, ERd / mov.l ERs, @-ERd */
            unsigned ra = (arg >> 4) & 7u;
            unsigned rb = arg & 7u;
            if ((arg & 0x80u) == 0u) {
                uint32_t v = h8sx_read32(c, c->er[ra]);
                c->er[ra] += 4u;
                set_nz_v0_32(c, v);
                c->er[rb] = v;
            } else {
                c->er[ra] -= 4u;
                {
                    uint32_t v = c->er[rb];
                    set_nz_v0_32(c, v);
                    h8sx_write32(c, c->er[ra], v);
                }
            }
            return H8SX_OK;
        }
        if (op == 0x6fu) {
            /* mov.l @(d:16, ERs), ERd / mov.l ERs, @(d:16, ERd) */
            unsigned ra = (arg >> 4) & 7u;
            unsigned rb = arg & 7u;
            int32_t disp = (int32_t)(int16_t)fetch16(c);
            uint32_t addr = (c->er[ra] + (uint32_t)disp) & ADDR_MASK;
            if ((arg & 0x80u) == 0u) {
                uint32_t v = h8sx_read32(c, addr);
                set_nz_v0_32(c, v);
                c->er[rb] = v;
            } else {
                uint32_t v = c->er[rb];
                set_nz_v0_32(c, v);
                h8sx_write32(c, addr, v);
            }
            return H8SX_OK;
        }
        if (op == 0x78u) {
            /* mov.l @(d:32, ERs), ERd / mov.l ERs, @(d:32, ERd) */
            unsigned ra = (arg >> 4) & 7u;
            uint16_t w2 = fetch16(c);
            uint32_t disp = fetch32(c);
            uint32_t addr = (c->er[ra] + disp) & ADDR_MASK;
            unsigned rb = w2 & 7u;
            if ((w2 & 0x0080u) == 0u) {
                uint32_t v = h8sx_read32(c, addr);
                set_nz_v0_32(c, v);
                c->er[rb] = v;
            } else {
                uint32_t v = c->er[rb];
                set_nz_v0_32(c, v);
                h8sx_write32(c, addr, v);
            }
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 01 40 / 01 41: LDC / STC (CCR / EXR) with memory or immediate */
    if (b1 == 0x40u || b1 == 0x41u) {
        int is_exr = (b1 == 0x41u);
        uint16_t w1 = fetch16(c);
        uint8_t op = (uint8_t)(w1 >> 8);
        uint8_t arg = (uint8_t)(w1 & 0xffu);
        uint8_t *regp = is_exr ? &c->exr : &c->ccr;
        switch (op) {
        case 0x04: *regp |= arg; return H8SX_OK;           /* ORC #imm, EXR */
        case 0x05: *regp ^= arg; return H8SX_OK;           /* XORC #imm, EXR */
        case 0x06: *regp &= arg; return H8SX_OK;           /* ANDC #imm, EXR */
        case 0x07: *regp = arg; return H8SX_OK;            /* LDC #imm, EXR */
        case 0x69: {
            unsigned ra = (arg >> 4) & 7u;
            if ((arg & 0x80u) == 0u) *regp = (uint8_t)(h8sx_read16(c, c->er[ra]) >> 8);
            else h8sx_write16(c, c->er[ra], (uint16_t)((uint16_t)(*regp) << 8));
            return H8SX_OK;
        }
        case 0x6b: {
            uint32_t addr = (arg & 0x20u) ? (fetch32(c) & ADDR_MASK)
                                          : sext16_addr(fetch16(c));
            if ((arg & 0x80u) == 0u) *regp = (uint8_t)(h8sx_read16(c, addr) >> 8);
            else h8sx_write16(c, addr, (uint16_t)((uint16_t)(*regp) << 8));
            return H8SX_OK;
        }
        case 0x6d: {
            unsigned ra = (arg >> 4) & 7u;
            if ((arg & 0x80u) == 0u) {
                *regp = (uint8_t)(h8sx_read16(c, c->er[ra]) >> 8);
                c->er[ra] += 2u;
            } else {
                c->er[ra] -= 2u;
                h8sx_write16(c, c->er[ra], (uint16_t)((uint16_t)(*regp) << 8));
            }
            return H8SX_OK;
        }
        case 0x6f: {
            unsigned ra = (arg >> 4) & 7u;
            uint32_t addr = (c->er[ra] + (uint32_t)(int32_t)(int16_t)fetch16(c)) & ADDR_MASK;
            if ((arg & 0x80u) == 0u) *regp = (uint8_t)(h8sx_read16(c, addr) >> 8);
            else h8sx_write16(c, addr, (uint16_t)((uint16_t)(*regp) << 8));
            return H8SX_OK;
        }
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 01 c0..01 cf: H8SX multiply family (MULXS/MULS/MULXU/MULU, reg or #imm4, /u) */
    if ((b1 & 0xf0u) == 0xc0u) {
        int is_unsigned = (b1 & 0x08u) != 0u;
        int is_imm4 = (b1 & 0x04u) != 0u;
        int is_same_w = (b1 & 0x02u) != 0u;
        int is_upper = (b1 & 0x01u) != 0u;
        uint16_t w1;
        uint8_t op;
        uint8_t arg;
        unsigned src_f;
        unsigned dst_f;
        /* Reject unallocated 01 c8/c9 (unsigned reg-reg mulxu uses unprefixed 50/52)
         * and 01 c1/c5/cd (/u only valid with same-width 32-bit multiply). */
        if ((is_unsigned && !is_imm4 && !is_same_w) || (is_upper && !is_same_w)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        w1 = fetch16(c);
        op = (uint8_t)(w1 >> 8);
        arg = (uint8_t)(w1 & 0xffu);
        src_f = (arg >> 4) & 0x0fu;
        dst_f = arg & 0x0fu;

        if (op == 0x50u && !is_upper) {
            if (!is_same_w) {
                /* MULXS.B / MULXU.B */
                uint16_t r;
                if (is_unsigned) {
                    uint16_t s = is_imm4 ? (uint16_t)src_f : (uint16_t)h8sx_get_r8(c, src_f);
                    uint16_t d = (uint16_t)(h8sx_get_r16(c, dst_f) & 0xffu);
                    r = (uint16_t)(d * s);
                } else {
                    int16_t s = is_imm4 ? (int16_t)src_f : (int16_t)(int8_t)h8sx_get_r8(c, src_f);
                    int16_t d = (int16_t)(int8_t)(h8sx_get_r16(c, dst_f) & 0xffu);
                    r = (uint16_t)(int16_t)(d * s);
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((r & 0x8000u) ? H8SX_CCR_N : 0u)
                                       | ((r == 0u) ? H8SX_CCR_Z : 0u));
                }
                h8sx_set_r16(c, dst_f, r);
                return H8SX_OK;
            } else {
                /* MULS.W / MULU.W (16x16 -> 16) */
                uint16_t s = is_imm4 ? (uint16_t)src_f : h8sx_get_r16(c, src_f);
                uint16_t d = h8sx_get_r16(c, dst_f);
                uint16_t r = (uint16_t)((uint32_t)d * (uint32_t)s);
                h8sx_set_r16(c, dst_f, r);
                if (!is_unsigned) {
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((r & 0x8000u) ? H8SX_CCR_N : 0u)
                                       | ((r == 0u) ? H8SX_CCR_Z : 0u));
                }
                return H8SX_OK;
            }
        }
        if (op == 0x52u) {
            unsigned rd = dst_f & 7u;
            if (!is_same_w && !is_upper) {
                /* MULXS.W / MULXU.W (16x16 -> 32) */
                uint32_t r;
                if (is_unsigned) {
                    uint32_t s = is_imm4 ? (uint32_t)src_f : (uint32_t)h8sx_get_r16(c, src_f);
                    uint32_t d = c->er[rd] & 0xffffu;
                    r = d * s;
                } else {
                    int32_t s = is_imm4 ? (int32_t)src_f : (int32_t)(int16_t)h8sx_get_r16(c, src_f);
                    int32_t d = (int32_t)(int16_t)(c->er[rd] & 0xffffu);
                    r = (uint32_t)(d * s);
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((r & 0x80000000u) ? H8SX_CCR_N : 0u)
                                       | ((r == 0u) ? H8SX_CCR_Z : 0u));
                }
                c->er[rd] = r;
                return H8SX_OK;
            }
            if (is_same_w) {
                /* MULS.L / MULU.L / MULS/U.L / MULU/U.L (32x32 -> low or high 32) */
                uint32_t r;
                if (is_unsigned) {
                    uint64_t s = is_imm4 ? (uint64_t)src_f : (uint64_t)c->er[src_f & 7u];
                    uint64_t d = (uint64_t)c->er[rd];
                    uint64_t p = d * s;
                    r = is_upper ? (uint32_t)(p >> 32) : (uint32_t)p;
                } else {
                    int64_t s = is_imm4 ? (int64_t)src_f : (int64_t)(int32_t)c->er[src_f & 7u];
                    int64_t d = (int64_t)(int32_t)c->er[rd];
                    uint64_t p = (uint64_t)(d * s);
                    r = is_upper ? (uint32_t)(p >> 32) : (uint32_t)p;
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((r & 0x80000000u) ? H8SX_CCR_N : 0u)
                                       | ((r == 0u) ? H8SX_CCR_Z : 0u));
                }
                c->er[rd] = r;
                return H8SX_OK;
            }
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 01 d0..01 df: H8SX divide family (DIVXS/DIVS/DIVXU/DIVU, reg or #imm4) */
    if ((b1 & 0xf0u) == 0xd0u && (b1 & 0x01u) == 0u) {
        int is_unsigned = (b1 & 0x08u) != 0u;
        int is_imm4 = (b1 & 0x04u) != 0u;
        int is_same_w = (b1 & 0x02u) != 0u;
        uint16_t w1;
        uint8_t op;
        uint8_t arg;
        unsigned src_f;
        unsigned dst_f;
        /* Reject unallocated 01 d8 (unsigned reg-reg divxu uses unprefixed 51/53). */
        if (is_unsigned && !is_imm4 && !is_same_w) {
            return fault_unimpl(c, insn_pc, w0);
        }
        w1 = fetch16(c);
        op = (uint8_t)(w1 >> 8);
        arg = (uint8_t)(w1 & 0xffu);
        src_f = (arg >> 4) & 0x0fu;
        dst_f = arg & 0x0fu;

        if (op == 0x51u) {
            if (!is_same_w) {
                /* DIVXS.B / DIVXU.B (16 / 8 -> rem8:q8) */
                if (is_unsigned) {
                    uint8_t s = is_imm4 ? (uint8_t)src_f : h8sx_get_r8(c, src_f);
                    uint16_t d = h8sx_get_r16(c, dst_f);
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((s & 0x80u) ? H8SX_CCR_N : 0u)
                                       | ((s == 0u) ? H8SX_CCR_Z : 0u));
                    if (s != 0u) {
                        uint16_t q = d / (uint16_t)s;
                        uint16_t rem = d % (uint16_t)s;
                        h8sx_set_r16(c, dst_f, (uint16_t)((rem << 8) | (q & 0xffu)));
                    }
                } else {
                    int8_t s = is_imm4 ? (int8_t)src_f : (int8_t)h8sx_get_r8(c, src_f);
                    int32_t d = (int32_t)(int16_t)h8sx_get_r16(c, dst_f);
                    if (s == 0) {
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~H8SX_CCR_N) | H8SX_CCR_Z);
                    } else {
                        int32_t q = d / (int32_t)s;
                        int32_t rem = d % (int32_t)s;
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                           | (((d < 0) != (s < 0)) ? H8SX_CCR_N : 0u));
                        h8sx_set_r16(c, dst_f,
                                     (uint16_t)(((uint16_t)(uint8_t)rem << 8) | (uint8_t)q));
                    }
                }
                return H8SX_OK;
            } else {
                /* DIVS.W / DIVU.W (16 / 16 -> q16) */
                if (is_unsigned) {
                    uint16_t s = is_imm4 ? (uint16_t)src_f : h8sx_get_r16(c, src_f);
                    uint16_t d = h8sx_get_r16(c, dst_f);
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((s & 0x8000u) ? H8SX_CCR_N : 0u)
                                       | ((s == 0u) ? H8SX_CCR_Z : 0u));
                    if (s != 0u) {
                        h8sx_set_r16(c, dst_f, (uint16_t)(d / s));
                    }
                } else {
                    int16_t s = is_imm4 ? (int16_t)src_f : (int16_t)h8sx_get_r16(c, src_f);
                    int32_t d = (int32_t)(int16_t)h8sx_get_r16(c, dst_f);
                    if (s == 0) {
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~H8SX_CCR_N) | H8SX_CCR_Z);
                    } else {
                        int32_t q = d / (int32_t)s;
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                           | (((d < 0) != (s < 0)) ? H8SX_CCR_N : 0u));
                        h8sx_set_r16(c, dst_f, (uint16_t)q);
                    }
                }
                return H8SX_OK;
            }
        }
        if (op == 0x53u) {
            unsigned rd = dst_f & 7u;
            if (!is_same_w) {
                /* DIVXS.W / DIVXU.W (32 / 16 -> rem16:q16) */
                if (is_unsigned) {
                    uint16_t s = is_imm4 ? (uint16_t)src_f : h8sx_get_r16(c, src_f);
                    uint32_t d = c->er[rd];
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((s & 0x8000u) ? H8SX_CCR_N : 0u)
                                       | ((s == 0u) ? H8SX_CCR_Z : 0u));
                    if (s != 0u) {
                        uint32_t q = d / (uint32_t)s;
                        uint32_t rem = d % (uint32_t)s;
                        c->er[rd] = ((rem & 0xffffu) << 16) | (q & 0xffffu);
                    }
                } else {
                    int16_t s = is_imm4 ? (int16_t)src_f : (int16_t)h8sx_get_r16(c, src_f);
                    int64_t d = (int64_t)(int32_t)c->er[rd];
                    if (s == 0) {
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~H8SX_CCR_N) | H8SX_CCR_Z);
                    } else {
                        int64_t q = d / (int64_t)s;
                        int64_t rem = d % (int64_t)s;
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                           | (((d < 0) != (s < 0)) ? H8SX_CCR_N : 0u));
                        c->er[rd] = (((uint32_t)(uint16_t)rem) << 16) | (uint16_t)q;
                    }
                }
                return H8SX_OK;
            } else {
                /* DIVS.L / DIVU.L (32 / 32 -> q32) */
                if (is_unsigned) {
                    uint32_t s = is_imm4 ? (uint32_t)src_f : c->er[src_f & 7u];
                    uint32_t d = c->er[rd];
                    c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                       | ((s & 0x80000000u) ? H8SX_CCR_N : 0u)
                                       | ((s == 0u) ? H8SX_CCR_Z : 0u));
                    if (s != 0u) {
                        c->er[rd] = d / s;
                    }
                } else {
                    int64_t s = is_imm4 ? (int64_t)src_f : (int64_t)(int32_t)c->er[src_f & 7u];
                    int64_t d = (int64_t)(int32_t)c->er[rd];
                    if (s == 0) {
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~H8SX_CCR_N) | H8SX_CCR_Z);
                    } else {
                        int64_t q = d / s;
                        c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                                           | (((d < 0) != (s < 0)) ? H8SX_CCR_N : 0u));
                        c->er[rd] = (uint32_t)q;
                    }
                }
                return H8SX_OK;
            }
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 01 f0: 32-bit OR.L / XOR.L / AND.L (ERs, ERd) */
    if (b1 == 0xf0u) {
        uint16_t w1 = fetch16(c);
        uint8_t op = (uint8_t)(w1 >> 8);
        unsigned rs = (w1 >> 4) & 7u;
        unsigned rd = w1 & 7u;
        uint32_t r;
        if (op == 0x64u) r = c->er[rd] | c->er[rs];
        else if (op == 0x65u) r = c->er[rd] ^ c->er[rs];
        else if (op == 0x66u) r = c->er[rd] & c->er[rs];
        else return fault_unimpl(c, insn_pc, w0);
        set_nz_v0_32(c, r);
        c->er[rd] = r;
        return H8SX_OK;
    }

    /* 01 7d <ea> <imm8> [disp/addr]: H8SX mov.b #imm8, dst_ea */
    if (b1 == 0x7du) {
        uint16_t w1 = fetch16(c);
        uint8_t ea_desc = (uint8_t)(w1 >> 8);
        uint8_t imm = (uint8_t)(w1 & 0xffu);
        uint32_t addr = 0;
        int preg = -1;
        int32_t pdelta = 0;
        if (!decode_h8sx_ea(c, ea_desc, 1u, &addr, &preg, &pdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        set_nz_v0_8(c, imm);
        h8sx_write8(c, addr, imm);
        apply_post(c, preg, pdelta);
        return H8SX_OK;
    }

    /* 01 78 <src_ea> <dst_ea> [src_disp] [dst_disp]: H8SX mov.b src_ea, dst_ea */
    if (b1 == 0x78u) {
        uint16_t w1 = fetch16(c);
        uint8_t src_desc = (uint8_t)(w1 >> 8);
        uint8_t dst_desc = (uint8_t)(w1 & 0xffu);
        uint32_t saddr = 0, daddr = 0;
        int spreg = -1, dpreg = -1;
        int32_t spdelta = 0, dpdelta = 0;
        uint8_t v;
        if (!decode_h8sx_ea(c, src_desc, 1u, &saddr, &spreg, &spdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        v = h8sx_read8(c, saddr);
        apply_post(c, spreg, spdelta);
        if (!decode_h8sx_ea(c, dst_desc, 1u, &daddr, &dpreg, &dpdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        set_nz_v0_8(c, v);
        h8sx_write8(c, daddr, v);
        apply_post(c, dpreg, dpdelta);
        return H8SX_OK;
    }

    /* 01 71..73 (mov.b), 01 51..53 (mov.w), 01 01..03 (mov.l): H8SX post-inc/dec */
    if (b1 == 0x71u || b1 == 0x72u || b1 == 0x73u
        || b1 == 0x51u || b1 == 0x52u || b1 == 0x53u
        || b1 == 0x01u || b1 == 0x02u || b1 == 0x03u) {
        uint16_t w1 = fetch16(c);
        unsigned kind = b1 & 0x03u; /* 1=Rs,@ERd-  2=@ERs-,Rd  3=Rs,@ERd+ */
        unsigned ra = (w1 >> 4) & 7u;
        unsigned rb = w1 & 0x0fu;
        /* GCC also uses these prefixes for scaled two-bit displacements. */
        unsigned width = b1 >= 0x70u ? 1u : b1 >= 0x50u ? 2u : 4u;
        if ((w1 >> 8) == (width == 1u ? 0x68u : 0x69u)) {
            uint32_t addr = c->er[ra] + kind * width;
            int store = (w1 & 0x80u) != 0u;
            if (width == 1u) {
                uint8_t v = store ? h8sx_get_r8(c, rb) : h8sx_read8(c, addr);
                if (store) h8sx_write8(c, addr, v); else h8sx_set_r8(c, rb, v);
                set_nz_v0_8(c, v);
            } else if (width == 2u) {
                uint16_t v = store ? h8sx_get_r16(c, rb) : h8sx_read16(c, addr);
                if (store) h8sx_write16(c, addr, v); else h8sx_set_r16(c, rb, v);
                set_nz_v0_16(c, v);
            } else {
                uint32_t v = store ? c->er[rb & 7u] : h8sx_read32(c, addr);
                if (store) h8sx_write32(c, addr, v); else c->er[rb & 7u] = v;
                set_nz_v0_32(c, v);
            }
            return H8SX_OK;
        }
        if ((b1 & 0xf0u) == 0x70u && (w1 >> 8) == 0x6cu) {
            if (kind == 3u && (w1 & 0x0080u)) {
                uint32_t addr = c->er[ra];
                uint8_t v;
                c->er[ra] += 1u;
                v = h8sx_get_r8(c, rb);
                set_nz_v0_8(c, v);
                h8sx_write8(c, addr, v);
                return H8SX_OK;
            }
            if (kind == 1u && (w1 & 0x0080u)) {
                uint32_t addr = c->er[ra];
                uint8_t v;
                c->er[ra] -= 1u;
                v = h8sx_get_r8(c, rb);
                set_nz_v0_8(c, v);
                h8sx_write8(c, addr, v);
                return H8SX_OK;
            }
            if (kind == 2u && !(w1 & 0x0080u)) {
                uint8_t v = h8sx_read8(c, c->er[ra]);
                c->er[ra] -= 1u;
                set_nz_v0_8(c, v);
                h8sx_set_r8(c, rb, v);
                return H8SX_OK;
            }
        }
        if ((b1 & 0xf0u) == 0x50u && (w1 >> 8) == 0x6du) {
            if (kind == 3u && (w1 & 0x0080u)) {
                uint32_t addr = c->er[ra];
                uint16_t v;
                c->er[ra] += 2u;
                v = h8sx_get_r16(c, rb);
                set_nz_v0_16(c, v);
                h8sx_write16(c, addr, v);
                return H8SX_OK;
            }
            if (kind == 1u && (w1 & 0x0080u)) {
                uint32_t addr = c->er[ra];
                uint16_t v;
                c->er[ra] -= 2u;
                v = h8sx_get_r16(c, rb);
                set_nz_v0_16(c, v);
                h8sx_write16(c, addr, v);
                return H8SX_OK;
            }
            if (kind == 2u && !(w1 & 0x0080u)) {
                uint16_t v = h8sx_read16(c, c->er[ra]);
                c->er[ra] -= 2u;
                set_nz_v0_16(c, v);
                h8sx_set_r16(c, rb, v);
                return H8SX_OK;
            }
        }
        if ((b1 & 0xf0u) == 0x00u && (w1 >> 8) == 0x6du) {
            unsigned r32 = rb & 7u;
            if (kind == 3u && (w1 & 0x0080u)) {
                uint32_t addr = c->er[ra];
                uint32_t v;
                c->er[ra] += 4u;
                v = c->er[r32];
                set_nz_v0_32(c, v);
                h8sx_write32(c, addr, v);
                return H8SX_OK;
            }
            if (kind == 1u && (w1 & 0x0080u)) {
                uint32_t addr = c->er[ra];
                uint32_t v;
                c->er[ra] -= 4u;
                v = c->er[r32];
                set_nz_v0_32(c, v);
                h8sx_write32(c, addr, v);
                return H8SX_OK;
            }
            if (kind == 2u && !(w1 & 0x0080u)) {
                uint32_t v = h8sx_read32(c, c->er[ra]);
                c->er[ra] -= 4u;
                set_nz_v0_32(c, v);
                c->er[r32] = v;
                return H8SX_OK;
            }
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 01 74 <6e/68/6c/...>: H8SX ALU/cmp/bit op with disp16/indirect EA */
    if (b1 == 0x74u) {
        uint16_t w1 = fetch16(c);
        uint8_t op = (uint8_t)(w1 >> 8);
        uint8_t arg = (uint8_t)(w1 & 0xffu);
        uint32_t addr = 0;
        int rmw = (arg & 0x08u) != 0u;
        if (op == 0x6eu) {
            unsigned ra = (arg >> 4) & 7u;
            addr = (c->er[ra] + (uint32_t)(int32_t)(int16_t)fetch16(c)) & ADDR_MASK;
            uint16_t op2 = fetch16(c);
            if (exec_mem_op2(c, addr, op2, rmw)) return H8SX_OK;
        } else if (op == 0x68u) {
            unsigned ra = (arg >> 4) & 7u;
            addr = c->er[ra] & ADDR_MASK;
            uint16_t op2 = fetch16(c);
            if (exec_mem_op2(c, addr, op2, rmw)) return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 01 5e <ea> <op> [disp/addr] <imm16>: H8SX 16-bit imm ALU on memory (cmp.w #imm16, @ea etc.) */
    if (b1 == 0x5eu) {
        uint16_t w1 = fetch16(c);
        uint8_t ea_desc = (uint8_t)(w1 >> 8);
        uint8_t subop = (uint8_t)(w1 & 0xffu);
        uint32_t addr = 0;
        int preg = -1;
        int32_t pdelta = 0;
        if (!decode_h8sx_ea(c, ea_desc, 2u, &addr, &preg, &pdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        uint16_t imm = fetch16(c);
        uint16_t cur = h8sx_read16(c, addr);
        if (subop == 0x20u) {
            (void)alu_sub16(c, cur, imm, 0u, 0);
        } else if (subop == 0x10u) {
            h8sx_write16(c, addr, alu_add16(c, cur, imm, 0u, 0));
        } else if (subop == 0x30u) {
            h8sx_write16(c, addr, alu_sub16(c, cur, imm, 0u, 0));
        } else {
            return fault_unimpl(c, insn_pc, w0);
        }
        apply_post(c, preg, pdelta);
        return H8SX_OK;
    }

    /* 01 0e <ea> <op> [disp/addr] <imm16|imm32>: long ALU on memory. */
    if (b1 == 0x0eu) {
        uint16_t w1 = fetch16(c);
        uint8_t ea_desc = (uint8_t)(w1 >> 8);
        uint8_t subop = (uint8_t)(w1 & 0xffu);
        uint32_t addr = 0;
        int preg = -1;
        int32_t pdelta = 0;
        if (!decode_h8sx_ea(c, ea_desc, 4u, &addr, &preg, &pdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        uint32_t imm = (subop & 8u) ? fetch32(c) : fetch16(c);
        uint32_t cur = h8sx_read32(c, addr);
        if (subop == 0x28u || subop == 0x20u) {
            (void)alu_sub32(c, cur, imm, 0u, 0);
        } else if (subop == 0x18u || subop == 0x10u) {
            h8sx_write32(c, addr, alu_add32(c, cur, imm, 0u, 0));
        } else if (subop == 0x38u || subop == 0x30u) {
            h8sx_write32(c, addr, alu_sub32(c, cur, imm, 0u, 0));
        } else {
            return fault_unimpl(c, insn_pc, w0);
        }
        apply_post(c, preg, pdelta);
        return H8SX_OK;
    }

    /* 01 09 <ea> <op|reg> [disp/addr]: H8SX 32-bit reg-to-mem ALU (cmp.l ERs, @ea etc.) */
    if (b1 == 0x09u) {
        uint16_t w1 = fetch16(c);
        uint8_t ea_desc = (uint8_t)(w1 >> 8);
        uint8_t sub = (uint8_t)(w1 & 0xffu);
        unsigned rs = sub & 7u;
        uint32_t addr = 0;
        int preg = -1;
        int32_t pdelta = 0;
        if (!decode_h8sx_ea(c, ea_desc, 4u, &addr, &preg, &pdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        uint32_t cur = h8sx_read32(c, addr);
        if ((sub & 0xf8u) == 0x20u) (void)alu_sub32(c, cur, c->er[rs], 0u, 0);
        else if ((sub & 0xf8u) == 0x10u) h8sx_write32(c, addr, alu_add32(c, cur, c->er[rs], 0u, 0));
        else if ((sub & 0xf8u) == 0x30u) h8sx_write32(c, addr, alu_sub32(c, cur, c->er[rs], 0u, 0));
        else return fault_unimpl(c, insn_pc, w0);
        apply_post(c, preg, pdelta);
        return H8SX_OK;
    }

    /* 01 04 <src_op> <src_arg> [src_disp/addr] <dst_ea> <subop> [dst_disp/addr]:
     * H8SX 32-bit memory-to-memory ALU (add.l / cmp.l / sub.l src_ea, dst_ea). */
    if (b1 == 0x04u) {
        uint16_t w1 = fetch16(c);
        uint8_t op = (uint8_t)(w1 >> 8);
        uint8_t arg = (uint8_t)(w1 & 0xffu);
        uint32_t saddr = 0;
        int spreg = -1;
        int32_t spdelta = 0;
        if (op == 0x69u && (arg & 0x8fu) == 0x0cu) {
            saddr = c->er[(arg >> 4) & 7u] & ADDR_MASK;
        } else if (op == 0x6du && (arg & 0x8fu) == 0x0cu) {
            unsigned rs = (arg >> 4) & 7u;
            saddr = c->er[rs] & ADDR_MASK;
            spreg = (int)rs;
            spdelta = 4;
        } else if (op == 0x6fu && (arg & 0x8fu) == 0x0cu) {
            unsigned rs = (arg >> 4) & 7u;
            saddr = (c->er[rs] + (uint32_t)(int32_t)(int16_t)fetch16(c)) & ADDR_MASK;
        } else if (op == 0x6bu && arg == 0x0cu) {
            saddr = sext16_addr(fetch16(c));
        } else if (op == 0x6bu && arg == 0x2cu) {
            saddr = fetch32(c) & ADDR_MASK;
        } else {
            return fault_unimpl(c, insn_pc, w0);
        }
        uint32_t sval = h8sx_read32(c, saddr);
        apply_post(c, spreg, spdelta);
        uint16_t w2 = fetch16(c);
        uint8_t dst_desc = (uint8_t)(w2 >> 8);
        uint8_t subop = (uint8_t)(w2 & 0xffu);
        uint32_t daddr = 0;
        int dpreg = -1;
        int32_t dpdelta = 0;
        if (!decode_h8sx_ea(c, dst_desc, 4u, &daddr, &dpreg, &dpdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        uint32_t dval = h8sx_read32(c, daddr);
        if (subop == 0x10u) {
            h8sx_write32(c, daddr, alu_add32(c, dval, sval, 0u, 0));
        } else if (subop == 0x20u) {
            (void)alu_sub32(c, dval, sval, 0u, 0);
        } else if (subop == 0x30u) {
            h8sx_write32(c, daddr, alu_sub32(c, dval, sval, 0u, 0));
        } else {
            return fault_unimpl(c, insn_pc, w0);
        }
        apply_post(c, dpreg, dpdelta);
        return H8SX_OK;
    }

    /* 01 0a <ea> <op|reg> [disp/addr]: H8SX 32-bit mem-to-reg ALU (add.l @ea, ERd etc.) */
    if (b1 == 0x0au) {
        uint16_t w1 = fetch16(c);
        uint8_t ea_desc = (uint8_t)(w1 >> 8);
        uint8_t sub = (uint8_t)(w1 & 0xffu);
        unsigned rd = sub & 7u;
        uint32_t addr = 0;
        int preg = -1;
        int32_t pdelta = 0;
        if (!decode_h8sx_ea(c, ea_desc, 4u, &addr, &preg, &pdelta)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        uint32_t val = h8sx_read32(c, addr);
        if ((sub & 0xf8u) == 0x10u) c->er[rd] = alu_add32(c, c->er[rd], val, 0u, 0);
        else if ((sub & 0xf8u) == 0x20u) (void)alu_sub32(c, c->er[rd], val, 0u, 0);
        else if ((sub & 0xf8u) == 0x30u) c->er[rd] = alu_sub32(c, c->er[rd], val, 0u, 0);
        else return fault_unimpl(c, insn_pc, w0);
        apply_post(c, preg, pdelta);
        return H8SX_OK;
    }

    return fault_unimpl(c, insn_pc, w0);
}

/* --- Main single-instruction step --- */

static int exec_one(struct h8sx_cpu *c, int in_delay_slot)
{
    uint32_t insn_pc = c->pc;
    uint16_t w0;
    uint8_t b0;
    uint8_t b1;
    unsigned hi;
    unsigned lo;

#if !defined(__wasm__)
    c->exec_pc = insn_pc;
    c->in_delay_slot = in_delay_slot ? 1u : 0u;
#endif
    w0 = fetch16(c);
    b0 = (uint8_t)(w0 >> 8);
    b1 = (uint8_t)(w0 & 0xffu);
    hi = (b1 >> 4) & 0x0fu;
    lo = b1 & 0x0fu;

    c->insns++;
    c->cycles += 2u;
#if !defined(__wasm__)
    if (c->irq_depth == 0u) {
        c->fg_insns++;
    } else {
        c->irq_insns++;
    }
#endif

    switch (b0) {
    case 0x00: /* NOP */
        if (b1 == 0x00u) return H8SX_OK;
        return fault_unimpl(c, insn_pc, w0);

    case 0x01:
        return exec_prefix_01(c, insn_pc, w0);

    case 0x02: /* STC CCR/EXR/MAC, Rd */
        if (hi == 0x0u) {
            h8sx_set_r8(c, lo, c->ccr);
            return H8SX_OK;
        }
        if (hi == 0x1u) {
            h8sx_set_r8(c, lo, c->exr);
            return H8SX_OK;
        }
        if (hi == 0x2u) { /* STMAC MACH, ERd */
            c->er[lo & 7u] = c->mach;
            return H8SX_OK;
        }
        if (hi == 0x3u) { /* STMAC MACL, ERd */
            c->er[lo & 7u] = c->macl;
            return H8SX_OK;
        }
        if (hi == 0x6u) { /* STC VBR, ERd */
            c->er[lo & 7u] = c->vbr;
            return H8SX_OK;
        }
        if (hi == 0x7u) { /* STC SBR, ERd */
            c->er[lo & 7u] = c->sbr;
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);

    case 0x03: /* LDC Rs, CCR/EXR/VBR/SBR, LDMAC, or H8SX 03 80..9f multi-bit shift prefix */
        if (hi == 0x0u) {
            c->ccr = h8sx_get_r8(c, lo);
            return H8SX_OK;
        }
        if (hi == 0x1u) {
            c->exr = h8sx_get_r8(c, lo);
            return H8SX_OK;
        }
        if (hi == 0x2u) { /* LDMAC ERs, MACH */
            c->mach = c->er[lo & 7u];
            return H8SX_OK;
        }
        if (hi == 0x3u) { /* LDMAC ERs, MACL */
            c->macl = c->er[lo & 7u];
            return H8SX_OK;
        }
        if (hi == 0x6u) { /* LDC ERs, VBR */
            c->vbr = c->er[lo & 7u];
            return H8SX_OK;
        }
        if (hi == 0x7u) { /* LDC ERs, SBR */
            c->sbr = c->er[lo & 7u];
            return H8SX_OK;
        }
        if (b1 >= 0x80u && b1 <= 0x9fu) {
            /* H8SX shift/rotate by #imm5 (1..31; 0 -> 32) */
            int count = (int)(b1 & 0x1fu);
            uint16_t w1 = fetch16(c);
            uint8_t sop = (uint8_t)(w1 >> 8);
            unsigned shi = (w1 >> 4) & 0x0fu;
            unsigned slo = w1 & 0x0fu;
            if (count == 0) count = 32;
            if (sop >= 0x10u && sop <= 0x13u) {
                int is_alt = (shi & 0x8u) != 0u;
                int op = (int)(sop - 0x10u) * 2 + is_alt;
                unsigned sz = shi & 0x3u;
                if (sz == 0u) {
                    h8sx_set_r8(c, slo, (uint8_t)do_shift(c, h8sx_get_r8(c, slo), 8, op, count));
                    return H8SX_OK;
                }
                if (sz == 1u) {
                    h8sx_set_r16(c, slo, (uint16_t)do_shift(c, h8sx_get_r16(c, slo), 16, op, count));
                    return H8SX_OK;
                }
                if (sz == 3u && !(slo & 8u)) {
                    c->er[slo & 7u] = do_shift(c, c->er[slo & 7u], 32, op, count);
                    return H8SX_OK;
                }
            }
        }
        return fault_unimpl(c, insn_pc, w0);

    case 0x04: c->ccr |= b1; return H8SX_OK;  /* ORC #imm, CCR */
    case 0x05: c->ccr ^= b1; return H8SX_OK;  /* XORC #imm, CCR */
    case 0x06: c->ccr &= b1; return H8SX_OK;  /* ANDC #imm, CCR */
    case 0x07: c->ccr = b1; return H8SX_OK;   /* LDC #imm, CCR */

    case 0x08: /* ADD.B Rs, Rd */
        h8sx_set_r8(c, lo, alu_add8(c, h8sx_get_r8(c, lo), h8sx_get_r8(c, hi), 0u, 0));
        return H8SX_OK;

    case 0x09: /* ADD.W Rs, Rd */
        h8sx_set_r16(c, lo, alu_add16(c, h8sx_get_r16(c, lo), h8sx_get_r16(c, hi), 0u, 0));
        return H8SX_OK;

    case 0x0a: /* INC.B / ADD.W #imm3 / ADD.L */
        if (hi == 0x0u) {
            uint8_t d = h8sx_get_r8(c, lo);
            uint8_t r = (uint8_t)(d + 1u);
            uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
            if (r & 0x80u) f |= H8SX_CCR_N;
            if (r == 0u) f |= H8SX_CCR_Z;
            if (d == 0x7fu) f |= H8SX_CCR_V;
            c->ccr = f;
            h8sx_set_r8(c, lo, r);
            return H8SX_OK;
        }
        if (hi >= 1u && hi <= 7u) {
            h8sx_set_r16(c, lo, alu_add16(c, h8sx_get_r16(c, lo), (uint16_t)hi, 0u, 0));
            return H8SX_OK;
        }
        if ((hi & 0x8u) != 0u && (lo & 0x8u) == 0u) {
            unsigned rs = hi & 7u;
            unsigned rd = lo & 7u;
            c->er[rd] = alu_add32(c, c->er[rd], c->er[rs], 0u, 0);
            return H8SX_OK;
        }
        if (hi >= 9u && (lo & 0x8u) != 0u) {
            unsigned rd = lo & 7u;
            c->er[rd] = alu_add32(c, c->er[rd], (uint32_t)(hi & 7u), 0u, 0);
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);

    case 0x0b: { /* ADDS / INC.W / INC.L */
        unsigned rd = lo & 7u;
        if (hi == 0x0u) { /* ADDS #1, ERd */
            c->er[rd] += 1u;
            return H8SX_OK;
        }
        if (hi == 0x8u) { /* ADDS #2, ERd */
            c->er[rd] += 2u;
            return H8SX_OK;
        }
        if (hi == 0x9u) { /* ADDS #4, ERd */
            c->er[rd] += 4u;
            return H8SX_OK;
        }
        if (hi == 0x5u || hi == 0xdu) { /* INC.W #1/#2, Rd */
            uint16_t step = (hi == 0x5u) ? 1u : 2u;
            uint16_t d = h8sx_get_r16(c, lo);
            uint16_t r = (uint16_t)(d + step);
            uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
            if (r & 0x8000u) f |= H8SX_CCR_N;
            if (r == 0u) f |= H8SX_CCR_Z;
            if ((~(d ^ step) & (d ^ r)) & 0x8000u) f |= H8SX_CCR_V;
            c->ccr = f;
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        if (hi == 0x7u || hi == 0xfu) { /* INC.L #1/#2, ERd */
            uint32_t step = (hi == 0x7u) ? 1u : 2u;
            uint32_t d = c->er[rd];
            uint32_t r = d + step;
            uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
            if (r & 0x80000000u) f |= H8SX_CCR_N;
            if (r == 0u) f |= H8SX_CCR_Z;
            if ((~(d ^ step) & (d ^ r)) & 0x80000000u) f |= H8SX_CCR_V;
            c->ccr = f;
            c->er[rd] = r;
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x0c: { /* MOV.B Rs, Rd */
        uint8_t v = h8sx_get_r8(c, hi);
        set_nz_v0_8(c, v);
        h8sx_set_r8(c, lo, v);
        return H8SX_OK;
    }

    case 0x0d: { /* MOV.W Rs, Rd */
        uint16_t v = h8sx_get_r16(c, hi);
        set_nz_v0_16(c, v);
        h8sx_set_r16(c, lo, v);
        return H8SX_OK;
    }

    case 0x0e: /* ADDX Rs, Rd */
        h8sx_set_r8(c, lo, alu_add8(c, h8sx_get_r8(c, lo), h8sx_get_r8(c, hi),
                                    (c->ccr & H8SX_CCR_C) ? 1u : 0u, 1));
        return H8SX_OK;

    case 0x0f: /* DAA / MOV.W #imm3 / MOV.L ERs, ERd / MOV.L #imm3 */
        if (hi == 0x0u) {
            h8sx_set_r8(c, lo, alu_daa(c, h8sx_get_r8(c, lo)));
            return H8SX_OK;
        }
        if (hi >= 1u && hi <= 7u) {
            uint16_t v = (uint16_t)hi;
            set_nz_v0_16(c, v);
            h8sx_set_r16(c, lo, v);
            return H8SX_OK;
        }
        if ((hi & 0x8u) != 0u && (lo & 0x8u) == 0u) {
            uint32_t v = c->er[hi & 7u];
            set_nz_v0_32(c, v);
            c->er[lo & 7u] = v;
            return H8SX_OK;
        }
        if (hi >= 9u && (lo & 0x8u) != 0u) {
            uint32_t v = (uint32_t)(hi & 7u);
            set_nz_v0_32(c, v);
            c->er[lo & 7u] = v;
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);

    case 0x10: /* SHLL / SHAL (b/w/l, #1/#2, plus H8SX #4/#8/#16) */
    case 0x11: /* SHLR / SHAR */
    case 0x12: /* ROTXL / ROTL */
    case 0x13: { /* ROTXR / ROTR */
        if (b0 == 0x10u || b0 == 0x11u) {
            int log_op = (b0 == 0x10u) ? 0 : 2; /* SHLL / SHLR */
            if (hi == 0x2u) { /* shll.w/shlr.w #4, Rd */
                h8sx_set_r16(c, lo, (uint16_t)do_shift(c, h8sx_get_r16(c, lo), 16, log_op, 4));
                return H8SX_OK;
            }
            if (hi == 0x6u) { /* shll.w/shlr.w #8, Rd */
                h8sx_set_r16(c, lo, (uint16_t)do_shift(c, h8sx_get_r16(c, lo), 16, log_op, 8));
                return H8SX_OK;
            }
            if (hi == 0xau) { /* shll.b/shlr.b #4, Rd */
                h8sx_set_r8(c, lo, (uint8_t)do_shift(c, h8sx_get_r8(c, lo), 8, log_op, 4));
                return H8SX_OK;
            }
            if ((hi == 0x3u || hi == 0x7u || hi == 0xfu) && (lo & 8u) != 0u) {
                int cnt = (hi == 0x3u) ? 4 : (hi == 0x7u) ? 8 : 16;
                c->er[lo & 7u] = do_shift(c, c->er[lo & 7u], 32, log_op, cnt);
                return H8SX_OK;
            }
        }
        {
            int count = (hi & 0x4u) ? 2 : 1;
            int is_alt = (hi & 0x8u) != 0; /* SHAL, SHAR, ROTL, ROTR */
            int op = (int)(b0 - 0x10u) * 2 + is_alt;
            unsigned sz = hi & 0x3u;
            if (sz == 0u) {
                uint8_t r = (uint8_t)do_shift(c, h8sx_get_r8(c, lo), 8, op, count);
                h8sx_set_r8(c, lo, r);
                return H8SX_OK;
            }
            if (sz == 1u) {
                uint16_t r = (uint16_t)do_shift(c, h8sx_get_r16(c, lo), 16, op, count);
                h8sx_set_r16(c, lo, r);
                return H8SX_OK;
            }
            if (sz == 3u && (lo & 8u) == 0u) {
                uint32_t r = do_shift(c, c->er[lo & 7u], 32, op, count);
                c->er[lo & 7u] = r;
                return H8SX_OK;
            }
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x14: { /* OR.B Rs, Rd */
        uint8_t r = (uint8_t)(h8sx_get_r8(c, lo) | h8sx_get_r8(c, hi));
        set_nz_v0_8(c, r);
        h8sx_set_r8(c, lo, r);
        return H8SX_OK;
    }

    case 0x15: { /* XOR.B Rs, Rd */
        uint8_t r = (uint8_t)(h8sx_get_r8(c, lo) ^ h8sx_get_r8(c, hi));
        set_nz_v0_8(c, r);
        h8sx_set_r8(c, lo, r);
        return H8SX_OK;
    }

    case 0x16: { /* AND.B Rs, Rd */
        uint8_t r = (uint8_t)(h8sx_get_r8(c, lo) & h8sx_get_r8(c, hi));
        set_nz_v0_8(c, r);
        h8sx_set_r8(c, lo, r);
        return H8SX_OK;
    }

    case 0x17: { /* NOT / EXTU / NEG / EXTS (b/w/l) */
        if (hi == 0x0u) { /* NOT.B */
            uint8_t r = (uint8_t)~h8sx_get_r8(c, lo);
            set_nz_v0_8(c, r);
            h8sx_set_r8(c, lo, r);
            return H8SX_OK;
        }
        if (hi == 0x1u) { /* NOT.W */
            uint16_t r = (uint16_t)~h8sx_get_r16(c, lo);
            set_nz_v0_16(c, r);
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        if (hi == 0x3u && !(lo & 8u)) { /* NOT.L */
            uint32_t r = ~c->er[lo & 7u];
            set_nz_v0_32(c, r);
            c->er[lo & 7u] = r;
            return H8SX_OK;
        }
        if (hi == 0x5u) { /* EXTU.W */
            uint16_t r = (uint16_t)(h8sx_get_r16(c, lo) & 0x00ffu);
            set_nz_v0_16(c, r);
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        if (hi == 0x7u && !(lo & 8u)) { /* EXTU.L */
            uint32_t r = c->er[lo & 7u] & 0x0000ffffu;
            set_nz_v0_32(c, r);
            c->er[lo & 7u] = r;
            return H8SX_OK;
        }
        if (hi == 0x8u) { /* NEG.B */
            h8sx_set_r8(c, lo, alu_sub8(c, 0u, h8sx_get_r8(c, lo), 0u, 0));
            return H8SX_OK;
        }
        if (hi == 0x9u) { /* NEG.W */
            h8sx_set_r16(c, lo, alu_sub16(c, 0u, h8sx_get_r16(c, lo), 0u, 0));
            return H8SX_OK;
        }
        if (hi == 0xbu && !(lo & 8u)) { /* NEG.L */
            c->er[lo & 7u] = alu_sub32(c, 0u, c->er[lo & 7u], 0u, 0);
            return H8SX_OK;
        }
        if (hi == 0xdu) { /* EXTS.W */
            uint16_t r = (uint16_t)(int16_t)(int8_t)(h8sx_get_r16(c, lo) & 0xffu);
            set_nz_v0_16(c, r);
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        if (hi == 0xfu && !(lo & 8u)) { /* EXTS.L */
            uint32_t r = (uint32_t)(int32_t)(int16_t)(c->er[lo & 7u] & 0xffffu);
            set_nz_v0_32(c, r);
            c->er[lo & 7u] = r;
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x18: /* SUB.B Rs, Rd */
        h8sx_set_r8(c, lo, alu_sub8(c, h8sx_get_r8(c, lo), h8sx_get_r8(c, hi), 0u, 0));
        return H8SX_OK;

    case 0x19: /* SUB.W Rs, Rd */
        h8sx_set_r16(c, lo, alu_sub16(c, h8sx_get_r16(c, lo), h8sx_get_r16(c, hi), 0u, 0));
        return H8SX_OK;

    case 0x1a: /* DEC.B / SUB.W #imm3 / SUB.L */
        if (hi == 0x0u) {
            uint8_t d = h8sx_get_r8(c, lo);
            uint8_t r = (uint8_t)(d - 1u);
            uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
            if (r & 0x80u) f |= H8SX_CCR_N;
            if (r == 0u) f |= H8SX_CCR_Z;
            if (d == 0x80u) f |= H8SX_CCR_V;
            c->ccr = f;
            h8sx_set_r8(c, lo, r);
            return H8SX_OK;
        }
        if (hi >= 1u && hi <= 7u) {
            h8sx_set_r16(c, lo, alu_sub16(c, h8sx_get_r16(c, lo), (uint16_t)hi, 0u, 0));
            return H8SX_OK;
        }
        if ((hi & 0x8u) != 0u && (lo & 0x8u) == 0u) {
            unsigned rs = hi & 7u;
            unsigned rd = lo & 7u;
            c->er[rd] = alu_sub32(c, c->er[rd], c->er[rs], 0u, 0);
            return H8SX_OK;
        }
        if (hi >= 9u && (lo & 0x8u) != 0u) {
            unsigned rd = lo & 7u;
            c->er[rd] = alu_sub32(c, c->er[rd], (uint32_t)(hi & 7u), 0u, 0);
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);

    case 0x1b: { /* SUBS / DEC.W / DEC.L */
        unsigned rd = lo & 7u;
        if (hi == 0x0u) { c->er[rd] -= 1u; return H8SX_OK; }
        if (hi == 0x8u) { c->er[rd] -= 2u; return H8SX_OK; }
        if (hi == 0x9u) { c->er[rd] -= 4u; return H8SX_OK; }
        if (hi == 0x5u || hi == 0xdu) {
            uint16_t step = (hi == 0x5u) ? 1u : 2u;
            uint16_t d = h8sx_get_r16(c, lo);
            uint16_t r = (uint16_t)(d - step);
            uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
            if (r & 0x8000u) f |= H8SX_CCR_N;
            if (r == 0u) f |= H8SX_CCR_Z;
            if (((d ^ step) & (d ^ r)) & 0x8000u) f |= H8SX_CCR_V;
            c->ccr = f;
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        if (hi == 0x7u || hi == 0xfu) {
            uint32_t step = (hi == 0x7u) ? 1u : 2u;
            uint32_t d = c->er[rd];
            uint32_t r = d - step;
            uint8_t f = (uint8_t)(c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z | H8SX_CCR_V));
            if (r & 0x80000000u) f |= H8SX_CCR_N;
            if (r == 0u) f |= H8SX_CCR_Z;
            if (((d ^ step) & (d ^ r)) & 0x80000000u) f |= H8SX_CCR_V;
            c->ccr = f;
            c->er[rd] = r;
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x1c: /* CMP.B Rs, Rd */
        (void)alu_sub8(c, h8sx_get_r8(c, lo), h8sx_get_r8(c, hi), 0u, 0);
        return H8SX_OK;

    case 0x1d: /* CMP.W Rs, Rd */
        (void)alu_sub16(c, h8sx_get_r16(c, lo), h8sx_get_r16(c, hi), 0u, 0);
        return H8SX_OK;

    case 0x1e: /* SUBX Rs, Rd */
        h8sx_set_r8(c, lo, alu_sub8(c, h8sx_get_r8(c, lo), h8sx_get_r8(c, hi),
                                    (c->ccr & H8SX_CCR_C) ? 1u : 0u, 1));
        return H8SX_OK;

    case 0x1f: /* DAS / CMP.W #imm3 / CMP.L ERs, ERd / CMP.L #imm3 */
        if (hi == 0x0u) {
            h8sx_set_r8(c, lo, alu_das(c, h8sx_get_r8(c, lo)));
            return H8SX_OK;
        }
        if (hi >= 1u && hi <= 7u) {
            (void)alu_sub16(c, h8sx_get_r16(c, lo), (uint16_t)hi, 0u, 0);
            return H8SX_OK;
        }
        if ((hi & 0x8u) != 0u && (lo & 0x8u) == 0u) {
            (void)alu_sub32(c, c->er[lo & 7u], c->er[hi & 7u], 0u, 0);
            return H8SX_OK;
        }
        if (hi >= 9u && (lo & 0x8u) != 0u) {
            (void)alu_sub32(c, c->er[lo & 7u], (uint32_t)(hi & 7u), 0u, 0);
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);

    /* 0x20..0x2f: MOV.B @aa:8, Rd */
    case 0x20: case 0x21: case 0x22: case 0x23:
    case 0x24: case 0x25: case 0x26: case 0x27:
    case 0x28: case 0x29: case 0x2a: case 0x2b:
    case 0x2c: case 0x2d: case 0x2e: case 0x2f: {
        uint8_t v = h8sx_read8(c, aa8_addr(c, b1));
        set_nz_v0_8(c, v);
        h8sx_set_r8(c, b0 & 0x0fu, v);
        return H8SX_OK;
    }

    /* 0x30..0x3f: MOV.B Rs, @aa:8 */
    case 0x30: case 0x31: case 0x32: case 0x33:
    case 0x34: case 0x35: case 0x36: case 0x37:
    case 0x38: case 0x39: case 0x3a: case 0x3b:
    case 0x3c: case 0x3d: case 0x3e: case 0x3f: {
        uint8_t v = h8sx_get_r8(c, b0 & 0x0fu);
        set_nz_v0_8(c, v);
        h8sx_write8(c, aa8_addr(c, b1), v);
        return H8SX_OK;
    }

    /* 0x40..0x4f: Bcc d:8 (and 0x40 with odd disp = H8SX BRA/S delay-slot) */
    case 0x40:
        if (b1 & 1u) {
            /* BRA/S: illegal inside a delay slot; otherwise execute one delay-slot insn then branch. */
            if (in_delay_slot) {
                return fault_unimpl(c, insn_pc, w0);
            }
            {
                uint32_t delay_pc = c->pc;
                uint32_t target = (delay_pc + (uint32_t)(int32_t)(int8_t)(b1 & 0xfeu)) & ADDR_MASK;
                int st = exec_one(c, 1);
#if !defined(__wasm__)
                c->exec_pc = insn_pc;
                c->in_delay_slot = 0u;
#endif
                if (st != H8SX_OK) return st;
                c->pc = target;
#if !defined(__wasm__)
                obs_edge(c, H8SX_OBS_EDGE_BRA_S, insn_pc, target, delay_pc, 0u, 0);
#endif
                return H8SX_OK;
            }
        }
        c->pc = (c->pc + (uint32_t)(int32_t)(int8_t)b1) & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_JUMP, insn_pc, c->pc, 0u, 0u, 1);
#endif
        return H8SX_OK;

    case 0x41: case 0x42: case 0x43:
    case 0x44: case 0x45: case 0x46: case 0x47:
    case 0x48: case 0x49: case 0x4a: case 0x4b:
    case 0x4c: case 0x4d: case 0x4e: case 0x4f:
        if (cond_true(c, b0 & 0x0fu)) {
            c->pc = (c->pc + (uint32_t)(int32_t)(int8_t)b1) & ADDR_MASK;
#if !defined(__wasm__)
            obs_edge(c, H8SX_OBS_EDGE_JUMP, insn_pc, c->pc, 0u, 0u, 1);
#endif
        }
        return H8SX_OK;

    case 0x50: { /* MULXU.B Rs, Rd */
        uint16_t s = h8sx_get_r8(c, hi);
        uint16_t d = h8sx_get_r16(c, lo) & 0x00ffu;
        h8sx_set_r16(c, lo, (uint16_t)(d * s));
        return H8SX_OK;
    }

    case 0x51: { /* DIVXU.B Rs, Rd */
        uint8_t s = h8sx_get_r8(c, hi);
        uint16_t d = h8sx_get_r16(c, lo);
        c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                           | ((s & 0x80u) ? H8SX_CCR_N : 0u)
                           | ((s == 0u) ? H8SX_CCR_Z : 0u));
        if (s != 0u) {
            uint16_t q = d / (uint16_t)s;
            uint16_t r = d % (uint16_t)s;
            h8sx_set_r16(c, lo, (uint16_t)((r << 8) | (q & 0xffu)));
        }
        return H8SX_OK;
    }

    case 0x52: { /* MULXU.W Rs, ERd */
        uint32_t s = h8sx_get_r16(c, hi);
        uint32_t d = c->er[lo & 7u] & 0xffffu;
        c->er[lo & 7u] = d * s;
        return H8SX_OK;
    }

    case 0x53: { /* DIVXU.W Rs, ERd */
        uint16_t s = h8sx_get_r16(c, hi);
        uint32_t d = c->er[lo & 7u];
        c->ccr = (uint8_t)((c->ccr & (uint8_t)~(H8SX_CCR_N | H8SX_CCR_Z))
                           | ((s & 0x8000u) ? H8SX_CCR_N : 0u)
                           | ((s == 0u) ? H8SX_CCR_Z : 0u));
        if (s != 0u) {
            uint32_t q = d / (uint32_t)s;
            uint32_t r = d % (uint32_t)s;
            c->er[lo & 7u] = ((r & 0xffffu) << 16) | (q & 0xffffu);
        }
        return H8SX_OK;
    }

    case 0x54: /* RTS / RTS/L */
        if (b1 == 0x70u) {
            c->pc = pop32(c) & ADDR_MASK;
#if !defined(__wasm__)
            obs_edge(c, H8SX_OBS_EDGE_RETURN, insn_pc, c->pc, 0u, 0u, 0);
#endif
            return H8SX_OK;
        }
        if (hi <= 3u && lo <= 6u) {
            unsigned count = hi + 1u;
            for (unsigned i = 0; i < count; ++i) {
                c->er[(lo - i) & 7u] = pop32(c);
            }
            c->pc = pop32(c) & ADDR_MASK;
#if !defined(__wasm__)
            obs_edge(c, H8SX_OBS_EDGE_RETURN, insn_pc, c->pc, 0u, 0u, 0);
#endif
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);

    case 0x55: { /* BSR d:8 */
        uint32_t ret_pc = c->pc;
        push32(c, ret_pc);
        c->pc = (ret_pc + (uint32_t)(int32_t)(int8_t)b1) & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_CALL, insn_pc, c->pc, ret_pc, 0u, 0);
#endif
        return H8SX_OK;
    }

    case 0x56: /* RTE / RTE/L */
        if (b1 == 0x70u) {
            exec_rte(c);
#if !defined(__wasm__)
            if (c->irq_depth > 0u) {
                c->irq_depth--;
            }
            obs_edge(c, H8SX_OBS_EDGE_RTE, insn_pc, c->pc, 0u, 0u, 0);
#endif
            return H8SX_OK;
        }
        if (hi <= 3u && lo <= 6u) {
            unsigned count = hi + 1u;
            for (unsigned i = 0; i < count; ++i) {
                c->er[(lo - i) & 7u] = pop32(c);
            }
            exec_rte(c);
#if !defined(__wasm__)
            if (c->irq_depth > 0u) {
                c->irq_depth--;
            }
            obs_edge(c, H8SX_OBS_EDGE_RTE, insn_pc, c->pc, 0u, 0u, 0);
#endif
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);

    case 0x57: { /* TRAPA #imm2 */
        uint32_t ret_pc = c->pc;
        c->last_trapa = (uint8_t)((b1 >> 4) & 3u);
        if (c->bus.on_trapa && c->bus.on_trapa(c, c->last_trapa) != 0) {
            c->status = H8SX_TRAPA;
#if !defined(__wasm__)
            obs_edge(c, H8SX_OBS_EDGE_TRAP, insn_pc, insn_pc, ret_pc, c->last_trapa, 0);
#endif
            return H8SX_TRAPA;
        }
        exc_push32(c, ((uint32_t)c->ccr << 24) | (ret_pc & ADDR_MASK));
        if (c->intm == 2u) {
            exc_push16(c, (uint16_t)((uint16_t)c->exr << 8));
            c->exr = (uint8_t)(c->exr & (uint8_t)~H8SX_EXR_T);
        }
        c->ccr |= H8SX_CCR_I;
        c->pc = vec_read32(c, (c->vbr + (8u + (uint32_t)c->last_trapa) * 4u) & ADDR_MASK) & ADDR_MASK;
#if !defined(__wasm__)
        c->irq_depth++;
        obs_edge(c, H8SX_OBS_EDGE_TRAP, insn_pc, c->pc, ret_pc, c->last_trapa, 0);
#endif
        return H8SX_OK;
    }

    case 0x58: { /* Bcc d:16 */
        int16_t disp = (int16_t)fetch16(c);
        if (cond_true(c, hi)) {
            c->pc = (c->pc + (uint32_t)(int32_t)disp) & ADDR_MASK;
#if !defined(__wasm__)
            obs_edge(c, H8SX_OBS_EDGE_JUMP, insn_pc, c->pc, 0u, 0u, 1);
#endif
        }
        return H8SX_OK;
    }

    case 0x59: /* JMP @ERn */
        c->pc = c->er[hi & 7u] & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_JUMP, insn_pc, c->pc, 0u, 0u, 0);
#endif
        return H8SX_OK;

    case 0x5a: { /* JMP @aa:24 */
        uint16_t w1 = fetch16(c);
        c->pc = (((uint32_t)b1 << 16) | (uint32_t)w1) & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_JUMP, insn_pc, c->pc, 0u, 0u, 0);
#endif
        return H8SX_OK;
    }

    case 0x5b: /* JMP @@aa:8 */
        c->pc = vec_read32(c, (uint32_t)b1) & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_JUMP, insn_pc, c->pc, 0u, 0u, 0);
#endif
        return H8SX_OK;

    case 0x5c: { /* BSR d:16 */
        int16_t disp = (int16_t)fetch16(c);
        uint32_t ret_pc = c->pc;
        push32(c, ret_pc);
        c->pc = (ret_pc + (uint32_t)(int32_t)disp) & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_CALL, insn_pc, c->pc, ret_pc, 0u, 0);
#endif
        return H8SX_OK;
    }

    case 0x5d: { /* JSR @ERn (capture target before push32 in case ERn == ER7) */
        uint32_t target = c->er[hi & 7u] & ADDR_MASK;
        uint32_t ret_pc = c->pc;
        push32(c, ret_pc);
        c->pc = target;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_CALL, insn_pc, target, ret_pc, 0u, 0);
#endif
        return H8SX_OK;
    }

    case 0x5e: { /* JSR @aa:24 */
        uint16_t w1 = fetch16(c);
        uint32_t ret_pc = c->pc;
        push32(c, ret_pc);
        c->pc = (((uint32_t)b1 << 16) | (uint32_t)w1) & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_CALL, insn_pc, c->pc, ret_pc, 0u, 0);
#endif
        return H8SX_OK;
    }

    case 0x5f: { /* JSR @@aa:8 */
        uint32_t ret_pc = c->pc;
        push32(c, ret_pc);
        c->pc = vec_read32(c, (uint32_t)b1) & ADDR_MASK;
#if !defined(__wasm__)
        obs_edge(c, H8SX_OBS_EDGE_CALL, insn_pc, c->pc, ret_pc, 0u, 0);
#endif
        return H8SX_OK;
    }

    /* 0x60..0x63, 0x67, 0x70..0x77: register bit operations */
    case 0x60: case 0x61: case 0x62: case 0x63: case 0x67:
    case 0x70: case 0x71: case 0x72: case 0x73:
    case 0x74: case 0x75: case 0x76: case 0x77: {
        uint8_t v = h8sx_get_r8(c, lo);
        int mod = 0;
        if (!exec_bitop_byte(c, b0, b1, &v, &mod)) {
            return fault_unimpl(c, insn_pc, w0);
        }
        if (mod) h8sx_set_r8(c, lo, v);
        return H8SX_OK;
    }

    case 0x64: { /* OR.W Rs, Rd */
        uint16_t r = (uint16_t)(h8sx_get_r16(c, lo) | h8sx_get_r16(c, hi));
        set_nz_v0_16(c, r);
        h8sx_set_r16(c, lo, r);
        return H8SX_OK;
    }

    case 0x65: { /* XOR.W Rs, Rd */
        uint16_t r = (uint16_t)(h8sx_get_r16(c, lo) ^ h8sx_get_r16(c, hi));
        set_nz_v0_16(c, r);
        h8sx_set_r16(c, lo, r);
        return H8SX_OK;
    }

    case 0x66: { /* AND.W Rs, Rd */
        uint16_t r = (uint16_t)(h8sx_get_r16(c, lo) & h8sx_get_r16(c, hi));
        set_nz_v0_16(c, r);
        h8sx_set_r16(c, lo, r);
        return H8SX_OK;
    }

    case 0x68: { /* MOV.B @ERs, Rd / Rs, @ERd */
        unsigned ra = hi & 7u;
        if ((hi & 8u) == 0u) {
            uint8_t v = h8sx_read8(c, c->er[ra]);
            set_nz_v0_8(c, v);
            h8sx_set_r8(c, lo, v);
        } else {
            uint8_t v = h8sx_get_r8(c, lo);
            set_nz_v0_8(c, v);
            h8sx_write8(c, c->er[ra], v);
        }
        return H8SX_OK;
    }

    case 0x69: { /* MOV.W @ERs, Rd / Rs, @ERd */
        unsigned ra = hi & 7u;
        if ((hi & 8u) == 0u) {
            uint16_t v = h8sx_read16(c, c->er[ra]);
            set_nz_v0_16(c, v);
            h8sx_set_r16(c, lo, v);
        } else {
            uint16_t v = h8sx_get_r16(c, lo);
            set_nz_v0_16(c, v);
            h8sx_write16(c, c->er[ra], v);
        }
        return H8SX_OK;
    }

    case 0x6a: { /* MOV.B @aa:16/@aa:32, MOVFPE/MOVTPE, H8SX 6a 10/18/30/38/15/35 mem ops */
        if (b1 == 0x15u || b1 == 0x35u) {
            uint32_t saddr = (b1 & 0x20u) ? (fetch32(c) & ADDR_MASK)
                                          : sext16_addr(fetch16(c));
            uint16_t w1 = fetch16(c);
            uint8_t dst_desc = (uint8_t)(w1 >> 8);
            uint8_t alu_op = (uint8_t)(w1 & 0xffu);
            uint32_t daddr = 0;
            int dpreg = -1;
            int32_t dpdelta = 0;
            uint8_t sv = h8sx_read8(c, saddr);
            uint8_t dv;
            if (!decode_h8sx_ea(c, dst_desc, 1u, &daddr, &dpreg, &dpdelta)) {
                return fault_unimpl(c, insn_pc, w0);
            }
            dv = h8sx_read8(c, daddr);
            switch (alu_op) {
            case 0x10u: h8sx_write8(c, daddr, alu_add8(c, dv, sv, 0u, 0)); break;
            case 0x20u: (void)alu_sub8(c, dv, sv, 0u, 0); break;
            case 0x30u: h8sx_write8(c, daddr, alu_sub8(c, dv, sv, 0u, 0)); break;
            case 0x40u: dv |= sv; set_nz_v0_8(c, dv); h8sx_write8(c, daddr, dv); break;
            case 0x50u: dv ^= sv; set_nz_v0_8(c, dv); h8sx_write8(c, daddr, dv); break;
            case 0x60u: dv &= sv; set_nz_v0_8(c, dv); h8sx_write8(c, daddr, dv); break;
            default: return fault_unimpl(c, insn_pc, w0);
            }
            apply_post(c, dpreg, dpdelta);
            return H8SX_OK;
        }
        if (b1 == 0x10u || b1 == 0x18u || b1 == 0x30u || b1 == 0x38u) {
            uint32_t addr = (b1 & 0x20u) ? (fetch32(c) & ADDR_MASK)
                                         : sext16_addr(fetch16(c));
            uint16_t op2 = fetch16(c);
            if (exec_mem_op2(c, addr, op2, (b1 & 0x08u) != 0u)) {
                return H8SX_OK;
            }
            return fault_unimpl(c, insn_pc, w0);
        }
        if (hi == 0x0u || hi == 0x2u || hi == 0x4u) {
            /* 6a 0r: mov.b @aa:16, Rd; 6a 2r: mov.b @aa:32, Rd; 6a 4r: movfpe @aa:16, Rd */
            uint32_t addr = (hi == 0x2u) ? (fetch32(c) & ADDR_MASK)
                                         : sext16_addr(fetch16(c));
            uint8_t v = h8sx_read8(c, addr);
            if (hi != 0x4u) set_nz_v0_8(c, v);
            h8sx_set_r8(c, lo, v);
            return H8SX_OK;
        }
        if (hi == 0x8u || hi == 0xau || hi == 0xcu) {
            /* 6a 8r: mov.b Rs, @aa:16; 6a ar: mov.b Rs, @aa:32; 6a cr: movtpe Rs, @aa:16 */
            uint32_t addr = (hi == 0xau) ? (fetch32(c) & ADDR_MASK)
                                         : sext16_addr(fetch16(c));
            uint8_t v = h8sx_get_r8(c, lo);
            if (hi != 0xcu) set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return H8SX_OK;
        }
        if (hi == 0xdu || hi == 0xfu) {
            /* 6a dn: mov.b #imm4, @aa:16; 6a fn: mov.b #imm4, @aa:32 */
            uint32_t addr = (hi == 0xfu) ? (fetch32(c) & ADDR_MASK)
                                         : sext16_addr(fetch16(c));
            uint8_t v = (uint8_t)lo;
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x6b: { /* MOV.W @aa:16/@aa:32 <-> Rd, H8SX 6b 15/35 mem-to-mem, 6b d/f #imm4 */
        if (b1 == 0x15u || b1 == 0x35u) {
            uint32_t saddr = (b1 & 0x20u) ? (fetch32(c) & ADDR_MASK)
                                          : sext16_addr(fetch16(c));
            uint16_t w1 = fetch16(c);
            uint8_t dst_desc = (uint8_t)(w1 >> 8);
            uint8_t alu_op = (uint8_t)(w1 & 0xffu);
            uint32_t daddr = 0;
            int dpreg = -1;
            int32_t dpdelta = 0;
            uint16_t sv = h8sx_read16(c, saddr);
            uint16_t dv;
            if (!decode_h8sx_ea(c, dst_desc, 2u, &daddr, &dpreg, &dpdelta)) {
                return fault_unimpl(c, insn_pc, w0);
            }
            dv = h8sx_read16(c, daddr);
            switch (alu_op) {
            case 0x10u: h8sx_write16(c, daddr, alu_add16(c, dv, sv, 0u, 0)); break;
            case 0x20u: (void)alu_sub16(c, dv, sv, 0u, 0); break;
            case 0x30u: h8sx_write16(c, daddr, alu_sub16(c, dv, sv, 0u, 0)); break;
            case 0x40u: dv |= sv; set_nz_v0_16(c, dv); h8sx_write16(c, daddr, dv); break;
            case 0x50u: dv ^= sv; set_nz_v0_16(c, dv); h8sx_write16(c, daddr, dv); break;
            case 0x60u: dv &= sv; set_nz_v0_16(c, dv); h8sx_write16(c, daddr, dv); break;
            default: return fault_unimpl(c, insn_pc, w0);
            }
            apply_post(c, dpreg, dpdelta);
            return H8SX_OK;
        }
        if (hi == 0x0u || hi == 0x2u) {
            uint32_t addr = (hi == 0x2u) ? (fetch32(c) & ADDR_MASK)
                                         : sext16_addr(fetch16(c));
            uint16_t v = h8sx_read16(c, addr);
            set_nz_v0_16(c, v);
            h8sx_set_r16(c, lo, v);
            return H8SX_OK;
        }
        if (hi == 0x8u || hi == 0xau) {
            uint32_t addr = (hi == 0xau) ? (fetch32(c) & ADDR_MASK)
                                         : sext16_addr(fetch16(c));
            uint16_t v = h8sx_get_r16(c, lo);
            set_nz_v0_16(c, v);
            h8sx_write16(c, addr, v);
            return H8SX_OK;
        }
        if (hi == 0xdu || hi == 0xfu) {
            /* 6b dn: mov.w #imm4, @aa:16; 6b fn: mov.w #imm4, @aa:32 */
            uint32_t addr = (hi == 0xfu) ? (fetch32(c) & ADDR_MASK)
                                         : sext16_addr(fetch16(c));
            uint16_t v = (uint16_t)lo;
            set_nz_v0_16(c, v);
            h8sx_write16(c, addr, v);
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x6c: { /* MOV.B @ERs+, Rd / Rs, @-ERd */
        unsigned ra = hi & 7u;
        if ((hi & 8u) == 0u) {
            uint8_t v = h8sx_read8(c, c->er[ra]);
            c->er[ra] += 1u;
            set_nz_v0_8(c, v);
            h8sx_set_r8(c, lo, v);
        } else {
            c->er[ra] -= 1u;
            {
                uint8_t v = h8sx_get_r8(c, lo);
                set_nz_v0_8(c, v);
                h8sx_write8(c, c->er[ra], v);
            }
        }
        return H8SX_OK;
    }

    case 0x6d: { /* MOV.W @ERs+, Rd / Rs, @-ERd */
        unsigned ra = hi & 7u;
        if ((hi & 8u) == 0u) {
            uint16_t v = h8sx_read16(c, c->er[ra]);
            c->er[ra] += 2u;
            set_nz_v0_16(c, v);
            h8sx_set_r16(c, lo, v);
        } else {
            c->er[ra] -= 2u;
            {
                uint16_t v = h8sx_get_r16(c, lo);
                set_nz_v0_16(c, v);
                h8sx_write16(c, c->er[ra], v);
            }
        }
        return H8SX_OK;
    }

    case 0x6e: { /* MOV.B @(d:16, ERs), Rd / Rs, @(d:16, ERd) */
        unsigned ra = hi & 7u;
        uint32_t addr = (c->er[ra] + (uint32_t)(int32_t)(int16_t)fetch16(c)) & ADDR_MASK;
        if ((hi & 8u) == 0u) {
            uint8_t v = h8sx_read8(c, addr);
            set_nz_v0_8(c, v);
            h8sx_set_r8(c, lo, v);
        } else {
            uint8_t v = h8sx_get_r8(c, lo);
            set_nz_v0_8(c, v);
            h8sx_write8(c, addr, v);
        }
        return H8SX_OK;
    }

    case 0x6f: { /* MOV.W @(d:16, ERs), Rd / Rs, @(d:16, ERd) */
        unsigned ra = hi & 7u;
        uint32_t addr = (c->er[ra] + (uint32_t)(int32_t)(int16_t)fetch16(c)) & ADDR_MASK;
        if ((hi & 8u) == 0u) {
            uint16_t v = h8sx_read16(c, addr);
            set_nz_v0_16(c, v);
            h8sx_set_r16(c, lo, v);
        } else {
            uint16_t v = h8sx_get_r16(c, lo);
            set_nz_v0_16(c, v);
            h8sx_write16(c, addr, v);
        }
        return H8SX_OK;
    }

    case 0x78: { /* @(d:32, ERn) MOV.B/MOV.W or H8SX MOVA prefix (78 <idx> 7a <8..d>) */
        uint16_t w1 = fetch16(c);
        uint8_t op = (uint8_t)(w1 >> 8);
        uint8_t arg = (uint8_t)(w1 & 0xffu);
        uint32_t base = c->er[hi & 7u];
        if ((op == 0x6au || op == 0x6bu) && (lo == 1u || lo == 2u)) {
            unsigned scale = op == 0x6au ? 1u : (hi & 8u) ? 4u : 2u;
            base = (base & (lo == 1u ? 0xffu : 0xffffu)) * scale;
        }
        if (op == 0x6au) {
            /* mov.b @(d:32, ERs), Rd / Rs, @(d:32, ERd) */
            uint32_t addr = (base + fetch32(c)) & ADDR_MASK;
            if ((arg & 0x80u) == 0u) {
                uint8_t v = h8sx_read8(c, addr);
                set_nz_v0_8(c, v);
                h8sx_set_r8(c, arg & 0x0fu, v);
            } else {
                uint8_t v = h8sx_get_r8(c, arg & 0x0fu);
                set_nz_v0_8(c, v);
                h8sx_write8(c, addr, v);
            }
            return H8SX_OK;
        }
        if (op == 0x6bu) {
            /* 78 (0..7)0 6b: mov.w @(d:32, ERs), Rd / Rs, @(d:32, ERd)
             * 78 (8..f)0 6b: H8SX mov.l @(d:32, ERs), ERd / ERs, @(d:32, ERd) */
            uint32_t addr = (base + fetch32(c)) & ADDR_MASK;
            if ((hi & 8u) != 0u) {
                unsigned r32 = arg & 7u;
                if ((arg & 0x80u) == 0u) {
                    uint32_t v = h8sx_read32(c, addr);
                    set_nz_v0_32(c, v);
                    c->er[r32] = v;
                } else {
                    uint32_t v = c->er[r32];
                    set_nz_v0_32(c, v);
                    h8sx_write32(c, addr, v);
                }
            } else {
                if ((arg & 0x80u) == 0u) {
                    uint16_t v = h8sx_read16(c, addr);
                    set_nz_v0_16(c, v);
                    h8sx_set_r16(c, arg & 0x0fu, v);
                } else {
                    uint16_t v = h8sx_get_r16(c, arg & 0x0fu);
                    set_nz_v0_16(c, v);
                    h8sx_write16(c, addr, v);
                }
            }
            return H8SX_OK;
        }
        if (op == 0x7au && (arg >= 0x80u && arg < 0xe0u)) {
            /* H8SX MOVA/(b|w|l).l @(disp16|32, idx.{b|w}), ERd:
             *   w0 = 78 <idx_reg><sz_bit: 8=byte, 9=word> (hi = idx_reg, lo bit 0 = 0:.b / 1:.w)
             *   w1 = 7a <scale_disp><erd>
             *     arg bits 7..5: 4=b (<<0), 5=w (<<1), 6=l (<<2)
             *     arg bit 3: 0=disp32? Wait: from objdump:
             *       78 88 7a 89 12 34       mova/b.l @(0x1234:16, r0l.b), er1  (arg=0x89: bit3=1 -> disp16, rd=1)
             *       78 09 7a ba 12 34       mova/w.l @(0x1234:16, r0.w), er2   (arg=0xba: bit3=1 -> disp16, rd=2)
             *       78 39 7a d4 00 12 34 56 mova/l.l @(0x123456:32, r3.w), er4 (arg=0xd4: bit3=0 -> disp32, rd=4)
             */
            unsigned scale = ((arg >> 5) & 3u); /* 0=b, 1=w, 2=l */
            int is_disp16 = (arg & 0x08u) != 0u;
            unsigned rd = arg & 7u;
            uint32_t idx;
            uint32_t disp;
            if ((lo & 1u) == 0u) {
                idx = (uint32_t)h8sx_get_r8(c, hi);
            } else {
                idx = (uint32_t)h8sx_get_r16(c, hi);
            }
            disp = is_disp16 ? (uint32_t)(int32_t)(int16_t)fetch16(c) : fetch32(c);
            c->er[rd] = disp + (idx << scale);
            return H8SX_OK;
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x79: { /* 16-bit immediate ops (MOV/ADD/CMP/SUB/OR/XOR/AND #imm16, Rd) & H8SX 79 74 */
        if (b1 == 0x74u) {
            /* mov.w #imm16, dst_ea */
            uint16_t imm = fetch16(c);
            uint16_t ea_word = fetch16(c);
            uint32_t addr = 0;
            int preg = -1;
            int32_t pdelta = 0;
            if (!decode_h8sx_ea(c, (uint8_t)(ea_word >> 8), 2u, &addr, &preg, &pdelta)) {
                return fault_unimpl(c, insn_pc, w0);
            }
            set_nz_v0_16(c, imm);
            h8sx_write16(c, addr, imm);
            apply_post(c, preg, pdelta);
            return H8SX_OK;
        }
        uint16_t imm = fetch16(c);
        switch (hi) {
        case 0x0: set_nz_v0_16(c, imm); h8sx_set_r16(c, lo, imm); return H8SX_OK;
        case 0x1: h8sx_set_r16(c, lo, alu_add16(c, h8sx_get_r16(c, lo), imm, 0u, 0)); return H8SX_OK;
        case 0x2: (void)alu_sub16(c, h8sx_get_r16(c, lo), imm, 0u, 0); return H8SX_OK;
        case 0x3: h8sx_set_r16(c, lo, alu_sub16(c, h8sx_get_r16(c, lo), imm, 0u, 0)); return H8SX_OK;
        case 0x4: {
            uint16_t r = (uint16_t)(h8sx_get_r16(c, lo) | imm);
            set_nz_v0_16(c, r);
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        case 0x5: {
            uint16_t r = (uint16_t)(h8sx_get_r16(c, lo) ^ imm);
            set_nz_v0_16(c, r);
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        case 0x6: {
            uint16_t r = (uint16_t)(h8sx_get_r16(c, lo) & imm);
            set_nz_v0_16(c, r);
            h8sx_set_r16(c, lo, r);
            return H8SX_OK;
        }
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x7a: { /* 32-bit immediate ops & H8SX 7a 74 */
        if (b1 == 0x74u) {
            /* mov.l #imm32, dst_ea */
            uint32_t imm = fetch32(c);
            uint16_t ea_word = fetch16(c);
            uint32_t addr = 0;
            int preg = -1;
            int32_t pdelta = 0;
            if (!decode_h8sx_ea(c, (uint8_t)(ea_word >> 8), 4u, &addr, &preg, &pdelta)) {
                return fault_unimpl(c, insn_pc, w0);
            }
            set_nz_v0_32(c, imm);
            h8sx_write32(c, addr, imm);
            apply_post(c, preg, pdelta);
            return H8SX_OK;
        }
        if (hi <= 0x6u) {
            uint32_t imm = (lo & 8u) ? (uint32_t)fetch16(c) : fetch32(c);
            unsigned rd = lo & 7u;
            switch (hi) {
            case 0x0: set_nz_v0_32(c, imm); c->er[rd] = imm; return H8SX_OK;
            case 0x1: c->er[rd] = alu_add32(c, c->er[rd], imm, 0u, 0); return H8SX_OK;
            case 0x2: (void)alu_sub32(c, c->er[rd], imm, 0u, 0); return H8SX_OK;
            case 0x3: c->er[rd] = alu_sub32(c, c->er[rd], imm, 0u, 0); return H8SX_OK;
            case 0x4: c->er[rd] |= imm; set_nz_v0_32(c, c->er[rd]); return H8SX_OK;
            case 0x5: c->er[rd] ^= imm; set_nz_v0_32(c, c->er[rd]); return H8SX_OK;
            case 0x6: c->er[rd] &= imm; set_nz_v0_32(c, c->er[rd]); return H8SX_OK;
            }
        }
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x7c: /* Bit ops on @ERd (read-only: BTST/BLD/BILD/BOR/BIOR/BXOR/BIXOR/BAND/BIAND) */
    case 0x7d: { /* Bit ops on @ERd (RMW: BSET/BNOT/BCLR/BST/BIST) */
        uint32_t addr = c->er[hi & 7u] & ADDR_MASK;
        uint16_t op2 = fetch16(c);
        if (exec_mem_op2(c, addr, op2, b0 == 0x7du)) return H8SX_OK;
        return fault_unimpl(c, insn_pc, w0);
    }

    case 0x7e: /* Bit ops on @aa:8 (read-only) */
    case 0x7f: { /* Bit ops on @aa:8 (RMW) */
        uint32_t addr = aa8_addr(c, b1);
        uint16_t op2 = fetch16(c);
        if (exec_mem_op2(c, addr, op2, b0 == 0x7fu)) return H8SX_OK;
        return fault_unimpl(c, insn_pc, w0);
    }

    /* 0x80..0x8f: ADD.B #imm8, Rd */
    case 0x80: case 0x81: case 0x82: case 0x83:
    case 0x84: case 0x85: case 0x86: case 0x87:
    case 0x88: case 0x89: case 0x8a: case 0x8b:
    case 0x8c: case 0x8d: case 0x8e: case 0x8f:
        h8sx_set_r8(c, b0 & 0x0fu, alu_add8(c, h8sx_get_r8(c, b0 & 0x0fu), b1, 0u, 0));
        return H8SX_OK;

    /* 0x90..0x9f: ADDX #imm8, Rd */
    case 0x90: case 0x91: case 0x92: case 0x93:
    case 0x94: case 0x95: case 0x96: case 0x97:
    case 0x98: case 0x99: case 0x9a: case 0x9b:
    case 0x9c: case 0x9d: case 0x9e: case 0x9f:
        h8sx_set_r8(c, b0 & 0x0fu, alu_add8(c, h8sx_get_r8(c, b0 & 0x0fu), b1,
                                            (c->ccr & H8SX_CCR_C) ? 1u : 0u, 1));
        return H8SX_OK;

    /* 0xa0..0xaf: CMP.B #imm8, Rd */
    case 0xa0: case 0xa1: case 0xa2: case 0xa3:
    case 0xa4: case 0xa5: case 0xa6: case 0xa7:
    case 0xa8: case 0xa9: case 0xaa: case 0xab:
    case 0xac: case 0xad: case 0xae: case 0xaf:
        (void)alu_sub8(c, h8sx_get_r8(c, b0 & 0x0fu), b1, 0u, 0);
        return H8SX_OK;

    /* 0xb0..0xbf: SUBX #imm8, Rd */
    case 0xb0: case 0xb1: case 0xb2: case 0xb3:
    case 0xb4: case 0xb5: case 0xb6: case 0xb7:
    case 0xb8: case 0xb9: case 0xba: case 0xbb:
    case 0xbc: case 0xbd: case 0xbe: case 0xbf:
        h8sx_set_r8(c, b0 & 0x0fu, alu_sub8(c, h8sx_get_r8(c, b0 & 0x0fu), b1,
                                            (c->ccr & H8SX_CCR_C) ? 1u : 0u, 1));
        return H8SX_OK;

    /* 0xc0..0xcf: OR.B #imm8, Rd */
    case 0xc0: case 0xc1: case 0xc2: case 0xc3:
    case 0xc4: case 0xc5: case 0xc6: case 0xc7:
    case 0xc8: case 0xc9: case 0xca: case 0xcb:
    case 0xcc: case 0xcd: case 0xce: case 0xcf: {
        uint8_t r = (uint8_t)(h8sx_get_r8(c, b0 & 0x0fu) | b1);
        set_nz_v0_8(c, r);
        h8sx_set_r8(c, b0 & 0x0fu, r);
        return H8SX_OK;
    }

    /* 0xd0..0xdf: XOR.B #imm8, Rd */
    case 0xd0: case 0xd1: case 0xd2: case 0xd3:
    case 0xd4: case 0xd5: case 0xd6: case 0xd7:
    case 0xd8: case 0xd9: case 0xda: case 0xdb:
    case 0xdc: case 0xdd: case 0xde: case 0xdf: {
        uint8_t r = (uint8_t)(h8sx_get_r8(c, b0 & 0x0fu) ^ b1);
        set_nz_v0_8(c, r);
        h8sx_set_r8(c, b0 & 0x0fu, r);
        return H8SX_OK;
    }

    /* 0xe0..0xef: AND.B #imm8, Rd */
    case 0xe0: case 0xe1: case 0xe2: case 0xe3:
    case 0xe4: case 0xe5: case 0xe6: case 0xe7:
    case 0xe8: case 0xe9: case 0xea: case 0xeb:
    case 0xec: case 0xed: case 0xee: case 0xef: {
        uint8_t r = (uint8_t)(h8sx_get_r8(c, b0 & 0x0fu) & b1);
        set_nz_v0_8(c, r);
        h8sx_set_r8(c, b0 & 0x0fu, r);
        return H8SX_OK;
    }

    /* 0xf0..0xff: MOV.B #imm8, Rd */
    case 0xf0: case 0xf1: case 0xf2: case 0xf3:
    case 0xf4: case 0xf5: case 0xf6: case 0xf7:
    case 0xf8: case 0xf9: case 0xfa: case 0xfb:
    case 0xfc: case 0xfd: case 0xfe: case 0xff:
        set_nz_v0_8(c, b1);
        h8sx_set_r8(c, b0 & 0x0fu, b1);
        return H8SX_OK;
    }

    return fault_unimpl(c, insn_pc, w0);
}

/* --- Public API --- */

void h8sx_init(struct h8sx_cpu *c, struct h8sx_bus bus)
{
    unsigned i;
    for (i = 0; i < 8u; ++i) c->er[i] = 0u;
    c->pc = 0u;
    c->vbr = 0u;
    c->sbr = 0xffffff00u;
    c->mach = 0u;
    c->macl = 0u;
    c->ccr = H8SX_CCR_I;
    c->exr = 0x07u;
    c->intm = 0u;
    c->sleeping = 0u;
    c->status = H8SX_OK;
    c->last_trapa = 0u;
    c->fault_pc = 0u;
    c->fault_word = 0u;
    c->cycles = 0u;
    c->insns = 0u;
    c->bus = bus;
#if !defined(__wasm__)
    c->exec_pc = 0u;
    c->in_delay_slot = 0u;
    c->irq_depth = 0u;
    c->fg_insns = 0u;
    c->irq_insns = 0u;
    c->observer = NULL;
#endif
}

void h8sx_reset(struct h8sx_cpu *c)
{
    unsigned i;
    for (i = 0; i < 8u; ++i) c->er[i] = 0u;
    c->vbr = 0u;
    c->sbr = 0xffffff00u;
    c->mach = 0u;
    c->macl = 0u;
    c->ccr = H8SX_CCR_I;
    c->exr = 0x07u;
    c->intm = 0u;
    c->sleeping = 0u;
    c->status = H8SX_OK;
    c->fault_pc = 0u;
    c->fault_word = 0u;
#if !defined(__wasm__)
    c->exec_pc = 0u;
    c->in_delay_slot = 0u;
    c->irq_depth = 0u;
#endif
    c->pc = vec_read32(c, 0u) & ADDR_MASK;
}

int h8sx_step(struct h8sx_cpu *c)
{
    if (c->status == H8SX_FAULT_WDT) return c->status;
    if (c->sleeping) {
        c->cycles += 2u;
        return H8SX_SLEEP;
    }
    /* A bus callback can expire the watchdog even when the instruction
     * itself succeeds. Do not let the next instruction mask that fault. */
    int result = exec_one(c, 0);
    return c->status == H8SX_FAULT_WDT ? c->status : result;
}

uint64_t h8sx_run(struct h8sx_cpu *c, uint64_t max_insns)
{
    uint64_t done = 0u;
    while (done < max_insns) {
        int st = h8sx_step(c);
        done++;
        if (st != H8SX_OK) {
            break;
        }
    }
    return done;
}

int h8sx_irq(struct h8sx_cpu *c, uint8_t vector_num, uint8_t priority)
{
    if (c->status != H8SX_OK && c->status != H8SX_SLEEP) {
        return 0;
    }
    if (priority < 8u) {
        if (c->intm == 2u) {
            if (priority <= (c->exr & H8SX_EXR_I_MASK)) {
                return 0;
            }
        } else {
            if ((c->ccr & H8SX_CCR_I) != 0u) {
                return 0;
            }
        }
    }

    {
        uint32_t pre_pc = c->pc;
#if !defined(__wasm__)
        c->exec_pc = pre_pc;
        c->in_delay_slot = 0u;
#endif
        c->sleeping = 0u;
        exc_push32(c, ((uint32_t)c->ccr << 24) | (pre_pc & ADDR_MASK));
        if (c->intm == 2u) {
            exc_push16(c, (uint16_t)((uint16_t)c->exr << 8));
            c->exr = (uint8_t)((c->exr & (uint8_t)~(H8SX_EXR_T | H8SX_EXR_I_MASK))
                               | (priority > 7u ? 7u : priority));
        } else {
            c->ccr |= H8SX_CCR_I;
        }
        c->pc = vec_read32(c, (c->vbr + (uint32_t)vector_num * 4u) & ADDR_MASK) & ADDR_MASK;
        c->status = H8SX_OK;
        c->cycles += 12u;
#if !defined(__wasm__)
        c->irq_depth++;
        obs_edge(c, H8SX_OBS_EDGE_IRQ, pre_pc, c->pc, (uint32_t)vector_num, (uint16_t)priority, 0);
#endif
    }
    return 1;
}
