#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "ft891_board.h"

/* Minimal sleeping H8SX stub for PANEL MCU so MAIN SCI5 <-> panel_sci4 FIFOs
 * remain wired via pump_wires() while stock PANEL firmware stays completely idle. */
static void load_sleeping_panel_stub(struct ft891_board *b)
{
    uint8_t stub[0x408];
    memset(stub, 0, sizeof(stub));
    /* Reset vector -> 0x00000400 */
    stub[0] = 0x00u;
    stub[1] = 0x00u;
    stub[2] = 0x04u;
    stub[3] = 0x00u;
    /* 0x400: sleep (01 80), bra -4 (40 fc) */
    stub[0x400] = 0x01u;
    stub[0x401] = 0x80u;
    stub[0x402] = 0x40u;
    stub[0x403] = 0xfcu;
    ft891_board_load_panel_flash(b, stub, sizeof(stub));
}

struct ft891_board *sim_create(const uint8_t *main_bin, size_t main_len)
{
    struct ft891_board *b = (struct ft891_board *)calloc(1u, sizeof(*b));
    if (b == NULL) {
        return NULL;
    }
    ft891_board_init(b);
    ft891_board_load_main_flash(b, main_bin, main_len);
    load_sleeping_panel_stub(b);
    ft891_board_reset(b);
    /* Release PANEL SCI4 from module-stop (MSTPB12 at 0xfffdca bit 4) so pump_wires()
     * transfers bytes between MAIN SCI5 and panel_sci4 FIFOs while PANEL CPU sleeps. */
    b->panel_mcu.io[0xfffdcau - FT891_IO_BASE] &= (uint8_t)~0x10u;
    return b;
}

void sim_destroy(struct ft891_board *b)
{
    free(b);
}

int sim_step_ms(struct ft891_board *b, uint32_t ms)
{
    return ft891_board_step_ms(b, ms);
}

/* Read bytes transmitted by MAIN SCI5 (landed in panel_sci4.rx_fifo).
 * Note: ft891_board.c pushes at `tail` and pops from `head`. */
size_t sim_panel_read(struct ft891_board *b, uint8_t *out, size_t max_len)
{
    size_t n = 0u;
    while (n < max_len && b->panel_sci4.rx_count > 0u) {
        out[n++] = b->panel_sci4.rx_fifo[b->panel_sci4.rx_head];
        b->panel_sci4.rx_head = (uint16_t)((b->panel_sci4.rx_head + 1u) % FT891_SCI_FIFO_SIZE);
        b->panel_sci4.rx_count--;
    }
    return n;
}

/* Write bytes from a custom head toward MAIN SCI5 (via panel_sci4.tx_fifo). */
size_t sim_panel_write(struct ft891_board *b, const uint8_t *data, size_t len)
{
    size_t n = 0u;
    while (n < len && b->panel_sci4.tx_count < FT891_SCI_FIFO_SIZE) {
        b->panel_sci4.tx_fifo[b->panel_sci4.tx_tail] = data[n++];
        b->panel_sci4.tx_tail = (uint16_t)((b->panel_sci4.tx_tail + 1u) % FT891_SCI_FIFO_SIZE);
        b->panel_sci4.tx_count++;
    }
    return n;
}

size_t sim_cat_write(struct ft891_board *b, const uint8_t *data, size_t len)
{
    return ft891_board_cat_write(b, data, len);
}

size_t sim_cat_read(struct ft891_board *b, uint8_t *out, size_t max_len)
{
    return ft891_board_cat_read(b, out, max_len);
}

void sim_set_power_key(struct ft891_board *b, int pressed)
{
    ft891_board_set_key(b, FT891_KEY_POWER, pressed);
}

void sim_set_ptt(struct ft891_board *b, int mic_ptt)
{
    ft891_board_set_ptt(b, mic_ptt, 0);
}

void sim_set_meters(struct ft891_board *b,
                    uint8_t smeter_raw,
                    uint8_t vdd_adc,
                    uint8_t fwd_power_adc,
                    uint8_t rev_power_adc,
                    uint8_t alc_adc,
                    uint8_t id_adc,
                    uint8_t tx_comp_raw)
{
    ft891_board_set_meters(b, smeter_raw, vdd_adc, fwd_power_adc, rev_power_adc,
                           alc_adc, id_adc, tx_comp_raw);
}

void sim_set_rf_scope(struct ft891_board *b, int enabled)
{
    ft891_board_set_rf_scope(b, enabled);
}

uint8_t sim_read_main_ram(const struct ft891_board *b, uint32_t addr)
{
    return ft891_board_read_main_ram(b, addr);
}

int sim_panel_powered(const struct ft891_board *b)
{
    /* MAIN PH6 (0xfffba4 bit 6) is PON; panel_sci5_init enables SCI5 RX (SCR bit 4). */
    return ((b->main_mcu.io[0xfffba4u - FT891_IO_BASE] & 0x40u) != 0u
            && (b->main_sci5.scr & 0x10u) != 0u) ? 1 : 0;
}
