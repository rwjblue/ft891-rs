# FT-891 Hardware Interface & Bench Bring-Up Guide

> **Safety warning:** Every software protocol invariant in `ft891-rs` is verified against stock `MAIN 01-10` and `PANEL 01-01` firmware and executed live in H8SX CPU simulation (`RadioSim`), **not yet on a physical separation cable**. Always measure voltages with a multimeter/oscilloscope before connecting a 3.3 V MCU (ESP32, RP2040, STM32) to a physical FT-891.

## Three ways to connect

```mermaid
flowchart LR
  subgraph A["Mode A: Passive Wire Tap (zero risk)"]
    M1[MAIN SCI5] <-->|"115,200 8N2"| P1[Stock PANEL]
    M1 -.->|"10kΩ + level shift -> RX only"| E1[ESP32 / Pi / Laptop]
  end

  subgraph B["Mode B: Inline Enhancer Bridge"]
    M2[MAIN SCI5] <-->|"UART1 115,200 8N2"| E2[ESP32 Bridge]
    E2 <-->|"UART2 115,200 8N2"| P2[Stock PANEL]
  end

  subgraph C["Mode C: Full Custom Control Head"]
    M3[MAIN SCI5] <-->|"UART1 115,200 8N2"| E3[ESP32 Custom Head]
    M3 -.->|"Optional Rear CAT 38,400 8N2"| E3
  end
```

Start with **Mode A (Passive Tap)** first! You get real-time `0x20` VFO/meter/badges, `0x21` 151-bin spectrum scope, `0x31` LEDs, and `0x40` menus while the stock head still owns ACKs, power-on handshakes, and `[PWR/LOCK]`.

## Bench bring-up checklist (do before plugging in an ESP32)

1. **Probe idle logic levels on the separation cable** (with the stock head attached and powered on):
   - Measure idle-high voltage on `MAIN TXD` (`SCI5 TXD`) and `PANEL TXD` (`SCI4 TXD`).
   - ESP32 / RP2040 GPIOs are **3.3 V only (not 5 V tolerant)**. If idle high is ~5 V (or > 3.6 V), insert a fast unidirectional level shifter (e.g., `74LVC1T45` or `74AHCT125` + resistive divider on RX) plus `100 Ω`–`330 Ω` series protection resistors and TVS ESD diodes. Avoid slow I2C-style `BSS138` pull-up shifters if cable capacitance rounds off 115,200 bps edges.
2. **Capture a passive trace first** using `ft891-probe` (`examples/ft891-probe`) and a 3.3 V/5 V-safe USB-UART adapter configured for **115,200 baud, 8 data bits, no parity, 2 stop bits (`8N2`)**:
   - Confirm `0xf0` ready frame checksum, `0x70` startup splash, `0x20` operating frames, and `< 5 ms` ACK turnaround.
   - Verify `[PWR/LOCK]` pin idle voltage and active-low behavior (`MAIN Port 1 bit 3`, `IRQ3`).
3. **Verify `PON` (`MAIN PH6`) timing:**
   - Stock `MAIN 01-10` waits up to ~5 s after asserting `PON` for the head's `0xf0` frame, and its boot RX wait loop does **not** reset a wedged discard state if garbage arrives before `SCI5` init completes.
   - Keep head TX idle high until `PON` is asserted (sense `PON` via a voltage divider to a GPIO, or power the head MCU from the switched panel rail).
4. **Wire `[PWR/LOCK]` out-of-band (open-drain):**
   - `[PWR/LOCK]` does **not** travel over the UART. Drive it through an open-drain N-MOSFET (e.g., `2N7002` or optocoupler) so the MCU never drives voltage back into MAIN when the radio is in standby.
   - Short pulse (`< 1 s`) toggles dial `LOCK`; holding `>= 1 s` powers the radio off (or on from standby).
5. **Check supply rail current and HF RF hygiene:**
   - Measure the switched head supply rail voltage and available current before powering a large backlit TFT + ESP32 from the chassis; for high-draw TFTs, use an external low-noise regulator off the 13.8 V station bus with common ground.
   - **Keep ESP32 Wi-Fi and Bluetooth disabled** during HF operation (or add a physical RF-quiet switch), and snap a mix-31 ferrite bead onto the separation cable and display SPI ribbon.

## UART settings summary

| Link | Baud | Framing | Direction | Notes |
| --- | ---: | --- | --- | --- |
| MAIN `SCI5` ↔ Head | `115,200` | **8N2** | Bidirectional | `< 5 ms` ACK budget on every framed MAIN packet |
| MAIN `SCI5` update bridge | `19,200` | **8N2** | Bidirectional | Entered automatically if head is silent for 5 s at boot |
| MAIN `SCI4` rear CAT | `4,800`–`38,400` | **8N2** | Bidirectional | Menu `05-06 CAT RATE`; ideal for Tier-2 extra knobs/buttons |
