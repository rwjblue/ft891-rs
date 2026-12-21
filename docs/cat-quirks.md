# FT-891 Stock `MAIN 01-10` CAT Quirks & Manual Divergences

Every item below has been verified against stock `MAIN 01-10` firmware in `ft891-radiosim`
and cross-checked with [`ft-891-firmware-study/docs/cat.md`](https://github.com/rwjblue/ft-891-firmware-study/blob/main/docs/cat.md).
Keep these in mind when writing CAT clients, `rigctld` bridges, or Tier-2 custom-head macros.

## 1. Mode-dependent & menu-dependent behaviors

| Quirk | What happens on stock `MAIN 01-10` | Recommended client handling |
| --- | --- | --- |
| **Menu `11-07 SSB BFO = AUTO` (default)** | Sending `MD02;` (USB) while tuned below `10 MHz` (e.g., 40m `7.074 MHz`) resolves to **LSB** (`MD01;`) automatically unless `11-07` is changed from `AUTO` or you are at `>= 10 MHz`. | Set frequency (`FA`) *before* mode (`MD0`), or read `MD0;` back if exact sideband matters on `< 10 MHz`. |
| **Menu `08-12 DATA BFO = LSB` (default)** | On factory defaults / blank FRAM, `MD0C;` (`DATA-U`) can resolve to `DATA-L` (`MD08;`) depending on `08-12 DATA BFO`. | Check or configure Menu `08-12` (`EX0812`) when automating FT8/JS8Call/WSPR digital modes. |
| **CW keyer commands require CW mode** | Sending `KR1;` (`SetKeyer`), `BI1;` (`SetBreakIn`), or `SD...;` (`SetBreakInDelay`) outside CW mode returns `?;`. | Switch to `CatMode::Cwu` (`MD03;`) or `CatMode::Cwl` (`MD07;`) before sending `KR`/`BI`/`SD`. |
| **`DA` (Dimmer) rejects `00`** | The 1909-C CAT manual lists `00`–`15` for LCD/LED dimmers, but stock `MAIN 01-10` requires **`01`–`15`** for all four fields and returns `?;` for `00`. | `CatCommand::SetDimmer` enforces `1..=15` for all four fields. |
| **`PS1;` rejected while running** | While MAIN is already powered on, `PS;` always replies `PS1;`, `PS0;` powers off into standby, and `PS1;` returns `?;`. | Do not send `PS1;` as a keepalive to an already-running radio; use `ID;` or `PS;`. |

## 2. Undocumented & extended stock replies

- **`VERAH065H;` (`CatCommand::ReadVersions`):** Returns all three processor versions in one reply (`VER MV01-10 DSPxx-xx LCDxx-xx;`), including any custom BCD version sent by a `ft891-head` control head in `0xf0` (e.g. `LCD90-01`).
- **`ID0891;` (`CatCommand::Raw("ID0891")`):** Undocumented query returning `ID08910110;` (MAIN revision `01-10`), alongside standard `ID;` → `ID0650;`.
- **`IF;` and `OI;` `P7` mode field:** Emits all seven VFO/Memory states `0`–`6` (`0`=VFO, `1`=Mem, `2`=MT, `3`=QMB, `4`=QMB-MT, `5`=PMS, `6`=HOME), even though the manual omits `3`/`4`/`6` on `IF;`.
- **`MC` / `MR` 5 MHz & special channels:** Accepts `001`–`099`, `P1L`–`P9U`, `EMG`, **and** thirteen 5 MHz channels `501`–`513`.
- **`MT<ch3>;` read support:** Despite the summary table in the manual marking `MT` set-only, stock `MAIN 01-10` supports reading `MT<ch3>;` and replies with the 38-character record including the 12-character alpha tag.
- **`RI C;` (`CatCommand::ReadRadioInfoFlag('C')`):** Undocumented flag selector returning `RIC0;` / `RIC1;` for SPLIT status (matching `ST;`).
- **Framing & pacing:** Stock `SCI4` CAT uses **8N2** (`4800`/`9600`/`19200`/`38400` bps per Menu `05-06`). Set commands produce **no reply on success** and `?;` on error — wait briefly or follow with a Read query when verifying state changes.
