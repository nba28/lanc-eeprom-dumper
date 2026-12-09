# lanc-service-reader

Read a Sony camcorder's service memory over its LANC jack, using an Arduino (or similar
board) as Sony's RM-95 service remote:

- **back up the service-mode EEPROM** (factory calibration), verified by two passes
- **usage records:** drum hours, first power-on date, last condensation, error history
- **model info:** model name, i.LINK node ID, test-mode state
- **any cell** with `peek`, and `diff` two dumps

**Read-only:** the firmware cannot store anything to the camera, and the default
commands change nothing at all. Only `dump full` flips a page-select switch in RAM to
reach three more EEPROM pages, and always sets it back. Build with
`ALLOW_PAGE_SELECT = 0` to make even that impossible.

**Tested** on a DCR-TRV950 (Japanese model) with an STM32F4 Discovery board; dumps match
an earlier backup byte for byte. **Compiles** for Arduino Uno, Nano, Leonardo/Pro Micro,
Mega, Raspberry Pi Pico, ESP32 and ESP32-S3, but not yet tried with a camera on those:
reports welcome.

## Why it is safe

The safety lives in the firmware ([`gate.h`](firmware/lanc_dumper/gate.h)), not the PC
script:

- Only read (FF00), page + / - and address + / - are sent. STORE, data + / - and normal
  remote buttons are refused; there is no code to store anything.
- Address + / - is only sent once the camera has confirmed it is on a safe page
  (`ADDR_PAGES` in the sketch: page 0 and the EEPROM pages, 0, 8, A-F on the TRV950),
  since those codes are one bit away from data change and STORE. Other pages are read
  by setting the address on a safe page and then stepping only the page, if the camera
  keeps the address (checked; the DCR-TRV950 does not, it shows address 00).
- Every sent bit is read back; a mismatch stops at once ("COLLISION").
- A watchdog reset releases the line if the firmware ever hangs.
- `ALLOW_PAGE_SELECT = 1` (default) allows one RAM switch, 0:10, to step between 00 and
  01, only from a value the camera has just shown twice, and only when the PC asks
  (`dump full`). It shows EEPROM pages 1B/1E/1F in place of B/E/F; the script sets it
  back to 00 and confirms, even if the dump fails.

Tests: `tests/test_gate.c` (firmware gate) and `lancdump.py selftest` (script against a
simulated camera).

## What you need

- A board whose LANC pin tolerates 5 V, or a 3.3 V board plus a BSS138 level shifter:

  | Board | LANC pin | Wiring |
  |---|---|---|
  | Uno, Nano, Leonardo, Mega, 5 V Pro Micro | D2 | direct + Zener |
  | STM32 Blue/Black Pill | any 5 V tolerant pin, set `LANC_PIN` | direct + Zener |
  | STM32F4 Discovery | PD1 | direct + Zener |
  | Raspberry Pi Pico | GP2 | level shifter |
  | ESP32, ESP32-S3 | GPIO 4 | level shifter |

- A 2.5 mm **3-pole** (stereo) plug or cable, and for direct wiring a **5.1 V Zener
  diode** (e.g. 1N4733A).
- Python 3.8+ with `pyserial`.

## Wiring

| LANC plug | Board |
|---|---|
| tip (data) | `LANC_PIN` |
| sleeve (ground) | GND |
| ring (camera supply, 5-8 V) | **not connected, insulate it** |

- **Direct wiring:** Zener between data and GND, band (cathode) to data. LANC may run up
  to 8 V, more than a 5 V pin can take.
- **Level shifter:** LV = 3.3 V, HV = 5 V/VBUS, HV1 = plug tip, LV1 = `LANC_PIN`.

Before connecting the board, plug into the camera, switch it on, and measure data to
ground: a few volts positive is right; above ~6 V means data touches the ring, stop.
Connect ground first, then data. The board LED blinks while LANC frames arrive.

## Flash and run

Open `firmware/lanc_dumper/lanc_dumper.ino` in the Arduino IDE, set `LANC_PIN` if needed,
and upload. Then:

```
python3 -m pip install pyserial
python3 host/lancdump.py info       # check the board answers
python3 host/lancdump.py monitor    # wiring test, sends nothing (Ctrl-C)
python3 host/lancdump.py stats      # drum hours, dates, error history (~1 min)
python3 host/lancdump.py specs      # model name, i.LINK ID, test mode
python3 host/lancdump.py stats dumps/eeprom-….bin  # offline, from a saved dump
python3 host/lancdump.py peek 7 A7 3  # any cells: page, address, count
python3 host/lancdump.py dump       # EEPROM 8, A-F + usage records, changes nothing (~13 min)
python3 host/lancdump.py dump full  # also 1B/1E/1F via the page-select switch (~18 min)
python3 host/lancdump.py pagesel 0  # only if "dump full" was cut off
python3 host/lancdump.py diff a.bin b.bin
```

Run the camera on AC power in VTR/PLAY mode and don't touch it during the dump. Add
`--port ...` if there are several serial ports. Results go to `./dumps/`: a 4096-byte
`.bin` (byte = page × 256 + address) with a readable `.txt`, plus a raw log. `dump full`
adds `eeprom-1B1E1F-….bin`/`.txt` (1B/1E/1F at the place of B/E/F). Power-cycle the
camera when done.

Example `stats` output (from the simulator in `selftest`):

```
drum hours:           1234 h
first power-on:       2002-08-15
last condensation:    not recorded
error history:
   1st  C:21:00  condensation
  last  E:20:00  EEPROM data error
```

## Models

Addresses come from the model's service manual (section "Service mode"):

| Model | Profile | Status |
|---|---|---|
| DCR-TRV940/TRV940E/TRV950/TRV950E | `trv950` (default) | tested |

DCR-TRV940/TRV950 memory map:

| Page | Contents | Read by |
|---|---|---|
| 8, A-F | EEPROM: adjustment data | `dump` |
| 1B, 1E, 1F | EEPROM, shown as B/E/F while 0:10 = 01 | `dump full` |
| 7 | usage records (A7-A9 hours, B0-C6 errors, C8-CD dates) | `stats`, `dump`, see below |
| 0, 1, 2-6, 9 | switches, live values, registers | `peek` only |

**Usage records on the DCR-TRV950:** page 7 is a command-register page and the camera
resets the address when the page changes, so `stats` refuses there. Reading them means
moving the address on page 7 itself, as Sony's own service remote does: set
`ADDR_PAGES` to `0xFD81` in the sketch (adds page 7) for that one read, at your own risk, then
flash the default again. The firmware still never sends STORE, and checks every bit.

**Another model:** look up its EEPROM pages and service-mode records, set `ADDR_PAGES`
in the sketch (bit n = page n; only page 0 and EEPROM pages, never a register page),
and add an entry to `MODELS` in `lancdump.py`. `dump --pages 8,A-F` works without one.

## Sharing a dump

Send the `.bin` and `.txt` files (from `dump full` if you can) with the exact model and
region. The EEPROM holds the
camera's i.LINK ID (unique per camera), so share it only with people you trust.

**Wanted:** dumps from US, Canadian or general-export (E) DCR-TRV950s; TRV940s and PAL TRV950Es help too. Please [open an issue](../../issues/new?template=eeprom-dump.yml).

## Credits

- [Novgorod/LANC-USB-GUI](https://github.com/Novgorod/LANC-USB-GUI): its command table
  confirmed the service codes, and it is the source of the Zener advice. No code copied.
- [boehmel.de/lanc.htm](http://www.boehmel.de/lanc.htm) for the LANC protocol.
- Sony's DCR-TRV940/TRV950 service manual (not included).

## License

MIT. See [LICENSE](LICENSE). Use at your own risk; not affiliated with Sony.
