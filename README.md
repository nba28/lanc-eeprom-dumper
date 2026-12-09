# lanc-eeprom-dumper

Back up the adjustment EEPROM of a Sony camcorder over its LANC jack, using an Arduino
(or similar board) as Sony's RM-95 service remote. **Read-only:** the firmware cannot
store anything to the camera.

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
  (0, 8, A-F), since those codes are one bit away from data change and STORE.
- Every sent bit is read back; a mismatch stops at once ("COLLISION").
- A watchdog reset releases the line if the firmware ever hangs.
- Optional, off by default: `ALLOW_PAGE_SELECT = 1` allows toggling the RAM switch at
  0:10 (00 ↔ 01) to reach EEPROM pages 1B/1E/1F. `dump-ext` always sets it back.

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

## Flash and dump

Open `firmware/lanc_dumper/lanc_dumper.ino` in the Arduino IDE, set `LANC_PIN` if needed,
and upload. Then:

```
python3 -m pip install pyserial
python3 host/lancdump.py info       # check the board answers
python3 host/lancdump.py monitor    # wiring test, sends nothing (Ctrl-C)
python3 host/lancdump.py dump       # pages 8, A-F, two passes compared (~12 min)
python3 host/lancdump.py dump-ext   # 1B/1E/1F, needs ALLOW_PAGE_SELECT = 1
python3 host/lancdump.py pagesel 0  # only if dump-ext was cut off
python3 host/lancdump.py diff a.bin b.bin
```

Run the camera on AC power in VTR/PLAY mode and don't touch it during the dump. Add
`--port ...` if there are several serial ports. Results go to `./dumps/`: a 4096-byte
`.bin` (byte = page × 256 + address), a readable `.txt` and a raw log. Power-cycle the
camera when done.

## Memory map (DCR-TRV940/TRV950 service manual, section 6)

| Page | Contents | Dumped |
|---|---|---|
| 8, A-F | EEPROM: adjustment data | `dump` |
| 1B, 1E, 1F | EEPROM, shown as B/E/F while 0:10 = 01 | `dump-ext` |
| 0, 1, 2-7, 9 | switches, live values, registers | no |

## Sharing a dump

Send the `.bin` and `.txt` with the exact model and region. The EEPROM may hold the
serial number, so share it only with people you trust.

**Wanted:** dumps from US, Canadian or general-export (E) DCR-TRV950s; TRV940s and PAL TRV950Es help too. Please [open an issue](../../issues/new?template=eeprom-dump.yml).

## Credits

- [Novgorod/LANC-USB-GUI](https://github.com/Novgorod/LANC-USB-GUI): its command table
  confirmed the service codes, and it is the source of the Zener advice. No code copied.
- [boehmel.de/lanc.htm](http://www.boehmel.de/lanc.htm) for the LANC protocol.
- Sony's DCR-TRV940/TRV950 service manual (not included).

## License

MIT. See [LICENSE](LICENSE). Use at your own risk; not affiliated with Sony.
