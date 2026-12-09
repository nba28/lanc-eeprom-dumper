# lanc-eeprom-dumper

Back up the adjustment EEPROM of a Sony camcorder over its LANC jack, using an Arduino
(or similar board) as Sony's RM-95 service remote. **Read-only:** the firmware cannot
store anything to the camera, and by default it cannot change any value at all.

**Tested on hardware:** a DCR-TRV950 (Japanese model) with an STM32F4 Discovery board.
Dumps made with this code match, byte for byte, a backup made earlier with separate
firmware. **Compiles cleanly** for Arduino Uno, Nano, Leonardo/Pro Micro, Mega, Raspberry
Pi Pico (RP2040), ESP32 and ESP32-S3, but not yet tried on those boards with a camera:
reports welcome.

The RM-95 service mode is common to Sony camcorders of that era; the page layout used here
comes from the DCR-TRV940/TRV950 service manual.

## Why it is safe to run on your camera

All of the safety is in the board's firmware ([`gate.h`](firmware/lanc_dumper/gate.h)), so
no bug in the PC script can get around it.

- The firmware knows exactly these commands, all in service mode (byte 0 = FF):
  - FF00, read: shows the current page, address and data, and changes nothing
  - FF67 / FF65, page + / -
  - FF38 / FF36, address + / -

  Everything else is refused, including STORE (FF32), data + / - (except the optional
  switch below) and all normal remote buttons. There is no code to store anything to the
  camera.
- Address + / - only goes out when the camera has just confirmed, with two identical
  replies, that it is on page 0, 8 or A-F. Those codes are one bit away from data - and
  STORE, and on the RAM pages 2, 3, 5, 6 and 7 a data change takes effect at once. On
  every other page, the firmware only sends page + / - and FF00.
- Every command is read back from the line while it is being sent. A mismatch (bad
  wiring, or another device on the line) stops it at once ("COLLISION").
- After any command that can move the cursor, the firmware forgets the position until
  the camera confirms the new one.
- **Optional, off by default:** `ALLOW_PAGE_SELECT = 1` in the sketch also allows the
  page-select switch at page 0, address 10. Setting it to 01 makes pages B/E/F show
  1B/1E/1F, which are three more EEPROM pages. It is a switch in RAM, not stored data:
  it can only step between 00 and 01, and only from a value the camera has just shown
  twice. `dump-ext` sets it back to 00 and confirms that, even if the dump fails.
- If the firmware ever hangs, the chip's watchdog (AVR, STM32, RP2040) resets it, and a
  reset turns the pin back into an input, which releases the line. The firmware also
  releases the line on every exit path from the frame code.

The rules have tests on the PC: `tests/test_gate.c` for the firmware gate, and
`lancdump.py selftest` for the script against a simulated camera with live pages and
line noise.

## What you need

- A board that runs Arduino sketches. Its LANC pin must tolerate 5 V:

  | Board | LANC pin | Wiring |
  |---|---|---|
  | Uno, Nano, Leonardo, Mega, 5 V Pro Micro (AVR) | D2 | direct |
  | STM32 boards: Blue/Black Pill (stm32duino) | a 5 V tolerant (FT) pin, set `LANC_PIN` | direct |
  | STM32F4 Discovery | PD1 (default for that board) | direct |
  | Raspberry Pi Pico (RP2040) | GP2 (default) | **through a BSS138 level shifter** |
  | ESP32, ESP32-S3 | GPIO 4 (default) | **through a BSS138 level shifter** |
  | 3.3 V Pro Micro and other 3.3 V-only boards | set `LANC_PIN` | **through a BSS138 level shifter** |

- A LANC cable: a 2.5 mm **3-pole** (stereo) plug and two wires (see below).
- A computer with Python 3.8 or newer (Windows, macOS or Linux).

## Make the LANC cable

LANC uses a 2.5 mm stereo jack (the small one, not the 3.5 mm headphone size):

```
   tip    ring    sleeve
   ___    ____   ________________
  |___|==|____|==|________________|====  cable
  data   camera   ground
         5-8 V
```

**Parts:** a 2.5 mm 3-pole plug with solder lugs, or any 2.5 mm stereo cable you can cut,
plus two jumper wires with the right ends for your board (female for header pins, male for
an Uno's sockets). For boards wired directly (5 V AVR, STM32), also a **5.1 V Zener diode**
(e.g. 1N4733A or BZX55C5V1), see below.

**Solder-type plug:**
1. Unscrew the plug's handle and **slide it onto the wires first**.
2. Find the lugs with a multimeter on continuity. The **tip lug** beeps to the very end of
   the pin, the **sleeve lug** to the long part nearest the handle (usually the big lug with
   the strain-relief tabs), and the **ring lug** to the band in between.
3. Strip about 3-4 mm of each wire, twist the strands and tin them. Solder one wire to the
   tip lug (data) and one to the sleeve lug (ground). **Leave the ring lug empty.** It
   carries the camera's own supply and must not touch anything.
4. Keep the joints small, fold the wires inward, and crimp the strain-relief tabs over the
   insulation. Use bare wire here, not jumper pin housings, or the handle won't fit.
5. **Check before you close it**, measuring from the plug's metal, not from the lugs:
   - tip of the plug to the data wire's end: beeps
   - sleeve of the plug to the ground wire's end: beeps
   - data to ground, tip to ring, sleeve to ring: **no beep**
   - hold the probes on tip to data and wiggle and twist the plug: the beep must stay
     steady. Cheap plugs can have a bad internal contact between a lug and its pin, and an
     intermittent tip shows up later as COLLISION or NOLANC errors.
6. Screw the handle on and repeat the wiggle test.

**Cut cable instead:** cut a 2.5 mm stereo cable, strip the three wires, and find which
one goes to the tip and which to the sleeve with the continuity test. Insulate the ring's
wire on its own (heat-shrink or tape) so it can never touch a pin.

Label the data and ground wires, for example white = data and grey = ground. Avoid black
for any wire except ground.

### Wiring

| LANC plug | Board |
|---|---|
| tip (data) | `LANC_PIN` |
| sleeve (ground) | GND |
| ring (camera supply, 5-8 V) | **not connected** |

**Protect directly wired boards with a Zener diode.** Most camcorders signal at 5 V, but
the LANC spec allows up to 8 V, more than a 5 V Arduino pin can take. Put a 5.1 V Zener
diode between data and ground at the board end: the **band (cathode) to data**, the other
leg to GND. It only conducts above about 5 V, so it doesn't affect a normal camera.

For 3.3 V boards, use a BSS138 level-shifter module (the 4-channel I2C kind):
LV = 3.3 V, HV = the board's 5 V or VBUS pin, GND = GND, HV1 = plug tip, LV1 = `LANC_PIN`.
The module's MOSFET takes the camera's voltage, so no Zener is needed.

Before you connect the board, put the plug all the way into the camera's LANC jack (on
Japanese models it may be labeled コントロールL), switch the camera on, and measure data to
ground with the meter's black (COM) probe on ground. You should see a few volts, positive.
A meter shows less than 5 V because the line is constantly switching. Anything above about
6 V means the data wire is touching the ring: stop.

Then connect ground first and data second, with the board plugged into the computer.
The board's built-in LED blinks about twice a second while it receives LANC frames, and
stays dark when there is no signal.

## Flash the firmware

Open `firmware/lanc_dumper/lanc_dumper.ino` in the Arduino IDE (or use `arduino-cli`).
Set `LANC_PIN` if your board needs a different pin, and leave `ALLOW_PAGE_SELECT` at 0
unless you want 1B/1E/1F as well.

## Dump

```
python3 -m pip install pyserial     # Windows: type "py" instead of "python3" throughout
python3 host/lancdump.py info       # "INFO lanc-dumper v1 pagesel=off"
python3 host/lancdump.py monitor    # wiring test: frames scroll by, nothing is sent (Ctrl-C)
python3 host/lancdump.py read       # first service command: the camera should answer
python3 host/lancdump.py dump       # pages 8, A-F, two passes compared (~12 min)
```

- Use the camera's AC adapter, or a fully charged battery, in **VTR/PLAY** mode. On
  battery, CAMERA mode may switch itself off after a few minutes.
- Don't press camera buttons while it runs. The screen may flicker briefly while the
  dump moves between pages, which is normal.
- If more than one USB serial port is present, add `--port COM5` or
  `--port /dev/ttyUSB0`.
- A dropped frame (noise, a wiggled plug) is retried automatically. If the cable is really
  out or the camera switches off, the script stops with NOLANC. Just start it again.
- Results go to `./dumps/`: `eeprom-<date>.bin` (4096 bytes, byte = page × 256 + address,
  non-EEPROM pages are zeros), a readable `.txt`, and a raw log.
- A cell that never reads the same twice is listed as UNSTABLE in the `.txt`.
- When you're done, switch the camera off and on. Its normal operation is unchanged.

Optional (needs `ALLOW_PAGE_SELECT = 1`):
```
python3 host/lancdump.py dump-ext   # 1B/1E/1F (~5 min), sets 0:10 back to 00 afterwards
python3 host/lancdump.py pagesel 0  # only if dump-ext was cut off
```

Compare two dumps: `python3 host/lancdump.py diff a.bin b.bin`.

## Sharing a dump

Send the `.bin` and `.txt` files together with the exact model and region from the label
on the bottom (for example DCR-TRV950, US model). The EEPROM holds the camera's factory
calibration. It may also hold the serial number and usage counters, so only share it with
people you trust.

**Wanted:** dumps from non-Japanese DCR-TRV950 and DCR-TRV940 cameras (US, Canadian or
JE tourist models). Please open an issue.

## Camera memory map (DCR-TRV940/TRV950 service manual, section 6)

| Page | What it is | In the dump |
|---|---|---|
| 8, A, B, C, D, E, F | EEPROM: adjustment data | yes (`dump`) |
| 1B, 1E, 1F | EEPROM, visible as B/E/F while 0:10 = 01 | yes (`dump-ext`) |
| 0 | switches (0:01 write enable, 0:10 page select) | no |
| 1 | live sensor readout (address + / - does nothing) | no |
| 2, 3, 5, 6, 7 | command registers, live values | no: only paged past, never changed |
| 4, 9 | undocumented | no |

## Credits

- [Novgorod/LANC-USB-GUI](https://github.com/Novgorod/LANC-USB-GUI) (GPL-3.0), an open
  RM-95-style service remote for PC with an Arduino Nano Every and a LabVIEW GUI. Its
  command table confirmed the service-mode codes used here, and its README is the source
  of the Zener-diode advice. This project is a separate implementation, and no code from
  it was copied.
- The LANC protocol description at [boehmel.de/lanc.htm](http://www.boehmel.de/lanc.htm).
- Sony's DCR-TRV940/TRV950 service manual (section 6, adjustments) for the RM-95 key
  functions and the page map. The manual is not included here.

## License

MIT. See [LICENSE](LICENSE). Use at your own risk: no warranty, and not affiliated with
Sony.
