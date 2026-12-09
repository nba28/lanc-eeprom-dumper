#!/usr/bin/env python3
"""PC side of lanc_dumper: read a Sony camcorder's service-mode memory over LANC
(read-only): EEPROM backup, usage records (drum hours, error history), model info.

  python3 lancdump.py info              firmware version, page select, address pages
  python3 lancdump.py monitor           print every LANC frame (sends nothing)
  python3 lancdump.py read              current page:address:data
  python3 lancdump.py goto 8 10         move the service cursor to page 8, address 10
  python3 lancdump.py peek 7 A7 [N]     read N cells (default 1) from page:address on
  python3 lancdump.py stats [A.bin]     drum hours, first power-on, condensation, error history
  python3 lancdump.py specs [A.bin]     model name, i.LINK ID, test mode / page select state
                                        (with a dump file: offline, only what the dump holds)
  python3 lancdump.py dump              EEPROM pages 8, A-F plus the usage records (page 7),
                                        read twice and compared; changes nothing (~13 min)
  python3 lancdump.py dump full         the whole service-mode EEPROM: the above, then 1B/1E/1F
                                        (0:10 = 01, dump B/E/F, 0:10 back to 00) (~18 min)
  python3 lancdump.py dump-ext          only 1B/1E/1F (~5 min)
  python3 lancdump.py pagesel 0         put 0:10 back to 00 if dump-ext was cut off
  python3 lancdump.py diff A.bin B.bin  list the EEPROM bytes that differ between two dumps
  python3 lancdump.py selftest          run the logic against a fake camera (no hardware)

Options: --port PORT (default: the only USB serial port present)
         --model NAME (default trv950; see MODELS)   --pages 8,A-F (dump other pages)
Needs pyserial.
Files go to ./dumps/. Safety lives in the firmware (firmware/lanc_dumper/gate.h):
nothing this script sends can make the board STORE or change data outside 0:10.
"""
import glob, os, random, sys, time

READ, PAGE_UP, PAGE_DN, ADDR_UP, ADDR_DN = 'FF00', 'FF67', 'FF65', 'FF38', 'FF36'
DATA_UP, DATA_DN = 'FF34', 'FF30'   # firmware allows them only on 0:10, 00 <-> 01
NAV = {READ, PAGE_UP, PAGE_DN, ADDR_UP, ADDR_DN}

# Where things live, per model, from its service manual. Adding a model = adding an
# entry here plus ADDR_PAGES in the sketch (page 0 + its EEPROM pages).
# (page, address) of the first byte; diag = one (repaired by, block, detail) triplet each.
MECHA = {'10': 'loading did not finish (LOAD)', '11': 'loading did not finish (UNLOAD)',
         '20': 'T reel tape slack when unloading', '21': 'S reel winding fault (tape remaining)',
         '22': 'T reel fault', '23': 'S reel fault', '24': 'T reel fault',
         '30': 'capstan FG fault at start', '40': 'drum FG fault at start',
         '42': 'drum FG fault while running'}
MODELS = {
    'trv950': dict(
        name='DCR-TRV940/TRV940E/TRV950/TRV950E',
        # EEPROM: 8, A-F, plus 1B/1E/1F while 0:10 = 01. RAM: 0 switches, 1 live sensor
        # readout, 2/3/5/6/7 command registers, 4/9 undocumented.
        eeprom=(0x8, 0xA, 0xB, 0xC, 0xD, 0xE, 0xF), ext=(0xB, 0xE, 0xF), addr_pages=0xFD01,
        hours=(0x7, 0xA7), first_on=(0x7, 0xC8), condensation=(0x7, 0xCB),
        records=(0x7, 0xA7, 0xCD),   # all of the above; RAM, so `dump` reads it live
        diag=[(0x7, a) for a in (0xB0, 0xB4, 0xB8, 0xBC, 0xC0, 0xC4)],   # 1st..5th, last
        emergency=(0xC, 0xF4, 12), model_name=(0x8, 0x7A, 16), node_id=(0x8, 0x8C),
        test_mode=(0xD, 0x10), page_select=(0x0, 0x10),
        diag_codes={'C:04:00': 'non-standard battery', 'C:21:00': 'condensation',
                    'C:22:00': 'video head dirty', 'E:20:00': 'EEPROM data error',
                    'E:61:00': 'focus cannot initialize', 'E:61:10': 'zoom cannot initialize',
                    'E:62:00': 'SteadyShot pitch sensor', 'E:62:01': 'SteadyShot yaw sensor',
                    'E:91:01': 'flash charging fault',
                    **{f'C:31:{k}': v for k, v in MECHA.items()},
                    **{f'C:32:{k}': v + ' (cleared by power-cycling)' for k, v in MECHA.items()}}),
}
MODEL = MODELS['trv950']
OUT_DIR = os.path.join(os.getcwd(), 'dumps')


def mask_pages(mask):
    return {p for p in range(16) if mask >> p & 1}


def parse_pages(text):
    """"8,A-F" -> (8, 10, 11, 12, 13, 14, 15)"""
    pages = []
    for part in text.split(','):
        lo, _, hi = part.partition('-')
        pages += range(int(lo, 16), int(hi or lo, 16) + 1)
    if not pages or any(not 0 <= p < 16 for p in pages):
        raise ValueError(text)
    return tuple(pages)


class Port:
    """USB serial port (pyserial, so Windows, macOS and Linux)."""
    def __init__(self, path):
        import serial
        self.s = serial.Serial(path, 115200, timeout=0.05)
        self.buf = b''

    def write(self, s):
        self.s.write(s.encode())

    def readline(self, timeout=2.0):
        end = time.monotonic() + timeout
        while b'\n' not in self.buf:
            if time.monotonic() > end:
                return None
            self.buf += self.s.read(256)
        line, self.buf = self.buf.split(b'\n', 1)
        return line.decode(errors='replace').strip()


def find_port():
    from serial.tools import list_ports
    ports = [p.device for p in list_ports.comports() if p.vid is not None]   # USB ones only
    if len(ports) != 1:
        sys.exit(f'USB serial ports found: {ports or "none"}; pick one with --port')
    return ports[0]


class LancError(Exception):
    pass


def service(f):
    """(page, address, data) if the frame is a service-mode reply, else None."""
    return (f[4] >> 4, f[6], f[7]) if f[5] >> 4 == 0xF else None


def describe(f):
    s = service(f)
    if s:
        return f'service  page {s[0]:X}  addr {s[1]:02X}  data {s[2]:02X}'
    return f'status {f[4]:02X}  guide {f[5] >> 4:X}  {f[6]:02X} {f[7]:02X}'


class Lanc:
    def __init__(self, port, log=None):
        self.port, self.log = port, log
        self.reply = self.info_line = None
        self.addr_pages = mask_pages(MODEL['addr_pages'])
        self.records = None   # (page, lowest address) of the firmware's records window

    def line(self, timeout=2.0):
        line = self.port.readline(timeout)
        if self.log and line is not None:
            self.log.write(f'{time.time():.3f} {line}\n')
        return line

    def frame(self):
        """Next 8-byte frame; text replies (OK/ERR/INFO) go to self.reply."""
        for _ in range(50):
            line = self.line()
            if line is None:
                raise LancError('no data from the board: right port? sketch flashed?')
            if line == 'NOLANC':
                raise LancError('NOLANC: no LANC signal (camera off, or plug/wiring wrong)')
            if line.startswith('COLLISION'):
                raise LancError(f'{line}: something else is driving the LANC line; check wiring')
            if line.startswith(('OK', 'ERR', 'INFO')):
                self.reply = line
                continue
            if len(line) == 16:
                try:
                    return bytes.fromhex(line)
                except ValueError:
                    pass
        raise LancError('only garbage from the board')

    def info(self):
        for _ in range(8):   # an Uno/Nano resets when the port opens: retry while it boots
            self.port.write('?\n')
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                line = self.line(0.2)
                if line and line.startswith('INFO lanc-dumper'):
                    self.info_line = line
                    mask = line.partition('addrpages=')[2][:4]   # absent before v2: TRV950 map
                    self.addr_pages = mask_pages(int(mask, 16) if mask else 0xFD01)
                    rec = line.partition('records=')[2][:3]      # v3+
                    self.records = (int(rec[0], 16), int(rec[1:], 16)) if rec else None
                    return line
        raise LancError('the board did not answer "?": is lanc_dumper flashed, right port?')

    def cmd(self, code, tries=5):
        """Send one command; return every frame from its first echo until the echo ends."""
        self.reply = None
        self.port.write(code + '\n')
        want = bytes.fromhex(code)
        frames, echoed = [], False
        for _ in range(30):
            f = self.frame()
            if self.reply == 'ERR busy' and tries > 1:
                # a glitched frame made the previous echo look finished: let it end, resend
                for _ in range(4):
                    self.frame()
                return self.cmd(code, tries - 1)
            if self.reply and self.reply.startswith('ERR'):
                raise LancError(f'board refused {code}: {self.reply}')
            if f[:2] == want:
                echoed = True
            elif echoed:
                frames.append(f)   # first frame after the echo: camera has had its say
                return frames
            if echoed:
                frames.append(f)
        if tries > 1 and code != READ:
            # Dropped (the board drops a command when a frame fails). Read first: the
            # gate wants a fresh position, and every step is checked by reading the
            # position back, so a command that did act after all is caught there.
            self.cmd(READ, tries - 1)
            return self.cmd(code, tries - 1)
        if tries > 1:
            return self.cmd(code, tries - 1)
        raise LancError(f'{code} never appeared on the LANC line')

    def read(self, match=3):
        """(page, address, data) once two service replies agree on the first `match`
        fields: 1 = page, 2 = page:address, 3 = all. Live cells never agree on data."""
        for _ in range(4):
            frames = self.cmd(READ)
            ok = [s for s in map(service, frames) if s]
            if len(ok) >= 2 and ok[-1][:match] == ok[-2][:match]:
                return ok[-1]
        what = ('page', 'page:address', 'page:address:data')[match - 1]
        raise LancError(f'no stable {what} in the replies to FF00. Last frames:\n  '
                        + '\n  '.join(f.hex(' ').upper() for f in frames))

    def page_to(self, page):
        for _ in range(40):
            p = self.read(1)[0]
            if p == page:
                return
            self.cmd(PAGE_UP if p < page else PAGE_DN)
        raise LancError(f'could not reach page {page:X}')

    def goto(self, page, addr):
        """Move the cursor to page:address. Address +/- only goes out on the sketch's
        ADDR_PAGES (it is one bit from data -/STORE, see gate.h). Any other page is
        reached by setting the address on the nearest ADDR_PAGES page and then only
        stepping the page; the camera keeps the address, which is checked."""
        rec = self.records
        if page not in self.addr_pages and rec and page == rec[0] and (addr == 0 or addr >= rec[1]):
            return self.goto_records(page, addr, rec[1])
        if page not in self.addr_pages:
            if not self.addr_pages:
                raise LancError('the sketch allows address +/- on no page')
            self.goto(min(self.addr_pages, key=lambda b: (abs(b - page), b)), addr)
            self.page_to(page)
            p, a = self.read(2)[:2]
            if (p, a) != (page, addr):
                raise LancError(f'page {p:X} shows address {a:02X}, not {addr:02X}: this camera '
                                f'does not keep the address across pages, so {page:X}:{addr:02X} '
                                'cannot be reached without address +/- there (refused). Only if '
                                f'you accept that risk: add page {page:X} to ADDR_PAGES in the '
                                'sketch (see README)')
            return
        for _ in range(600):
            self.page_to(page)
            a = self.read(2)[1]
            if a == addr:
                return
            self.cmd(ADDR_UP if (addr - a) % 256 < 128 else ADDR_DN)
        raise LancError(f'could not reach page {page:X} address {addr:02X}')

    def goto_records(self, page, addr, lo):
        """The records window on a command-register page (see gate.h): entering the page
        puts the cursor at 00; it goes down through FF to `lo` and moves only within
        00 / lo..FF, which the firmware enforces as well."""
        last = None   # (address, step) of the previous move: the next reading must be
        for _ in range(600):   # that address or exactly one step on, anything else stops
            self.page_to(page)
            a = self.read(2)[1]
            if last and a not in (last[0], (last[0] + last[1]) % 256):
                raise LancError(f'{page:X}:{last[0]:02X} moved to {a:02X}, not by one step: stopped')
            if a == addr:
                return
            if a != 0 and a < lo:
                raise LancError(f'cursor at {page:X}:{a:02X}, outside the records window: stopped')
            down = a == 0 or (addr != 0 and a > addr)
            self.cmd(ADDR_DN if down else ADDR_UP)
            last = (a, -1 if down else 1)
        raise LancError(f'could not reach page {page:X} address {addr:02X}')

    def peek(self, page, addr, n=1):
        """n cells from page:address on; None for a cell whose data keeps changing."""
        out = []
        for a in range(addr, addr + n):
            self.goto(page, a % 256)
            out.append(self.read_cell(page, a % 256))
        return out

    def read_cell(self, page, addr):
        """Data at page:address, confirmed by two identical replies, or None if it keeps changing."""
        try:
            p, a, d = self.read()
        except LancError:
            p, a, d = self.read(2)
            if (p, a) == (page, addr):
                return None
        if (p, a) != (page, addr):
            self.goto(page, addr)
            return self.read_cell(page, addr)
        return d

    def read_all(self, label='', pages=None):
        """Pages into a 4096-byte image (index = page * 256 + address; others stay 0).
        Cells whose data never settles are returned in `live`."""
        pages = pages or MODEL['eeprom']
        mem, live, t0 = bytearray(4096), set(), time.monotonic()
        for n, page in enumerate(pages, 1):
            self.goto(page, 0)
            for addr in range(256):
                if addr:
                    self.cmd(ADDR_UP)
                d = self.read_cell(page, addr)
                if d is None:
                    live.add(page * 256 + addr)
                else:
                    mem[page * 256 + addr] = d
            done = n / len(pages)
            eta = (time.monotonic() - t0) / done * (1 - done)
            print(f'{label} page {page:X} done, {done:4.0%}, ~{eta / 60:.0f} min left', flush=True)
        return mem, live


def read_records(r):
    """The model's usage records (not EEPROM) as {index: value or None}, or {} if this
    camera can't be read that way."""
    if 'records' not in MODEL:
        return {}
    p, lo, hi = MODEL['records']
    try:
        vals = r.peek(p, lo, hi - lo + 1)
    except LancError as e:
        if 'does not keep the address' not in str(e):
            raise
        print(f'usage records skipped: {e}', flush=True)
        return {}
    print(f'usage records {p:X}:{lo:02X}-{hi:02X} read', flush=True)
    return {p * 256 + lo + i: v for i, v in enumerate(vals)}


def dump(r, out_dir=OUT_DIR, pages=None, name='eeprom', prefix='', records=True):
    pages = pages or MODEL['eeprom']
    rec = read_records(r) if records else {}
    a, live_a = r.read_all('pass 1/2', pages)
    b, live_b = r.read_all('pass 2/2', pages)
    unstable = {}   # index -> every value seen
    for i in sorted(live_a | live_b | {i for i in range(4096) if a[i] != b[i]}):
        # settle it: 3 more reads must agree with each other and with a pass
        votes = [r.read_cell(i >> 8, i & 0xFF) for _ in range(3)]
        passes = {x[i] for x, live in ((a, live_a), (b, live_b)) if i not in live}
        if None not in votes and len(set(votes)) == 1 and votes[0] in passes:
            a[i] = votes[0]
        else:
            unstable[i] = sorted(passes | {v for v in votes if v is not None})
    for i, v in rec.items():   # stored at their page in the .bin, like the EEPROM pages
        a[i] = v or 0
        if v is None:
            unstable[i] = []
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.join(out_dir, time.strftime(f'{name}-%Y%m%d-%H%M%S'))
    with open(stem + '.bin', 'wb') as f:
        f.write(a)   # byte index = page * 256 + address; only `pages` are filled
    with open(stem + '.txt', 'w') as f:
        f.write(f'EEPROM pages {" ".join(f"{prefix}{p:X}" for p in pages)}, read twice. '
                f'Other pages are zeros in the .bin.\n')
        if prefix:
            f.write(f'Read with 0:10 = 01: page {prefix}X is stored at the place of page X.\n')
        if rec:
            lo, hi = min(rec), max(rec)
            f.write(f'{RECORDS_MARK} {lo >> 8:X}:{lo & 0xFF:02X}-{hi & 0xFF:02X}, read live once, '
                    'stored at that place in the .bin.\n')
        for i, seen in unstable.items():
            f.write(f'UNSTABLE page {prefix}{i >> 8:X} addr {i & 0xFF:02X}: saw '
                    f'{" ".join(f"{v:02X}" for v in seen) or "live data"} '
                    '(shown as -- below; never restore it)\n')
        for page in pages:
            f.write(f'page {prefix}{page:X}\n     ' + ' '.join(f'{x:X} ' for x in range(16)) + '\n')
            for row in range(16):
                f.write(f'  {row:X}0 ' + ' '.join(
                    '--' if i in unstable else f'{a[i]:02X}'
                    for i in range(page * 256 + row * 16, page * 256 + row * 16 + 16)) + '\n')
        if rec:
            f.write('\n' + '\n'.join(stats(DumpFile(stem + '.bin', pages, set(rec)))) + '\n')
    if unstable:
        print(f'SAVED WITH {len(unstable)} UNSTABLE CELLS (listed at the top of the .txt): '
              f'{stem}.bin and .txt')
    else:
        print(f'verified: both passes agree. Saved {stem}.bin and .txt')
    return bytes(a), unstable


def set_page_select(r, want):
    """Page-select switch 0:10 to `want` (0 or 1): one data step, confirmed by re-reading.
    It's RAM but may survive power-off (the manual says to check it), so always confirm."""
    r.goto(0x0, 0x10)
    d = r.read()[2]
    if d not in (0, 1):
        raise LancError(f'0:10 reads {d:02X}, not 00 or 01: not touching it')
    for _ in range(3):   # one step at a time, decided by what the camera shows, never blind
        if d == want:
            break
        try:
            r.cmd(DATA_UP if want else DATA_DN, tries=1)
        except LancError as e:
            if 'never appeared' not in str(e):
                raise
        d = r.read()[2]
        if d not in (0, 1):
            raise LancError(f'0:10 reads {d:02X} while setting it to {want:02X}: stopped')
    if d != want:
        raise LancError(f'0:10 reads {d:02X} after setting it to {want:02X}')
    print(f'0:10 = {d:02X} (confirmed)', flush=True)


def dump_ext(r, out_dir=OUT_DIR):
    """Pages 1B/1E/1F: 0:10 = 01, dump B/E/F, and always set 0:10 back to 00."""
    if 'pagesel=on' not in (r.info_line or ''):
        raise LancError('the sketch has ALLOW_PAGE_SELECT = 0 (strictly read-only). '
                        'Set it to 1 and flash again to read 1B/1E/1F.')
    set_page_select(r, 1)
    try:
        got, unstable = dump(r, out_dir, MODEL['ext'], 'eeprom-1B1E1F', prefix='1', records=False)
    finally:
        try:
            set_page_select(r, 0)
        except LancError as e:
            print(f'!!! 0:10 NOT set back to 00: {e}\n!!! fix the cable, then run: '
                  f'python3 lancdump.py pagesel 0', file=sys.stderr)
            raise
    main = sorted(glob.glob(os.path.join(out_dir, 'eeprom-2*.bin')))
    if main:   # if 1B/1E/1F equal B/E/F, the switch did nothing
        old = open(main[-1], 'rb').read()
        n = sum(got[i] != old[i] for p in MODEL['ext'] for i in range(p * 256, p * 256 + 256))
        print(f'{n} of 768 bytes differ from B/E/F in {os.path.basename(main[-1])}'
              + ('  <-- IDENTICAL: 0:10 probably did not switch the pages' if n == 0 else ''))
    return got, unstable


def dump_all(r, out_dir=OUT_DIR, pages=None, full=False):
    """`dump`: what can be read without changing anything; `dump full`: also the pages
    behind the page-select switch (1B/1E/1F), which it sets back."""
    if full and MODEL.get('ext') and 'pagesel=on' not in (r.info_line or ''):
        raise LancError('"dump full" needs ALLOW_PAGE_SELECT = 1 in the sketch')
    dump(r, out_dir, pages)
    if pages or not MODEL.get('ext'):
        return
    if full:
        dump_ext(r, out_dir)
    else:
        print('not read: 1B/1E/1F (behind the page-select switch). '
              'Run "lancdump.py dump full" to include them.')


def diff(path_a, path_b):
    a, b = open(path_a, 'rb').read(), open(path_b, 'rb').read()
    if len(a) != 4096 or len(b) != 4096:
        sys.exit('both files must be 4096-byte dumps')
    rows = [f'page {i >> 8:X}  addr {i & 0xFF:02X}   {a[i]:02X} -> {b[i]:02X}'
            for p in MODEL['eeprom'] for i in range(p * 256, p * 256 + 256) if a[i] != b[i]]
    print('\n'.join(rows) if rows else 'identical')
    print(f'{len(rows)} bytes differ')


RECORDS_MARK = 'Usage records:'


class DumpFile:
    """A saved .bin in place of the camera, for stats/specs: only the cells it holds,
    i.e. the dumped pages, plus the usage records if its .txt says they were read."""
    def __init__(self, path, pages=None, extra=()):
        self.mem = open(path, 'rb').read()
        if len(self.mem) != 4096:
            raise LancError(f'{path}: not a 4096-byte dump')
        self.pages = set(pages or MODEL['eeprom'])
        self.cells = {i for p in self.pages for i in range(p * 256, p * 256 + 256)} | set(extra)
        txt = os.path.splitext(path)[0] + '.txt'
        if 'records' in MODEL and os.path.exists(txt):
            if any(l.startswith(RECORDS_MARK) for l in open(txt, errors='replace')):
                p, lo, hi = MODEL['records']
                self.cells |= set(range(p * 256 + lo, p * 256 + hi + 1))

    def peek(self, page, addr, n=1):
        idx = [page * 256 + (addr + i) % 256 for i in range(n)]
        if not all(i in self.cells for i in idx):
            raise LancError(f'{page:X}:{addr:02X} is not in the dump (only readable on the camera)')
        return [self.mem[i] for i in idx]


def bcd(b):
    return None if b is None or b >> 4 > 9 or b & 15 > 9 else (b >> 4) * 10 + (b & 15)


def bcd_date(cells):
    if cells == [0, 0, 0]:
        return 'not recorded'
    y, m, d = map(bcd, cells)
    if None in (y, m, d):
        return 'unreadable: ' + ' '.join('--' if c is None else f'{c:02X}' for c in cells)
    return f'{2000 + y if y < 70 else 1900 + y}-{m:02d}-{d:02d}'


def diag_code(cells):
    """(repaired by, block, detail) -> "C:21:00", or None for an empty slot."""
    if None in cells:
        return 'unreadable'
    if cells == [0, 0, 0]:
        return None
    who = {1: 'C', 3: 'E'}.get(cells[0], f'?{cells[0]:02X}')
    return f'{who}:{cells[1]:02X}:{cells[2]:02X}'


def stats(r, m=None):
    """Usage records, as text lines. They survive removal of the clock battery."""
    m = m or MODEL
    if 'hours' not in m:
        raise LancError(f'no usage-record addresses known for {m["name"]}')
    lines = []
    try:
        h = list(map(bcd, r.peek(*m['hours'], 3)))
        lines.append('drum hours:           ' +
                     (f'{h[0] * 10000 + h[1] * 100 + h[2]} h' if None not in h else 'unreadable'))
        lines.append(f'first power-on:       {bcd_date(r.peek(*m["first_on"], 3))}')
        lines.append(f'last condensation:    {bcd_date(r.peek(*m["condensation"], 3))}')
        names = ['1st', '2nd', '3rd', '4th', '5th', 'last']
        codes = [(n, diag_code(r.peek(p, a, 3))) for n, (p, a) in zip(names, m['diag'])]
        codes = [(n, c) for n, c in codes if c]
        lines.append('error history:        ' + ('none' if not codes else ''))
        for n, c in codes:
            lines.append(f'  {n:>4}  {c}  {m["diag_codes"].get(c, "")}')
    except LancError as e:
        if not isinstance(r, DumpFile):
            raise
        lines.append(f'usage records:        only readable on the camera ({str(e).split(" (")[0]})')
    if 'emergency' in m:
        p, a, n = m['emergency']
        cells = r.peek(p, a, n)
        lines.append(f'emergency memory {p:X}:{a:02X}: ' +
                     ' '.join('--' if c is None else f'{c:02X}' for c in cells))
    return lines


def specs(r, m=None):
    m = m or MODEL
    p, a, n = m['model_name']
    name = bytearray()
    for c in r.peek(p, a, n):
        if not c:
            break
        name.append(c)
    nid = r.peek(*m['node_id'], 8)
    lines = [f'model profile:        {m["name"]}',
             f'model name (EEPROM):  {name.decode("ascii", "replace") or "empty"}',
             'i.LINK node ID:       ' + ' '.join('--' if c is None else f'{c:02X}' for c in nid)
             + ('   (company 080046 = Sony; unique to this camera)' if nid[:3] == [8, 0, 0x46] else '')]
    t = r.peek(*m['test_mode'])[0]
    lines.append(f'test mode {m["test_mode"][0]:X}:{m["test_mode"][1]:02X}:       '
                 + ('off (00)' if t == 0 else f'{t:02X}  <-- not 00: the camera is in a service test mode'))
    if not isinstance(r, DumpFile):   # a live switch: never in a dump
        s = r.peek(*m['page_select'])[0]
        lines.append(f'page select {m["page_select"][0]:X}:{m["page_select"][1]:02X}:     '
                     + ('00' if s == 0 else f'{s:02X}  <-- should be 00 (lancdump.py pagesel 0)'))
    return lines


class FakePort:
    """Sketch + camera stand-in for selftest: the gate's rules, 4-frame repeats, live
    pages, line noise. Records anything the real gate would refuse."""
    def __init__(self, seed=1, pagesel=True, keeps_addr=False, records=(0x7, 0xA7)):
        # keeps_addr=False: like the DCR-TRV950, a page change puts the address at 00
        self.rng, self.pagesel, self.keeps_addr = random.Random(seed), pagesel, keeps_addr
        self.records, self.visited = records, set()   # every page:address the cursor was on
        self.jump_at = None   # page:address where one address step moves by 2 (a misbehaving camera)
        self.mem = bytearray(self.rng.randrange(256) for _ in range(4096))
        self.mem[0x010] = 0                                               # 0:10 page select
        self.alt = bytes(self.rng.randrange(256) for _ in range(4096))  # 1B/1E/1F
        self.page = self.addr = 0
        self.code, self.repeats, self.out, self.sent, self.data_cmds = None, 0, [], [], []
        self.refused = []   # anything the real gate would have refused
        self.dropped = 0
        self.live = {0xD * 256 + 0x40}   # one EEPROM cell that keeps changing

    def write(self, s):
        code = s.strip().upper()
        self.sent.append(code)
        if code == '?':
            self.out.append(f'INFO lanc-dumper v3 pagesel={"on" if self.pagesel else "off"}'
                            f' addrpages={MODEL["addr_pages"]:04X}' +
                            (f' records={self.records[0]:X}{self.records[1]:02X}' if self.records else ''))
            return
        if self.repeats:
            self.out.append('ERR busy')
            return
        ok = code in (READ, PAGE_UP, PAGE_DN) or \
            (code in (ADDR_UP, ADDR_DN) and self.page in mask_pages(MODEL['addr_pages'])) or \
            (self.records and self.page == self.records[0] and (
                (code == ADDR_DN and (self.addr == 0 or self.addr > self.records[1])) or
                (code == ADDR_UP and self.addr >= self.records[1]))) or \
            (code in (DATA_UP, DATA_DN) and self.pagesel and
             (self.page, self.addr, self.mem[0x010]) == (0, 0x10, 0 if code == DATA_UP else 1))
        if not ok:
            self.refused.append((code, self.page, self.addr))
            self.out.append(f'ERR {code} refused')
            return
        self.out.append(f'OK {code}')
        if self.rng.random() < 0.01:   # a failed frame: the board drops the command
            self.dropped += 1
            return
        self.code, self.repeats = code, 4

    def readline(self, timeout=0):
        if self.out:
            return self.out.pop(0)
        f = bytearray(8)
        if self.repeats:
            f[0:2] = bytes.fromhex(self.code)
            self.repeats -= 1
            if self.repeats == 1:   # acts on the 3rd frame, like a real camera
                if self.code in (PAGE_UP, PAGE_DN):
                    self.page = (self.page + (1 if self.code == PAGE_UP else -1)) % 16
                    if not self.keeps_addr:
                        self.addr = 0
                elif self.code in (ADDR_UP, ADDR_DN):
                    step = 1 if self.code == ADDR_UP else -1
                    if self.page * 256 + self.addr == self.jump_at:
                        step, self.jump_at = 2 * step, None
                    self.addr = (self.addr + step) % 256
                elif self.code in (DATA_UP, DATA_DN):
                    self.data_cmds.append(self.code)
                    self.mem[0x010] += 1 if self.code == DATA_UP else -1
        f[5] = 0xF0
        self.visited.add(self.page * 256 + self.addr)
        src = self.alt if self.mem[0x010] == 1 and self.page in MODEL['ext'] else self.mem
        f[4], f[6], f[7] = self.page << 4, self.addr, src[self.page * 256 + self.addr]
        if self.page == 1:   # live sensor readout where address and data would be
            f[6], f[7] = self.rng.randrange(256), self.rng.randrange(256)
        elif self.page == 2 or self.page * 256 + self.addr in self.live:   # live register
            f[7] = self.rng.randrange(256)
        if self.rng.random() < 0.02:   # line glitch
            f[self.rng.randrange(8)] ^= 1 << self.rng.randrange(8)
        return f.hex().upper()


def selftest():
    import tempfile
    fake = FakePort()
    fake.page, fake.addr = 2, 0x68   # camera starts on a live command-register page
    mem = fake.mem
    mem[0x7A7:0x7AA] = bytes([0x00, 0x12, 0x34])                      # 1234 drum hours
    mem[0x7C8:0x7CE] = bytes([0x02, 0x08, 0x15, 0, 0, 0])             # first on, no condensation
    mem[0x7B0:0x7C8] = bytes(24)
    mem[0x7B0:0x7B3], mem[0x7C4:0x7C7] = b'\x01\x21\x00', b'\x03\x20\x00'
    mem[0x87A:0x88A] = b'DCR-TRV950\0\0\0\0\0\0'
    mem[0x88C:0x894] = bytes([0x08, 0x00, 0x46, 0x01, 0x02, 0xAA, 0xBB, 0xCC])
    mem[0xD10] = 0
    r = Lanc(fake)
    assert 'pagesel=on' in r.info() and r.addr_pages == {0, 8, 10, 11, 12, 13, 14, 15}
    out = '\n'.join(stats(r))
    for want in ('1234 h', '2002-08-15', 'last condensation:    not recorded',
                 '1st  C:21:00  condensation', 'last  E:20:00  EEPROM data error'):
        assert want in out, (want, out)
    assert out.count(':00  ') == 2, out   # empty slots are left out
    out = '\n'.join(specs(r))
    assert 'DCR-TRV950' in out and '08 00 46 01 02 AA BB CC' in out and 'off (00)' in out, out
    assert r.peek(0x7, 0xA8, 2) == [0x12, 0x34] and r.read()[:2] == (0x7, 0xA9)
    assert not fake.refused, f'stats sent something the gate refuses: {fake.refused}'
    assert not fake.visited & set(range(0x701, 0x7A7)), 'cursor went onto 7:01-7:A6'
    assert parse_pages('8,A-F') == MODEL['eeprom']
    r.goto(0xC, 0xF4)
    assert r.read()[:2] == (0xC, 0xF4)
    with tempfile.TemporaryDirectory() as d:
        got, unstable = dump(r, d)
        assert 'UNSTABLE page D addr 40' in open(glob.glob(d + '/*.txt')[0]).read()
        path = glob.glob(d + '/*.bin')[0]
        assert got[0x7A7:0x7AA] == fake.mem[0x7A7:0x7AA] and '1234 h' in open(path[:-4] + '.txt').read()
        out = '\n'.join(specs(DumpFile(path)) + stats(DumpFile(path)))   # records via the .txt
        assert 'DCR-TRV950' in out and '08 00 46 01 02 AA BB CC' in out and 'off (00)' in out, out
        assert '1234 h' in out and 'last  E:20:00' in out and 'page select' not in out, out
        bare = os.path.join(d, 'copy.bin')   # a .bin without its .txt: no records claimed
        open(bare, 'wb').write(open(path, 'rb').read())
        out = '\n'.join(stats(DumpFile(bare)))
        assert 'only readable on the camera' in out and 'drum hours' not in out, out
    assert set(unstable) == fake.live, unstable
    for p in MODEL['eeprom']:
        for i in range(p * 256, p * 256 + 256):
            assert i in fake.live or got[i] == fake.mem[i], f'dump differs at {i:03X}'
    with tempfile.TemporaryDirectory() as d:
        got, unstable = dump_ext(r, d)
    assert not unstable and fake.mem[0x010] == 0, 'dump-ext left 0:10 set'
    assert fake.data_cmds == [DATA_UP, DATA_DN], fake.data_cmds
    for p in MODEL['ext']:
        assert got[p * 256:(p + 1) * 256] == fake.alt[p * 256:(p + 1) * 256], f'1{p:X} wrong'
    fake.mem[0x010] = 2   # unexpected value: must not touch it
    try:
        set_page_select(r, 0)
        raise AssertionError('0:10 = 02 was touched')
    except LancError as e:
        assert 'not touching' in str(e) and len(fake.data_cmds) == 2
    assert not fake.refused, f'script sent something the gate refuses: {fake.refused}'
    assert not fake.visited & set(range(0x701, 0x7A7)), 'cursor went onto 7:01-7:A6'
    jumpy = FakePort()   # one step on page 7 skips an address: stop right there
    jumpy.jump_at = 0x7F0
    j = Lanc(jumpy)
    j.info()
    try:
        j.peek(0x7, 0xA7)
        raise AssertionError('a double step on page 7 went unnoticed')
    except LancError as e:
        assert 'not by one step' in str(e) and not jumpy.refused, e
    keeper = FakePort(keeps_addr=True, records=None)   # a camera that keeps the address
    k = Lanc(keeper)
    k.info()
    k.goto(0x2, 0x05)   # a live command page: reached by paging only, address checked
    assert k.read(2)[:2] == (0x2, 0x05) and not keeper.refused, keeper.refused
    other = FakePort(records=None)   # resets the address, and no records window: refuse
    o = Lanc(other)
    o.info()
    try:
        stats(o)
        raise AssertionError('stats ran although the address was not kept')
    except LancError as e:
        assert 'does not keep the address' in str(e) and not other.refused
    fake.mem[0x010] = 0
    with tempfile.TemporaryDirectory() as d:   # plain `dump`: changes nothing
        dump_all(r, d)
        assert not glob.glob(d + '/eeprom-1B*') and len(fake.data_cmds) == 2
    with tempfile.TemporaryDirectory() as d:   # `dump full`: the whole EEPROM, 0:10 set back
        dump_all(r, d, full=True)
        assert len(glob.glob(d + '/eeprom-2*.bin')) == len(glob.glob(d + '/eeprom-1B*.bin')) == 1
    assert fake.data_cmds == [DATA_UP, DATA_DN] * 2 and fake.mem[0x010] == 0, fake.data_cmds
    ro = Lanc(FakePort(pagesel=False))   # strictly read-only sketch: "dump full" refuses up front
    ro.info()
    try:
        dump_all(ro, full=True)
        raise AssertionError('dump full ran on a read-only sketch')
    except LancError as e:
        assert 'ALLOW_PAGE_SELECT' in str(e) and not ro.port.data_cmds and not ro.port.sent[1:]
    try:
        dump_ext(ro)
        raise AssertionError('dump-ext ran on a read-only sketch')
    except LancError as e:
        assert 'ALLOW_PAGE_SELECT' in str(e) and not ro.port.data_cmds
    assert fake.dropped, 'the fake never dropped a command: retry path untested'
    print(f'selftest ok ({fake.dropped} dropped commands recovered)')


def main():
    args = sys.argv[1:]
    port = None
    if '--port' in args:
        i = args.index('--port')
        port = args[i + 1]
        del args[i:i + 2]
    global MODEL
    pages = None
    for opt in ('--model', '--pages'):
        if opt in args:
            i = args.index(opt)
            val = args[i + 1] if i + 1 < len(args) else ''
            del args[i:i + 2]
            if opt == '--model':
                if val not in MODELS:
                    sys.exit(f'--model: one of {", ".join(MODELS)}')
                MODEL = MODELS[val]
            else:
                try:
                    pages = parse_pages(val)
                except ValueError:
                    sys.exit('--pages: like 8,A-F')
    mode = args[0] if args else ''
    if mode == 'selftest':
        return selftest()
    if mode == 'diff' and len(args) == 3:
        return diff(args[1], args[2])
    if mode in ('stats', 'specs') and len(args) == 2:   # offline, from a saved dump
        try:
            f = DumpFile(args[1], pages)
        except (OSError, LancError) as e:
            sys.exit(f'error: {e}')
        print(f'from {args[1]} (pages {",".join(f"{p:X}" for p in sorted(f.pages))})')
        return print('\n'.join((stats if mode == 'stats' else specs)(f)))
    if mode not in ('info', 'monitor', 'read', 'goto', 'peek', 'stats', 'specs', 'dump',
                    'dump-ext', 'pagesel') or \
            (mode == 'goto' and len(args) != 3) or (mode == 'dump' and args[1:] not in ([], ['full'])) or (mode == 'peek' and len(args) not in (3, 4)) or \
            (mode == 'pagesel' and (len(args) != 2 or args[1] not in ('0', '1'))):
        sys.exit(__doc__)
    try:
        import serial  # noqa: F401
    except ImportError:
        sys.exit('needs pyserial: python3 -m pip install pyserial')
    os.makedirs(OUT_DIR, exist_ok=True)
    log = open(os.path.join(OUT_DIR, time.strftime('lanc-%Y%m%d-%H%M%S.log')), 'w')
    r = Lanc(Port(port or find_port()), log)
    try:
        print(r.info())
        if mask_pages(MODEL['addr_pages']) != r.addr_pages:
            print(f'note: the sketch allows address +/- on pages '
                  f'{",".join(f"{p:X}" for p in sorted(r.addr_pages))}, the model profile '
                  'expects others: check ADDR_PAGES in the sketch', file=sys.stderr)
        if mode == 'monitor':
            print('B0 B1 B2 B3 B4 B5 B6 B7   (Ctrl-C to stop)')
            while True:
                f = r.frame()
                print(f.hex(' ').upper(), '  ', describe(f))
        elif mode == 'read':
            p, a, d = r.read(1)   # page only: on RAM pages the address/data may be live
            print(f'page {p:X}  address {a:02X}  data {d:02X}')
        elif mode == 'goto':
            r.goto(int(args[1], 16), int(args[2], 16))
            p, a, d = r.read()
            print(f'page {p:X}  address {a:02X}  data {d:02X}')
        elif mode == 'peek':
            page, addr = int(args[1], 16), int(args[2], 16)
            for i, d in enumerate(r.peek(page, addr, int(args[3]) if len(args) == 4 else 1)):
                print(f'{page:X}:{(addr + i) % 256:02X}  ' + ('live' if d is None else f'{d:02X}'))
            if page not in r.addr_pages:   # leave the cursor on a page 0/EEPROM page, not a register page
                r.page_to(min(r.addr_pages, key=lambda b: (abs(b - page), b)))
        elif mode == 'stats':
            print('\n'.join(stats(r)))
        elif mode == 'specs':
            print('\n'.join(specs(r)))
        elif mode == 'dump':
            dump_all(r, pages=pages, full=args[1:] == ['full'])
        elif mode == 'dump-ext':
            dump_ext(r)
        elif mode == 'pagesel':
            set_page_select(r, int(args[1]))
    except LancError as e:
        sys.exit(f'error: {e}')
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
