#!/usr/bin/env python3
"""PC side of lanc_dumper: back up a Sony camcorder's EEPROM over LANC (read-only).

  python3 lancdump.py info              firmware version, and whether page select is compiled in
  python3 lancdump.py monitor           print every LANC frame (sends nothing)
  python3 lancdump.py read              current page:address:data
  python3 lancdump.py goto 8 10         move the service cursor to page 8, address 10
  python3 lancdump.py dump              EEPROM pages 8, A-F, read twice, compared, saved (~12 min)
  python3 lancdump.py dump-ext          pages 1B/1E/1F (needs ALLOW_PAGE_SELECT = 1 in the sketch):
                                        0:10 = 01, dump B/E/F, 0:10 back to 00 (~5 min)
  python3 lancdump.py pagesel 0         put 0:10 back to 00 if dump-ext was cut off
  python3 lancdump.py diff A.bin B.bin  list the EEPROM bytes that differ between two dumps
  python3 lancdump.py selftest          run the logic against a fake camera (no hardware)

Option: --port PORT (default: the only USB serial port present). Needs pyserial.
Files go to ./dumps/. Safety lives in the firmware (firmware/lanc_dumper/gate.h):
nothing this script sends can make the board STORE or change data outside 0:10.
"""
import glob, os, random, sys, time

READ, PAGE_UP, PAGE_DN, ADDR_UP, ADDR_DN = 'FF00', 'FF67', 'FF65', 'FF38', 'FF36'
DATA_UP, DATA_DN = 'FF34', 'FF30'   # firmware allows them only on 0:10, 00 <-> 01
NAV = {READ, PAGE_UP, PAGE_DN, ADDR_UP, ADDR_DN}
# Service manual (DCR-TRV940/950, section 6): initialization resets 8, A-F, plus
# 1B/1E/1F (visible while 0:10 = 01). The rest is RAM: 0 = switches, 1 = live sensor
# readout, 2/3/5/6/7 = command registers, 4/9 undocumented. Only EEPROM is backed up.
EEPROM_PAGES = (0x8, 0xA, 0xB, 0xC, 0xD, 0xE, 0xF)
EXT_PAGES = (0xB, 0xE, 0xF)
ADDR_PAGES = {0x0, *EEPROM_PAGES}   # address +/- only here; the firmware enforces the same
OUT_DIR = os.path.join(os.getcwd(), 'dumps')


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

    def goto(self, page, addr):
        """Page +/- until on the page, then address +/-. Off pages 0/8/A-F only page +/-
        and FF00 are sent (address +/- is one bit from data -/STORE, see gate.h)."""
        if page not in ADDR_PAGES:
            raise LancError(f'page {page:X}: address +/- is only allowed on pages 0, 8, A-F')
        for _ in range(600):
            p = self.read(1)[0]
            if p != page:
                self.cmd(PAGE_UP if p < page else PAGE_DN)
                continue
            a = self.read(2)[1]
            if a == addr:
                return
            self.cmd(ADDR_UP if (addr - a) % 256 < 128 else ADDR_DN)
        raise LancError(f'could not reach page {page:X} address {addr:02X}')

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

    def read_all(self, label='', pages=EEPROM_PAGES):
        """Pages into a 4096-byte image (index = page * 256 + address; others stay 0).
        Cells whose data never settles are returned in `live`."""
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


def dump(r, out_dir=OUT_DIR, pages=EEPROM_PAGES, name='eeprom', prefix=''):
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
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.join(out_dir, time.strftime(f'{name}-%Y%m%d-%H%M%S'))
    with open(stem + '.bin', 'wb') as f:
        f.write(a)   # byte index = page * 256 + address; only `pages` are filled
    with open(stem + '.txt', 'w') as f:
        f.write(f'EEPROM pages {" ".join(f"{prefix}{p:X}" for p in pages)}, read twice. '
                f'Other pages are zeros in the .bin.\n')
        if prefix:
            f.write(f'Read with 0:10 = 01: page {prefix}X is stored at the place of page X.\n')
        for i, seen in unstable.items():
            f.write(f'UNSTABLE page {prefix}{i >> 8:X} addr {i & 0xFF:02X}: saw '
                    f'{" ".join(f"{v:02X}" for v in seen)} (shown as -- below; never restore it)\n')
        for page in pages:
            f.write(f'page {prefix}{page:X}\n     ' + ' '.join(f'{x:X} ' for x in range(16)) + '\n')
            for row in range(16):
                f.write(f'  {row:X}0 ' + ' '.join(
                    '--' if i in unstable else f'{a[i]:02X}'
                    for i in range(page * 256 + row * 16, page * 256 + row * 16 + 16)) + '\n')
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
        got, unstable = dump(r, out_dir, EXT_PAGES, 'eeprom-1B1E1F', prefix='1')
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
        n = sum(got[i] != old[i] for p in EXT_PAGES for i in range(p * 256, p * 256 + 256))
        print(f'{n} of 768 bytes differ from B/E/F in {os.path.basename(main[-1])}'
              + ('  <-- IDENTICAL: 0:10 probably did not switch the pages' if n == 0 else ''))
    return got, unstable


def diff(path_a, path_b):
    a, b = open(path_a, 'rb').read(), open(path_b, 'rb').read()
    if len(a) != 4096 or len(b) != 4096:
        sys.exit('both files must be 4096-byte dumps')
    rows = [f'page {i >> 8:X}  addr {i & 0xFF:02X}   {a[i]:02X} -> {b[i]:02X}'
            for p in EEPROM_PAGES for i in range(p * 256, p * 256 + 256) if a[i] != b[i]]
    print('\n'.join(rows) if rows else 'identical')
    print(f'{len(rows)} bytes differ')


class FakePort:
    """Sketch + camera stand-in for selftest: the gate's rules, 4-frame repeats, live
    pages, line noise. Records anything the real gate would refuse."""
    def __init__(self, seed=1, pagesel=True):
        self.rng, self.pagesel = random.Random(seed), pagesel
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
            self.out.append(f'INFO lanc-dumper v1 pagesel={"on" if self.pagesel else "off"}')
            return
        if self.repeats:
            self.out.append('ERR busy')
            return
        ok = code in (READ, PAGE_UP, PAGE_DN) or \
            (code in (ADDR_UP, ADDR_DN) and self.page in ADDR_PAGES) or \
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
                elif self.code in (ADDR_UP, ADDR_DN):
                    self.addr = (self.addr + (1 if self.code == ADDR_UP else -1)) % 256
                elif self.code in (DATA_UP, DATA_DN):
                    self.data_cmds.append(self.code)
                    self.mem[0x010] += 1 if self.code == DATA_UP else -1
        f[5] = 0xF0
        src = self.alt if self.mem[0x010] == 1 and self.page in EXT_PAGES else self.mem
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
    r = Lanc(fake)
    assert 'pagesel=on' in r.info()
    r.goto(0xC, 0xF4)
    assert r.read()[:2] == (0xC, 0xF4)
    with tempfile.TemporaryDirectory() as d:
        got, unstable = dump(r, d)
        assert 'UNSTABLE page D addr 40' in open(glob.glob(d + '/*.txt')[0]).read()
    assert set(unstable) == fake.live, unstable
    for p in EEPROM_PAGES:
        for i in range(p * 256, p * 256 + 256):
            assert i in fake.live or got[i] == fake.mem[i], f'dump differs at {i:03X}'
    with tempfile.TemporaryDirectory() as d:
        got, unstable = dump_ext(r, d)
    assert not unstable and fake.mem[0x010] == 0, 'dump-ext left 0:10 set'
    assert fake.data_cmds == [DATA_UP, DATA_DN], fake.data_cmds
    for p in EXT_PAGES:
        assert got[p * 256:(p + 1) * 256] == fake.alt[p * 256:(p + 1) * 256], f'1{p:X} wrong'
    fake.mem[0x010] = 2   # unexpected value: must not touch it
    try:
        set_page_select(r, 0)
        raise AssertionError('0:10 = 02 was touched')
    except LancError as e:
        assert 'not touching' in str(e) and len(fake.data_cmds) == 2
    for page in (1, 2, 7):
        try:
            r.goto(page, 0)
            raise AssertionError(f'goto page {page} was allowed')
        except LancError as e:
            assert 'only allowed' in str(e)
    assert not fake.refused, f'script sent something the gate refuses: {fake.refused}'
    ro = Lanc(FakePort(pagesel=False))   # strictly read-only sketch: dump-ext refuses up front
    ro.info()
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
    mode = args[0] if args else ''
    if mode == 'selftest':
        return selftest()
    if mode == 'diff' and len(args) == 3:
        return diff(args[1], args[2])
    if mode not in ('info', 'monitor', 'read', 'goto', 'dump', 'dump-ext', 'pagesel') or \
            (mode == 'goto' and len(args) != 3) or \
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
        elif mode == 'dump':
            dump(r)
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
