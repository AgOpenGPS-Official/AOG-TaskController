# /// script
# requires-python = ">=3.11"
# dependencies = ["pillow==13.0.0", "resvg_py==0.5.0"]
# ///
"""Writes AOG_TC.iop and AOG_TC.iop.h (ISO 11783-6 object pool) next to this script.

Run with: uv run vt/pool/build_pool.py
"""
import io
import math
import struct
import sys
from collections import Counter, namedtuple
from contextlib import contextmanager
from pathlib import Path

import resvg_py
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
BOLD = 'DejaVuSans-Bold.ttf'
NULL = 0xFFFF

# VT standard colours 0-231 (232-255 are proprietary)
PAL = [(0,0,0),(255,255,255),(0,153,0),(0,153,153),(153,0,0),(153,0,153),(153,153,0),(204,204,204),
       (153,153,153),(0,0,255),(0,255,0),(0,255,255),(255,0,0),(255,0,255),(255,255,0),(0,0,153)]
PAL += [(51*(i//36), 51*((i//6)%6), 51*(i%6)) for i in range(216)]
def c(r, g, b): return 16 + (r//51)*36 + (g//51)*6 + (b//51)
BLACK, WHITE = 0, 1
NAVY = 15  # standard colour: stays navy on 16-colour VTs
DARK = c(51,51,51); MID = c(102,102,102); GREY = c(153,153,153); LIGHT = c(204,204,204)
GREEN = c(0,153,51); RED = c(204,0,0); AMBER = c(204,102,0)

# font size code -> (char width, char height); only the four sizes the pool uses
FONT_PX = {0: (6, 8), 2: (8, 12), 3: (12, 16), 5: (16, 24), 6: (24, 32)}

Pic = namedtuple('Pic', 'w h raw')
_nearest = {}
def to_vt(img):
    img = img.convert('RGB'); raw = bytearray(); data = img.tobytes()
    for k in range(0, len(data), 3):
        rgb = tuple(data[k:k+3])
        if rgb not in _nearest:
            _nearest[rgb] = min(range(232), key=lambda i: (sum((a - b)**2 for a, b in zip(PAL[i], rgb)), i))
        raw.append(_nearest[rgb])
    return Pic(img.width, img.height, bytes(raw))

def svg_pic(path, size, ss=8):
    # each pixel takes the majority colour of its ss x ss block, so edges stay solid instead of blended
    big = Image.open(io.BytesIO(bytes(resvg_py.svg_to_bytes(svg_path=str(path), width=size*ss, height=size*ss)))).convert('RGBA')
    flat = Image.new('RGB', big.size)
    flat.putdata([(r, g, b) if a >= 128 else (0, 0, 0) for r, g, b, a in big.get_flattened_data()])
    raw = to_vt(flat).raw
    return Pic(size, size, bytes(Counter(raw[(y*ss + j)*size*ss + x*ss + i] for i in range(ss) for j in range(ss)).most_common(1)[0][0]
                                 for y in range(size) for x in range(size)))

REFS = []
def ref(*ids): REFS.extend(i for i in ids if i != NULL)

def h(i, t): return struct.pack('<HB', i, t)
def kids(ch):
    ref(*(k[0] for k in ch)); return b''.join(struct.pack('<Hhh', *k) for k in ch)

def workingset(i, bg, active, ch, langs):
    ref(active)
    return h(i,0) + struct.pack('<BBHBBB', bg, 1, active, len(ch), 0, len(langs)) + kids(ch) + b''.join(l.encode() for l in langs)
def mask(i, bg, skm, ch): ref(skm); return h(i,1) + struct.pack('<BHBB', bg, skm, len(ch), 0) + kids(ch)
def alarm(i, bg, skm, priority, sound, ch):
    ref(skm); return h(i,2) + struct.pack('<BHBBBB', bg, skm, priority, sound, len(ch), 0) + kids(ch)
def container(i, w, ht, hidden, ch): return h(i,3) + struct.pack('<HHBBB', w, ht, hidden, len(ch), 0) + kids(ch)
def skmask(i, bg, keys): ref(*keys); return h(i,4) + struct.pack('<BBB', bg, len(keys), 0) + b''.join(struct.pack('<H', k) for k in keys)
def key(i, bg, code, ch): return h(i,5) + struct.pack('<BBBB', bg, code, len(ch), 0) + kids(ch)
def button(i, w, ht, bg, code, opts, ch=()): return h(i,6) + struct.pack('<HHBBBBBB', w, ht, bg, 0, code, opts, len(ch), 0) + kids(ch)
def boolean(i, w, font, value):
    ref(font); return h(i,7) + struct.pack('<BHHHBBB', LIGHT, w, font, NULL, value, 1, 0)
def inum(i, w, ht, font, value, mx, scale, decimals):
    ref(font); return h(i,9) + struct.pack('<HHBHBHIIIifBBBBB', w, ht, LIGHT, font, 0, NULL, value, 0, mx, 0, scale, decimals, 0, 2, 1, 0)
def ilist(i, w, ht, items):
    ref(*items); return h(i,10) + struct.pack('<HHHBBBB', w, ht, NULL, 0, len(items), 1, 0) + b''.join(struct.pack('<H', k) for k in items)
def text(i, w, ht, font, s, just, opts):
    ref(font); v = s.encode('latin-1')
    return h(i,11) + struct.pack('<HHBHBHBH', w, ht, WHITE, font, opts, NULL, just, len(v)) + v + b'\x00'
def hline(i, w, ht, line): ref(line); return h(i,13) + struct.pack('<HHHBB', line, w, ht, 0, 0)
def rect(i, w, ht, fill, line, supp=0x0F): ref(line, fill); return h(i,14) + struct.pack('<HHHBHB', line, w, ht, supp, fill, 0)
def ellipse(i, w, ht, fill, line): ref(line, fill); return h(i,15) + struct.pack('<HHHBBBHB', line, w, ht, 0, 0, 0, fill, 0)
def font(i, colour, size, style): return h(i,23) + struct.pack('<BBBBB', colour, size, 0, style, 0)
def lattr(i, colour, width): return h(i,24) + struct.pack('<BBHB', colour, width, NULL, 0)
def fattr(i, colour): return h(i,25) + struct.pack('<BBHB', 2, colour, NULL, 0)
def pointer(i, value): ref(value); return h(i,27) + struct.pack('<H', value)

def rle(raw):
    out = bytearray(); i = 0
    while i < len(raw):
        n = 1
        while i + n < len(raw) and raw[i + n] == raw[i] and n < 255: n += 1
        out += bytes((n, raw[i])); i += n
    return bytes(out)
def picture(i, pic, width, transparent=None):
    packed = rle(pic.raw)
    opts, data = (4, packed) if len(packed) < len(pic.raw) else (0, pic.raw)
    if transparent is not None: opts |= 1
    return h(i,20) + struct.pack('<HHHBBBIB', width, pic.w, pic.h, 2, opts, transparent or 0, len(data), 0) + data


# Basic layout: Pillow's default one depends on whether FriBiDi is installed, which changes the pixels.
def bold(size): return ImageFont.truetype(BOLD, size, layout_engine=ImageFont.Layout.BASIC)

def icon(draw_fn, caption, fg=(255,255,255), bg=(51,51,51)):
    S = 4; im = Image.new('RGB', (60*S, 60*S), bg); d = ImageDraw.Draw(im)
    draw_fn(d, S, fg)
    im = im.resize((60, 60), Image.LANCZOS); d = ImageDraw.Draw(im)
    f = bold(11)
    d.text(((60 - d.textlength(caption, font=f))/2, 44), caption, font=f, fill=fg)
    return to_vt(im)

def L(d, S, pts, fg, w=4): d.line([(x*S, y*S) for x, y in pts], fill=fg, width=w*S, joint='curve')
def draw_home(d, S, fg):
    L(d, S, [(14,24),(30,9),(46,24)], fg); L(d, S, [(19,21),(19,37),(41,37),(41,21)], fg)
    d.rectangle([27*S, 27*S, 33*S, 37*S], fill=fg)
def draw_sections(d, S, fg):
    for k in range(4):
        x = 9 + k*11; d.rectangle([x*S, 16*S, (x+9)*S, 32*S], fill=(0,204,51) if k != 2 else (153,153,153))
    d.rectangle([7*S, 35*S, 53*S, 37*S], fill=fg)
def draw_devices(d, S, fg):
    d.rectangle([22*S, 18*S, 44*S, 28*S], fill=fg)
    d.rectangle([30*S, 7*S, 43*S, 18*S], outline=fg, width=3*S)
    d.ellipse([7*S, 16*S, 27*S, 36*S], fill=(51,51,51), outline=fg, width=4*S)
    d.ellipse([38*S, 25*S, 50*S, 37*S], fill=(51,51,51), outline=fg, width=3*S)
    L(d, S, [(7,26),(2,26)], fg, 3)
def draw_events(d, S, fg):
    d.ellipse([16*S, 8*S, 44*S, 36*S], outline=fg, width=4*S)
    L(d, S, [(30,14),(30,22),(37,26)], fg, 3)
def draw_settings(d, S, fg):
    cx, cy = 30, 22
    for k in range(8):
        a = k*math.pi/4
        L(d, S, [(cx+9*math.cos(a), cy+9*math.sin(a)), (cx+15*math.cos(a), cy+15*math.sin(a))], fg, 6)
    d.ellipse([(cx-11)*S, (cy-11)*S, (cx+11)*S, (cy+11)*S], fill=fg)
    d.ellipse([(cx-5)*S, (cy-5)*S, (cx+5)*S, (cy+5)*S], fill=(51,51,51))
def draw_rate(d, S, fg):
    d.polygon([(30*S, 6*S), (20*S, 24*S), (40*S, 24*S)], fill=fg)
    d.ellipse([20*S, 15*S, 40*S, 36*S], fill=fg)
def draw_alloff(d, S, fg):
    for k in range(4):
        x = 9 + k*11; d.rectangle([x*S, 16*S, (x+9)*S, 32*S], fill=fg)
    d.rectangle([7*S, 35*S, 53*S, 37*S], fill=fg)
    L(d, S, [(14,38),(46,10)], (204,0,0), 9)
    L(d, S, [(14,38),(46,10)], fg, 4)
def draw_task(d, S, fg):
    d.rectangle([17*S, 9*S, 43*S, 38*S], outline=fg, width=3*S)
    d.rectangle([24*S, 6*S, 36*S, 12*S], fill=fg)
    L(d, S, [(23,24),(28,30),(37,18)], fg, 4)

def pic_img(w, ht, draw_fn, turn=0):
    S = 4; im = Image.new('RGB', (w*S, ht*S), (255,255,255)); draw_fn(ImageDraw.Draw(im), S)
    if turn: im = im.rotate(turn, expand=True)
    return to_vt(im.resize((im.width // S, im.height // S), Image.LANCZOS))

DK = (51,51,51); GR = (0,153,51); AM = (255,153,0); BLUE = (0,153,255)
def draw_tractor(d, S):
    cab = (204,204,204)
    for x0 in (8, 40):
        d.rounded_rectangle([x0*S, 26*S, (x0+9)*S, 46*S], 2*S, fill=DK)
        d.rounded_rectangle([(x0+2)*S, 4*S, (x0+7)*S, 16*S], 2*S, fill=DK)
    d.rounded_rectangle([18*S, 2*S, 38*S, 30*S], 5*S, fill=GR)
    d.rounded_rectangle([16*S, 26*S, 40*S, 48*S], 4*S, fill=GR)
    d.rounded_rectangle([20*S, 30*S, 36*S, 44*S], 3*S, fill=cab)
    d.rectangle([26*S, 48*S, 30*S, 56*S], fill=DK)
def draw_tc(d, S):
    d.rounded_rectangle([4*S, 12*S, 46*S, 44*S], 4*S, fill=DK)
    for y in (18, 25, 32):
        d.rectangle([46*S, y*S, 52*S, (y+4)*S], fill=(153,153,153))
    f = bold(16*S)
    d.text((25*S - d.textlength('TC', font=f)/2, 17*S), 'TC', font=f, fill=(255,255,255))
def draw_terminal(d, S):
    d.rounded_rectangle([3*S, 6*S, 53*S, 42*S], 4*S, fill=DK)
    d.rectangle([7*S, 10*S, 41*S, 38*S], fill=(204,204,204))
    for y in (11, 19, 27):
        d.rectangle([44*S, y*S, 50*S, (y+6)*S], fill=(153,153,153))
    d.rectangle([24*S, 42*S, 32*S, 49*S], fill=DK); d.rectangle([14*S, 49*S, 42*S, 53*S], fill=DK)
def draw_seeder(d, S):
    d.polygon([(28*S, 2*S), (18*S, 16*S), (38*S, 16*S)], outline=DK, width=3*S)
    d.rectangle([2*S, 16*S, 54*S, 22*S], fill=DK)
    for k in range(6):
        x = 3 + k*9
        d.rounded_rectangle([x*S, 25*S, (x+7)*S, 41*S], 2*S, fill=GR)
        d.ellipse([(x+1)*S, 44*S, (x+6)*S, 52*S], fill=DK)
def draw_sprayer(d, S):
    d.rounded_rectangle([16*S, 6*S, 40*S, 26*S], 5*S, fill=GR)
    d.ellipse([10*S, 18*S, 18*S, 30*S], fill=DK); d.ellipse([38*S, 18*S, 46*S, 30*S], fill=DK)
    d.rectangle([1*S, 31*S, 55*S, 34*S], fill=DK)
    for x in (5, 14, 23, 33, 42, 51):
        d.polygon([(x*S, 34*S), ((x-4)*S, 48*S), ((x+4)*S, 48*S)], fill=BLUE)
def draw_spreader(d, S):
    d.polygon([(10*S, 4*S), (46*S, 4*S), (36*S, 26*S), (20*S, 26*S)], fill=GR)
    d.ellipse([12*S, 26*S, 26*S, 34*S], fill=DK); d.ellipse([30*S, 26*S, 44*S, 34*S], fill=DK)
    for x, y in [(4, 40), (12, 46), (22, 50), (34, 50), (44, 46), (52, 40), (8, 34), (48, 34)]:
        d.ellipse([(x-2)*S, (y-2)*S, (x+2)*S, (y+2)*S], fill=AM)
def draw_cultivator(d, S):
    d.polygon([(28*S, 2*S), (18*S, 14*S), (38*S, 14*S)], outline=DK, width=3*S)
    d.rectangle([4*S, 14*S, 52*S, 19*S], fill=DK); d.rectangle([4*S, 30*S, 52*S, 35*S], fill=DK)
    d.rectangle([4*S, 14*S, 8*S, 35*S], fill=DK); d.rectangle([48*S, 14*S, 52*S, 35*S], fill=DK)
    for k in range(6):
        x = 9 + k*8; d.polygon([((x-2)*S, 35*S), ((x+2)*S, 35*S), (x*S, 50*S)], fill=GR)
def draw_implement(d, S):
    d.polygon([(28*S, 2*S), (18*S, 16*S), (38*S, 16*S)], outline=DK, width=3*S)
    d.rectangle([2*S, 16*S, 54*S, 22*S], fill=DK)
    d.rounded_rectangle([10*S, 24*S, 46*S, 40*S], 3*S, fill=(153,153,153))
    d.ellipse([4*S, 36*S, 16*S, 50*S], fill=DK); d.ellipse([40*S, 36*S, 52*S, 50*S], fill=DK)
def draw_warning(d, S):
    d.polygon([(48*S, 6*S), (4*S, 88*S), (92*S, 88*S)], fill=(255,204,0), outline=(0,0,0), width=4*S)
    d.rectangle([44*S, 32*S, 52*S, 64*S], fill=(0,0,0)); d.ellipse([43*S, 70*S, 53*S, 80*S], fill=(0,0,0))


class Pool:
    def __init__(s):
        s.objs = {}; s.names = {}; s.lens = {}; s.cols = {}; s.fonts = {}; s.sizes = {}; s.nxt = 10000; s.blocks = {}

    def alloc(s, name=None, n=1, fixed=None):
        i = s.nxt if fixed is None else fixed
        if fixed is None: s.nxt += n
        if name:
            assert name not in s.names, name
            s.names[name] = i; s.sizes[name] = n
        return i

    @contextmanager
    def ids_from(s, start):
        """Objects made inside get IDs from start on, so one added in the middle doesn't move the IDs after it."""
        outside, s.nxt = s.nxt, s.blocks.get(start, start)
        yield
        s.blocks[start], s.nxt = s.nxt, outside

    def add(s, i, data):
        assert i not in s.objs, i
        s.objs[i] = data
        return i

    def new(s, name, enc, *args, fixed=None):
        i = s.alloc(name, fixed=fixed)
        return s.add(i, enc(i, *args))

    def font(s, colour, size, style, name=None):
        i = s.new(name, font, colour, size, style); s.fonts[i] = FONT_PX[size]
        return i

    # An app-written string (text is None) is declared at its capacity; the app truncates to Name_LEN.
    def out(s, name, w, ht, f, just=0, multi=False, text=None, n=1, initial=''):
        cw, chh = s.fonts[f]
        assert ht >= chh, (name, ht, chh)
        cols, rows = w // cw, ht // chh
        if text is None:
            cap = cols * rows if multi else cols
            text = initial.ljust(cap)
            assert name
            s.lens[name] = cap
            if multi: s.cols[name] = cols
        base = s.alloc(name, n)
        for k in range(n): s.add(base + k, text_obj(base + k, w, ht, f, text, just, 3 if multi else 1))
        return base

    def label(s, w, ht, f, text, just=0, multi=False):
        return s.out(None, w, ht, f, just, multi, text)

text_obj = text


# The Sections page's boom rows and mount diagram; 10600 on is the task page
BOOM_IDS = 10800


def build():
    REFS.clear()
    P = Pool()
    new, out, label = P.new, P.out, P.label

    F_TITLE = P.font(WHITE, 5, 1); F_HDR = P.font(WHITE, 3, 1); F_LABEL = P.font(DARK, 2, 0)
    F_VALUE = P.font(BLACK, 3, 1); F_BIG = P.font(BLACK, 5, 1); F_HINT = P.font(DARK, 2, 0)
    F_MSG = P.font(WHITE, 3, 1); F_ALARM = P.font(BLACK, 6, 1); F_TIME = P.font(MID, 3, 0)
    F_GROUP = P.font(MID, 2, 1); F_ACTIVE = P.font(RED, 2, 1); F_NUM = P.font(BLACK, 3, 1, 'FontNumberLarge'); P.font(BLACK, 2, 0, 'FontNumberSmall')
    with P.ids_from(BOOM_IDS): F_SMALL = P.font(DARK, 0, 0)

    LineSep = new(None, lattr, LIGHT, 1); LineWhite = new(None, lattr, WHITE, 2); LineDim = new('LineDark', lattr, DARK, 2)
    with P.ids_from(BOOM_IDS): LineNone = new(None, lattr, DARK, 0)
    LineGrey1 = new('LineGrey1', lattr, GREY, 1); LineGrey2 = new('LineGrey2', lattr, GREY, 2)
    LineRed1 = new('LineRed1', lattr, RED, 1); LineRed2 = new('LineRed2', lattr, RED, 2)
    FillGreen = new('FillGreen', fattr, GREEN); FillGrey = new('FillGrey', fattr, GREY)
    FillRed = new('FillRed', fattr, RED); FillAmber = new('FillAmber', fattr, AMBER)
    FillWhite = new('FillWhite', fattr, WHITE); FillDark = new('FillDark', fattr, DARK)
    FillBlack = new('FillBlack', fattr, BLACK)
    FillDeveloper = new('FillDeveloper', fattr, NAVY)

    def dot(name, size, fill, line): return new(name, ellipse, size, size, fill, line)
    SEP = new(None, hline, 448, 1, LineSep)
    HEADER_BAR = new('HeaderBar', rect, 480, 44, FillDark, LineSep)
    BOOM = new(None, rect, 445, 6, FillDark, LineSep)
    P.alloc()  # unused: was the line from the tractor to the boom

    TileDot = dot('TileDot', 24, FillGrey, LineWhite)
    HeaderDot = dot('HeaderDot', 16, FillGrey, LineWhite)
    HeaderStatus = out('HeaderStatus', 120, 20, F_HDR)

    PicTractor = new('PicTractor', picture, pic_img(56, 56, draw_tractor), 56)
    PicTc = new('PicTaskController', picture, pic_img(56, 56, draw_tc), 56)
    PicVt = new('PicTerminal', picture, pic_img(56, 56, draw_terminal), 56)
    PicSeeder = new('PicSeeder', picture, pic_img(56, 56, draw_seeder), 56)
    PicSprayer = new('PicSprayer', picture, pic_img(56, 56, draw_sprayer), 56)
    PicSpreader = new('PicSpreader', picture, pic_img(56, 56, draw_spreader), 56)
    PicCultivator = new('PicCultivator', picture, pic_img(56, 56, draw_cultivator), 56)
    PicImplement = new('PicImplement', picture, pic_img(56, 56, draw_implement), 56)
    PicWarning = new(None, picture, pic_img(96, 96, draw_warning), 96)

    def hdr(title):
        return [(HEADER_BAR, 0, 0), (label(320, 28, F_TITLE, title), 12, 10), (HeaderDot, 336, 14), (HeaderStatus, 358, 12)]

    ProblemRect = new(None, rect, 448, 100, FillRed, LineSep)
    ProblemText = out('ProblemText', 424, 84, F_MSG, multi=True)
    ProblemBox = new('ProblemBox', container, 448, 100, 1, [(ProblemRect, 0, 0), (ProblemText, 12, 8)])

    ROWS = {}
    def add_row(x, name):
        two = '\n' in name  # 14 columns leave a 10 px gap before the bold value
        ROWS[x] = (dot('Row%sDot' % x, 20, FillGrey, LineSep), label(112, 26 if two else 14, F_LABEL, name, multi=two),
                   out('Row%sValue' % x, 300, 20, F_VALUE), -3 if two else 3)
    for x, name in (('Aog', 'AgOpenGPS'), ('Implement', 'Implement'), ('SectionControl', 'Section\ncontrol'),
                    ('Field', 'Field'), ('Guidance', 'Guidance'), ('SectionsOn', 'Sections on')):
        add_row(x, name)
    def rows(names, y, step=38):
        ch = []
        top = (step - 20) // 2
        for x in names:
            d, lab, val, ly = ROWS[x]
            ch += [(d, 16, y + top), (lab, 42, y + top + ly), (val, 164, y + top + 1), (SEP, 16, y + step)]; y += step
        return ch

    def glyphs(prefix, H, W=70):
        def block(name, ht, fill, line=None):
            return new(prefix + name, rect, W, ht, fill, line or LineSep, 0 if line else 0x0F)
        def mark(name): return new(prefix + name, rect, W, 4, FillBlack, LineSep)
        on = block('GlyphOnBlock', H, FillGreen)
        off = block('GlyphOffBlock', H, FillWhite, LineGrey2)
        son = block('GlyphShouldOnBlock', H - 6, FillWhite, LineRed2); sonm = mark('GlyphShouldOnMark')
        soff = block('GlyphShouldOffBlock', H - 6, FillAmber); soffm = mark('GlyphShouldOffMark')
        new(prefix + 'GlyphOn', container, W, H, 0, [(on, 0, 0)])
        new(prefix + 'GlyphOff', container, W, H, 0, [(off, 0, 0)])
        new(prefix + 'GlyphShouldOn', container, W, H, 0, [(son, 0, 0), (sonm, 0, H - 4)])
        new(prefix + 'GlyphShouldOff', container, W, H, 0, [(soff, 0, 0), (soffm, 0, H - 4)])
        man = block('GlyphManualBlock', H, FillGrey)
        new(prefix + 'GlyphManual', container, W, H, 0, [(man, 0, 0)])

    def slots(prefix, y):
        base = P.alloc(prefix + 'Slot0', 64)
        for k in range(64): P.add(base + k, pointer(base + k, NULL))
        return [(base + k, 16 + 75*k if k < 6 else 16, y) for k in range(64)]

    glyphs('Home', 30)
    HomeSectionsCount = out('HomeSectionsCount', 190, 20, F_VALUE)
    HomeSpeed = out('HomeSpeed', 208, 28, F_BIG, just=2)
    HomeWidth = out('HomeWidth', 448, 18, F_HINT, just=1)
    HomeHint = out('HomeHint', 448, 40, F_HINT, just=1, multi=True)
    HOME_STEP = 32  # Six rows; the fifth, Task, is added at the end
    home = (hdr('AOG Task Controller') + rows(('Aog', 'Implement', 'SectionControl', 'Field'), 50, HOME_STEP) +
            rows(('Guidance',), 50 + 5 * HOME_STEP, HOME_STEP) +
            [(PicTractor, 212, 244), (HomeSectionsCount, 16, 262), (HomeSpeed, 256, 256), (BOOM, 16, 300),
             (HomeWidth, 16, 342), (HomeHint, 16, 384)] + slots('Home', 306) + [(ProblemBox, 16, 372)])

    glyphs('Sections', 40)
    SectionsName = out('SectionsName', 448, 20, F_VALUE)
    P.alloc()  # unused: was SectionsOffset
    SectionsWidth = out('SectionsWidth', 448, 14, F_HINT, just=1)
    with P.ids_from(BOOM_IDS):
        # One page per implement with sections: the title says which ("Sections 1/3"); the name gets its own line
        SectionsTitle = out('SectionsTitle', 320, 28, F_TITLE, initial='Sections')
        # Its own line under the bar, so the app can hide it while the boom rows are up (Home keeps BOOM)
        SectionsBoomLine = new('SectionsBoomLine', rect, 445, 6, FillDark, LineSep)

        # Mount diagram: the tractor seen from above with its front to the left, the implement as a box, a ring for a
        # drawbar hitch and the distances over the lines; the app places the parts for front, rear or trailed
        MountTractor = new('MountTractor', picture, pic_img(56, 56, draw_tractor, turn=90), 56)
        MountBox = new('MountBox', rect, 36, 28, FillGrey, LineDim)
        MountHitch = new('MountHitch', rect, 6, 6, FillDark, LineNone)  # the drawbar's pin
        # No border: the VT draws the fill inside the line width, which would leave nothing of a 2 px line
        MountLine1 = new('MountLine1', rect, 0, 2, FillDark, LineNone)
        MountLine2 = new('MountLine2', rect, 0, 2, FillDark, LineNone)
        MountLine3 = new('MountLine3', rect, 0, 2, FillDark, LineNone)
        MountWheel = new('MountWheel', ellipse, 12, 12, FillWhite, LineDim)  # at the reference point, usually the axle
        MountText1 = out('MountText1', 56, 14, F_HINT, just=1)
        MountText2 = out('MountText2', 56, 14, F_HINT, just=1)
        MountText3 = out('MountText3', 56, 14, F_HINT, just=1)
        # 64 high: 8 px above and below the tractor, to move it sideways when the implement is shifted
        MountDiagram = new('MountDiagram', container, 264, 64, 0, [(MountTractor, 208, 4), (MountBox, 0, 18), (MountHitch, 0, 29),
                                                                 (MountLine1, 40, 31), (MountLine2, 0, 31), (MountLine3, 0, 31), (MountWheel, 0, 26),
                                                                 (MountText1, 94, 12), (MountText2, 0, 12), (MountText3, 0, 12)])

        # The booms in rows, side by side when they share an offset, each named over its cells, cells to scale; the
        # app sizes, places and colours them
        BOOM_ROWS, BOOM_CELLS = 6, 64
        BoomLabel0 = out('BoomLabel0', 144, 14, F_SMALL, n=BOOM_ROWS)
        BoomGap0 = out('BoomGap0', 44, 14, F_SMALL, n=BOOM_ROWS - 1)
        BoomSep0 = P.alloc('BoomSep0', BOOM_ROWS - 1)
        for k in range(BOOM_ROWS - 1): P.add(BoomSep0 + k, rect(BoomSep0 + k, 0, 0, FillDark, LineNone))
        BoomCell0 = P.alloc('BoomCell0', BOOM_CELLS)
        for k in range(BOOM_CELLS): P.add(BoomCell0 + k, rect(BoomCell0 + k, 0, 0, FillWhite, LineGrey2, 0))
        BoomRows = new('BoomRows', container, 448, 96, 1, [(BoomLabel0 + r, 46, r * 16) for r in range(BOOM_ROWS)] +
                       [(BoomGap0 + g, 0, g * 16 + 8) for g in range(BOOM_ROWS - 1)] + [(BoomSep0 + k, 46, 0) for k in range(BOOM_ROWS - 1)] +
                       [(BoomCell0 + c, 46, 0) for c in range(BOOM_CELLS)])
    SectionsHint = out('SectionsHint', 448, 40, F_HINT, just=1, multi=True)
    with P.ids_from(BOOM_IDS): SectionsHidden = out('SectionsHidden', 448, 20, F_ACTIVE, just=1)  # when booms or sections do not fit
    legend = []
    mark16 = new(None, rect, 16, 4, FillBlack, LineSep)
    for x, text_, shape, marked in ((16, 'On', new(None, rect, 16, 16, FillGreen, LineSep), False),
                                    (66, 'Off', new(None, rect, 16, 16, FillWhite, LineGrey2, 0), False),
                                    (124, 'Manual', new(None, rect, 16, 16, FillGrey, LineSep), False),
                                    (206, 'Should be on', new(None, rect, 16, 10, FillWhite, LineRed2, 0), True),
                                    (336, 'Should be off', new(None, rect, 16, 10, FillAmber, LineSep), True)):
        legend += [(shape, x, 264), (label(8 * len(text_) + 8, 14, F_HINT, text_), x + 22, 266)]
        if marked: legend.append((mark16, x, 276))
    section_slots = slots('Sections', 190)
    SectionsNumber0 = out('SectionsNumber0', 24, 16, F_NUM, just=1, n=64)
    numbers = [(SectionsNumber0 + k, 16 + 75*k if k < 6 else 16, 202) for k in range(64)]
    TapButton0 = P.alloc('TapButton0', 64)
    # Button options 2-5 (transparent, no border, ...) need VT version 4; older VTs may reject the pool for them
    # They cover the bar, so each draws its section's bar and number again. The face of a button with a border is
    # 8 px smaller than the button: 48 high leaves room for the 40 px bar
    for k in range(64): P.add(TapButton0 + k, button(TapButton0 + k, 70, 48, WHITE, k + 1, 0, [(section_slots[k][0], 0, 0), (SectionsNumber0 + k, 19, 12)]))
    DeveloperTapLayer = new('DeveloperTapLayer', container, 445, 48, 1, [(TapButton0 + k, 0, 0) for k in range(64)])
    P.alloc()  # unused: was the fixed page title
    sections = ([(HEADER_BAR, 0, 0), (SectionsTitle, 12, 10), (HeaderDot, 336, 14), (HeaderStatus, 358, 12)] +
                [(SectionsName, 16, 50), (MountDiagram, 200, 70), (SectionsBoomLine, 16, 184), (SectionsWidth, 16, 238)] + legend +
                rows(('SectionControl', 'SectionsOn'), 294) + [(SectionsHint, 16, 408), (SectionsHidden, 16, 452)] + section_slots + numbers +
                [(BoomRows, 16, 136), (DeveloperTapLayer, 16, 186), (ProblemBox, 16, 372)])

    EventDot0 = P.alloc('EventDot0', 8)
    for n in range(8): P.add(EventDot0 + n, ellipse(EventDot0 + n, 20, 20, FillWhite, LineSep))
    ev = {'Dot': EventDot0}
    for k, w, ht, f in (('Time', 60, 20, F_TIME), ('Title', 352, 20, F_VALUE), ('Detail', 352, 14, F_LABEL), ('Active', 48, 14, F_ACTIVE)):
        ev[k] = out('Event%s0' % k, w, ht, f, n=8)
    events = hdr('Events')
    for n in range(8):
        y = 52 + 44*n
        events += [(ev['Dot'] + n, 16, y + 4), (ev['Time'] + n, 44, y + 6), (ev['Title'] + n, 112, y + 6),
                   (ev['Detail'] + n, 112, y + 26), (SEP, 16, y + 43), (ev['Active'] + n, 44, y + 26)]
    events.append((label(448, 28, F_HINT, 'Newest at the top. The list starts empty\nwhen the task controller starts.', 1, True), 16, 418))

    # Six device rows, filled by the app from what is on the bus; more devices go on further pages ("Devices 1/2")
    DEV_ROWS, DEV_ROW_H, DEV_TOP = 6, 64, 50
    DevicesTitle = out('DevicesTitle', 320, 28, F_TITLE, initial='Devices')
    devices = [(HEADER_BAR, 0, 0), (DevicesTitle, 12, 10), (HeaderDot, 336, 14), (HeaderStatus, 358, 12)]
    DevDot0 = P.alloc('DevDot0', DEV_ROWS)
    for k in range(DEV_ROWS): P.add(DevDot0 + k, ellipse(DevDot0 + k, 20, 20, FillGrey, LineSep))
    DevPicture0 = P.alloc('DevPicture0', DEV_ROWS)
    for k in range(DEV_ROWS): ref(PicImplement); P.add(DevPicture0 + k, pointer(DevPicture0 + k, PicImplement))
    DevName0 = out('DevName0', 348, 20, F_VALUE, n=DEV_ROWS)
    DevLineA0 = out('DevLineA0', 376, 14, F_LABEL, n=DEV_ROWS)
    DevLineB0 = out('DevLineB0', 376, 14, F_LABEL, n=DEV_ROWS)
    DevButtonGroup0 = P.alloc('DevButtonGroup0', DEV_ROWS, fixed=10900)  # Fixed, so the IDs below do not move
    # One line per gap, so the app can hide the one under the last row of a page
    DevSeparator0 = P.alloc('DevSeparator0', DEV_ROWS - 1)
    for k in range(DEV_ROWS - 1): P.add(DevSeparator0 + k, hline(DevSeparator0 + k, 448, 1, LineSep))
    for k in range(DEV_ROWS):
        y = DEV_TOP + k * DEV_ROW_H
        devices += [(DevButtonGroup0 + k, 16, y), (DevDot0 + k, 88, y), (DevName0 + k, 116, y + 1),
                    (DevLineA0 + k, 88, y + 24), (DevLineB0 + k, 88, y + 40)]
        if k < DEV_ROWS - 1:
            devices.append((DevSeparator0 + k, 16, y + DEV_ROW_H - 2))
    devices.append((label(448, 40, F_HINT, 'Tap a picture for all data of that device.\nIt helps when you ask for help.', 1, True), 16, DEV_TOP + DEV_ROWS * DEV_ROW_H + 4))

    SetScOnConnect = new('SetScOnConnect', boolean, 40, F_VALUE, 0); SetScOnField = new('SetScOnField', boolean, 40, F_VALUE, 0)
    SetTecu = new('SetTecu', boolean, 40, F_VALUE, 0); SetNmea = new('SetNmea', boolean, 40, F_VALUE, 0)
    SetTecuDetail = out('SetTecuDetail', 296, 14, F_LABEL)
    SetAbout1 = out('SetAbout1', 448, 20, F_VALUE); SetAbout2 = out('SetAbout2', 448, 14, F_LABEL)
    # Item 0 is automatic and item n is number n, so the list's value is the setting itself
    number_items = [label(92, 20, F_VALUE, 'Auto' if n == 0 else str(n), 1) for n in range(33)]
    SetTecuNumber = new('SetTecuNumber', ilist, 92, 20, number_items)
    SetTcNumber = new('SetTcNumber', ilist, 92, 20, number_items); SetTcNumberDetail = out('SetTcNumberDetail', 296, 14, F_LABEL)
    settings = hdr('Settings'); y = 52
    def group(title):
        nonlocal y
        settings.append((label(448, 14, F_GROUP, title), 16, y)); y += 18
    def setting(title, box, detail=None, w=392):
        nonlocal y
        settings.extend([(label(w, 20, F_VALUE, title), 16, y + 5), (box, 424, y + 2)])
        if detail: settings.append((detail, 16, y + 27))
        y += 46; settings.append((SEP, 16, y - 1))
    def number_list(box):  # An Input List has no frame of its own
        settings.extend([(new(None, rect, 100, 32, FillWhite, LineGrey2, 0), 316, y + 6), (box, 320, y + 12)])
    group('Task controller')
    number_list(SetTcNumber)
    settings.extend([(label(296, 20, F_VALUE, 'Number on the bus'), 16, y + 5), (SetTcNumberDetail, 16, y + 27)])
    y += 46; settings.append((SEP, 16, y - 1))
    setting('Section control on connect', SetScOnConnect, label(392, 14, F_LABEL, 'When an implement connects'))
    setting('Section control on field', SetScOnField, label(392, 14, F_LABEL, 'When AgOpenGPS opens a field'))
    y += 8; group('Send to the implement')
    number_list(SetTecuNumber)
    setting('Speed (Tractor ECU)', SetTecu, SetTecuDetail, 296)
    setting('GPS course and speed (NMEA 2000)', SetNmea, label(392, 14, F_LABEL, 'Needs the Tractor ECU'))
    y += 8; group('About')
    settings += [(SetAbout1, 16, y + 2), (SetAbout2, 16, y + 24),
                 (out('SetHint', 448, 14, F_HINT, just=1), 16, y + 46)]
    TestSpeed = new('TestSpeed', inum, 80, 22, F_VALUE, 0, 300, 0.1, 1)
    DeveloperGroup = new('DeveloperGroup', container, 448, 62, 1, [
        (label(448, 14, F_GROUP, 'Developer mode'), 0, 0), (label(280, 20, F_VALUE, 'Test speed'), 0, 23), (TestSpeed, 300, 20),
        (label(48, 20, F_VALUE, 'km/h'), 388, 23),
        (label(448, 14, F_LABEL, 'Hold Settings 5 s to leave.'), 0, 45)])
    settings.append((DeveloperGroup, 16, 416))

    AlarmText = out('AlarmText', 448, 120, F_VALUE, just=1, multi=True)
    alarm_ch = [(new(None, rect, 480, 44, FillRed, LineSep), 0, 0), (label(400, 28, F_TITLE, 'Alarm'), 12, 9),
                (PicWarning, 192, 64), (label(448, 32, F_ALARM, 'AgOpenGPS lost', 1), 16, 176), (AlarmText, 16, 240)]

    # Soft keys: 60x60 bitmaps shown 1:1 after the 0.75 soft key scale (80 design px)
    key_defs = (('KeyHome', draw_home, 'Home'), ('KeySections', draw_sections, 'Sections'),
                ('KeyDevices', draw_devices, 'Devices'), ('KeyEvents', draw_events, 'Events'),
                ('KeySettings', draw_settings, 'Settings'), ('KeyRate', draw_rate, 'Rate'),
                ('KeyAlarmHome', None, 'Home'), ('KeyAllOff', draw_alloff, 'All off'))
    key_ids = {}; icons = {}
    for code, (name, fn, caption) in enumerate(key_defs):
        if fn is None: pic = icons['KeyHome']
        else:
            pic = icons[name] = new(None, picture, icon(fn, caption, (255,255,255), (204,0,0) if name == 'KeyAllOff' else (51,51,51)), 80)
        key_ids[name] = new(name, key, RED if name == 'KeyAllOff' else DARK, code + 1, [(pic, 0, 0)], fixed=5000 + code)
    KeyTask = P.alloc('KeyTask', fixed=5008)  # Added after the task page: its picture's ID must not move the others
    new('SoftKeyMaskMain', skmask, DARK, [key_ids[k[0]] for k in key_defs[:5]] + [KeyTask], fixed=4000)
    new('SoftKeyMaskRate', skmask, DARK, [key_ids[k[0]] for k in key_defs[:5]] + [KeyTask, key_ids['KeyRate']], fixed=4001)
    new('SoftKeyMaskAlarm', skmask, DARK, [key_ids['KeyAlarmHome'], key_ids['KeyAllOff']], fixed=4100)

    masks = {'MaskHome': home, 'MaskSettings': settings, 'MaskDevices': devices, 'MaskSections': sections, 'MaskEvents': events}
    for i, (name, ch) in enumerate(masks.items(), 1000):
        new(name, mask, WHITE, 4000, ch, fixed=i)
    new('MaskAlarm', alarm, WHITE, 4100, 1, 1, alarm_ch, fixed=1100)

    logo = new(None, picture, svg_pic(HERE / 'logo.svg', 80), 80, 0)
    new('WorkingSet', workingset, 7, 1000, [(logo, 0, 0), (TileDot, 54, 54)], ['en'], fixed=0)

    F_SOURCE = P.font(BLACK, 2, 1)
    RateElement0 = out('RateElement0', 152, 14, F_SOURCE, n=8)
    RateType0 = out('RateType0', 152, 14, F_LABEL, n=8)
    RateSource0 = out('RateSource0', 136, 14, F_SOURCE, just=1, n=8)
    RateNow0 = out('RateNow0', 136, 28, F_SOURCE, multi=True, n=8)
    RateElementButton0 = P.alloc('RateElementButton0', 8)
    RateSourceButton0 = P.alloc('RateSourceButton0', 8)
    RateRow0 = P.alloc('RateRow0', 8)
    for k in range(8):
        P.add(RateElementButton0 + k, button(RateElementButton0 + k, 160, 38, WHITE, 31 + k, 0, [(RateElement0 + k, 0, 4), (RateType0 + k, 0, 20)]))
        P.add(RateSourceButton0 + k, button(RateSourceButton0 + k, 144, 34, LIGHT, 20 + k, 0, [(RateSource0 + k, 0, 6)]))
        P.add(RateRow0 + k, container(RateRow0 + k, 448, 40, 1, [(RateElementButton0 + k, 0, 1),
                                                                  (RateSourceButton0 + k, 160, 2), (RateNow0 + k, 312, 5), (SEP, 0, 39)]))
    RatePrev = new('RatePrev', button, 88, 40, LIGHT, 28, 0, [(label(80, 20, F_VALUE, 'Prev', 1), 0, 6)])
    RateNext = new('RateNext', button, 88, 40, LIGHT, 29, 0, [(label(80, 20, F_VALUE, 'Next', 1), 0, 6)])
    RatePageText = out('RatePageText', 84, 20, F_VALUE, just=1)
    RatePaging = new('RatePaging', container, 272, 40, 1, [(RatePrev, 0, 0), (RatePageText, 94, 10), (RateNext, 184, 0)])
    RateAskAgain = new('RateAskAgain', button, 144, 40, LIGHT, 30, 0, [(label(136, 20, F_VALUE, 'Ask again', 1), 0, 6)])
    RateAskAgainGroup = new('RateAskAgainGroup', container, 144, 40, 1, [(RateAskAgain, 0, 0)])
    RateWarning = out('RateWarning', 448, 42, F_HINT, just=1, multi=True)
    rate = hdr('Rate sources') + [(label(448 - x + 16, 14, F_GROUP, t), x, 50) for t, x in (('Element', 16), ('Source', 176), ('Now', 328))]
    rate += [(RateRow0 + k, 16, 68 + 40*k) for k in range(8)] + [(RateWarning, 16, 390), (RatePaging, 16, 434), (RateAskAgainGroup, 320, 434)]
    masks['MaskRate'] = rate
    new('MaskRate', mask, WHITE, 4000, rate, fixed=1005)

    # Objects added from here on start at 10600, so the IDs above never move
    assert P.nxt <= 10600, P.nxt
    P.nxt = 10600
    P.add(KeyTask, key(KeyTask, DARK, 9, [(new(None, picture, icon(draw_task, 'Task'), 80), 0, 0)]))

    # One implement per page, eight totals each; more go on further pages ("Task 1/2")
    TaskTitle = out('TaskTitle', 320, 28, F_TITLE, initial='Task')
    TaskField = out('TaskField', 448, 20, F_VALUE)
    TaskState = out('TaskState', 448, 20, F_VALUE)
    TaskStarted = out('TaskStarted', 448, 14, F_LABEL)
    TaskImplement = out('TaskImplement', 448, 20, F_VALUE)
    TaskTotal0 = out('TaskTotal0', 216, 14, F_LABEL, n=10)
    TaskValue0 = out('TaskValue0', 200, 20, F_VALUE, just=2, n=10)
    TaskTotalRow0 = P.alloc('TaskTotalRow0', 10)
    for k in range(10):
        P.add(TaskTotalRow0 + k, container(TaskTotalRow0 + k, 432, 22, 1, [(TaskTotal0 + k, 0, 5), (TaskValue0 + k, 232, 2)]))
    TaskFinishText = out('TaskFinishText', 184, 20, F_VALUE, just=1, initial='Finish task')
    TaskFinish = new('TaskFinish', button, 192, 40, LIGHT, 40, 0, [(TaskFinishText, 0, 6)])
    TaskFinishGroup = new('TaskFinishGroup', container, 192, 40, 1, [(TaskFinish, 0, 0)])
    task = [(HEADER_BAR, 0, 0), (TaskTitle, 12, 10), (HeaderDot, 336, 14), (HeaderStatus, 358, 12),
            (TaskField, 16, 54), (TaskState, 16, 78), (TaskStarted, 16, 102), (SEP, 16, 122), (TaskImplement, 16, 130)]
    # Rows 8 and 9 stay in the pool unshown, so no later ID moves
    task += [(TaskTotalRow0 + k, 32, 156 + 22*k) for k in range(8)] + [(SEP, 16, 382), (TaskFinishGroup, 272, 78)]
    masks['MaskTask'] = task
    new('MaskTask', mask, WHITE, 4000, task, fixed=1006)

    add_row('Task', 'Task')
    home += rows(('Task',), 50 + 4 * HOME_STEP, HOME_STEP)
    P.objs[P.names['MaskHome']] = mask(P.names['MaskHome'], WHITE, 4000, home)

    F_OFF = P.font(MID, 3, 1, 'FontButtonOff')
    F_ON = P.font(BLACK, 3, 1, 'FontButtonOn')
    TaskImportText = out('TaskImportText', 136, 20, F_OFF, just=1, text='Import')
    TaskImport = new('TaskImport', button, 144, 40, LIGHT, 41, 0, [(TaskImportText, 0, 6)])
    TaskImportStatus = out('TaskImportStatus', 448, 14, F_SOURCE)
    task += [(TaskImportStatus, 16, 402), (TaskImport, 168, 434)]
    P.objs[P.names['MaskTask']] = mask(P.names['MaskTask'], WHITE, 4000, task)

    TaskPrev = new('TaskPrev', button, 88, 40, LIGHT, 42, 0, [(label(80, 20, F_VALUE, 'Prev', 1), 0, 6)])
    TaskNext = new('TaskNext', button, 88, 40, LIGHT, 43, 0, [(label(80, 20, F_VALUE, 'Next', 1), 0, 6)])
    TaskPageText = out('TaskPageText', 84, 20, F_VALUE, just=1)
    TaskPaging = new('TaskPaging', container, 272, 40, 1, [(TaskPrev, 0, 0), (TaskPageText, 94, 10), (TaskNext, 184, 0)])
    TaskListOpen = new('TaskListOpen', button, 144, 40, LIGHT, 44, 0, [(label(136, 20, F_VALUE, 'Task list', 1), 0, 6)])
    TaskListGroup = new('TaskListGroup', container, 144, 40, 1, [(TaskListOpen, 0, 0)])
    task += [(TaskPaging, 104, 338), (TaskListGroup, 16, 434)]
    P.objs[P.names['MaskTask']] = mask(P.names['MaskTask'], WHITE, 4000, task)

    TaskListTitle = out('TaskListTitle', 320, 28, F_TITLE, initial='Task list')
    TaskListWork = out('TaskListWork', 448, 14, F_SOURCE)
    TaskListNoneState = out('TaskListNoneState', 96, 14, F_LABEL, just=2)
    TaskListNone = new('TaskListNone', button, 448, 34, LIGHT, 45, 0, [(label(240, 20, F_VALUE, 'No office task'), 8, 3), (TaskListNoneState, 336, 6)])
    TaskListNoneGroup = new('TaskListNoneGroup', container, 448, 34, 1, [(TaskListNone, 0, 0)])
    TaskListName0 = out('TaskListName0', 420, 20, F_VALUE, n=7)
    TaskListField0 = out('TaskListField0', 320, 14, F_LABEL, n=7)
    TaskListState0 = out('TaskListState0', 96, 14, F_LABEL, just=2, n=7)
    TaskListButton0 = P.alloc('TaskListButton0', 7)
    TaskListRow0 = P.alloc('TaskListRow0', 7)
    for k in range(7):
        P.add(TaskListButton0 + k, button(TaskListButton0 + k, 448, 42, LIGHT, 46 + k, 0, [(TaskListName0 + k, 8, 0), (TaskListField0 + k, 8, 20), (TaskListState0 + k, 336, 20)]))
        P.add(TaskListRow0 + k, container(TaskListRow0 + k, 448, 42, 1, [(TaskListButton0 + k, 0, 0)]))
    TaskListPrev = new('TaskListPrev', button, 88, 40, LIGHT, 53, 0, [(label(80, 20, F_VALUE, 'Prev', 1), 0, 6)])
    TaskListNext = new('TaskListNext', button, 88, 40, LIGHT, 54, 0, [(label(80, 20, F_VALUE, 'Next', 1), 0, 6)])
    TaskListPageText = out('TaskListPageText', 84, 20, F_VALUE, just=1)
    TaskListPaging = new('TaskListPaging', container, 272, 40, 1, [(TaskListPrev, 0, 0), (TaskListPageText, 94, 10), (TaskListNext, 184, 0)])
    TaskListBack = new('TaskListBack', button, 144, 40, LIGHT, 55, 0, [(label(136, 20, F_VALUE, 'Back', 1), 0, 6)])
    taskList = [(HEADER_BAR, 0, 0), (TaskListTitle, 12, 10), (HeaderDot, 336, 14), (HeaderStatus, 358, 12), (TaskListWork, 16, 52), (TaskListNoneGroup, 16, 70)]
    taskList += [(TaskListRow0 + k, 16, 108 + 44*k) for k in range(7)] + [(TaskListPaging, 16, 434), (TaskListBack, 320, 434)]
    masks['MaskTaskList'] = taskList
    new('MaskTaskList', mask, WHITE, 4000, taskList, fixed=1007)
    assert P.nxt <= 10800, P.nxt  # Taken from there on by other pages

    # The picture in a device row is a button; the container hides it on an empty row
    P.nxt = 10900 + DEV_ROWS
    DevButton0 = P.alloc('DevButton0', DEV_ROWS)
    for k in range(DEV_ROWS):
        P.add(DevButton0 + k, button(DevButton0 + k, 68, 60, WHITE, 56 + k, 0, [(DevPicture0 + k, 2, -2)]))
        P.add(DevButtonGroup0 + k, container(DevButtonGroup0 + k, 68, 60, 1, [(DevButton0 + k, 0, 0)]))

    # Everything known about one device, as lines of a label and a text
    DETAIL_ROWS = 21
    DetailsTitle = out('DetailsTitle', 320, 28, F_TITLE, initial='Device')
    DetailLabel0 = out('DetailLabel0', 104, 14, F_GROUP, n=DETAIL_ROWS)
    DetailValue0 = out('DetailValue0', 344, 14, F_LABEL, n=DETAIL_ROWS)
    DetailsBack = new('DetailsBack', button, 104, 40, LIGHT, 62, 0, [(label(96, 20, F_VALUE, 'Back', 1), 0, 6)])
    DetailsNext = new('DetailsNext', button, 104, 40, LIGHT, 63, 0, [(label(96, 20, F_VALUE, 'More', 1), 0, 6)])
    DetailsNextGroup = new('DetailsNextGroup', container, 104, 40, 1, [(DetailsNext, 0, 0)])
    DetailsPageText = out('DetailsPageText', 100, 20, F_VALUE, just=1)
    details = [(HEADER_BAR, 0, 0), (DetailsTitle, 12, 10), (HeaderDot, 336, 14), (HeaderStatus, 358, 12)]
    for k in range(DETAIL_ROWS):
        details += [(DetailLabel0 + k, 16, 50 + 18*k), (DetailValue0 + k, 120, 50 + 18*k)]
    details += [(DetailsBack, 16, 434), (DetailsPageText, 190, 444), (DetailsNextGroup, 360, 434)]
    masks['MaskDeviceDetails'] = details
    new('MaskDeviceDetails', mask, WHITE, 4000, details, fixed=1008)

    check(P, masks)
    return P


REQUIRED = '''WorkingSet MaskHome MaskSettings MaskDevices MaskSections MaskEvents MaskAlarm SoftKeyMaskMain SoftKeyMaskAlarm
KeyHome KeySections KeyDevices KeyEvents KeySettings KeyRate KeyAlarmHome KeyAllOff
FillGreen FillGrey FillRed FillAmber FillWhite FillDark LineGrey1 LineGrey2 LineRed1 LineRed2
FontNumberLarge FontNumberSmall TileDot HeaderDot HeaderStatus ProblemBox ProblemText
RowAogDot RowAogValue RowImplementDot RowImplementValue RowSectionControlDot RowSectionControlValue RowFieldDot RowFieldValue
RowGuidanceDot RowGuidanceValue RowTaskDot RowTaskValue RowSectionsOnDot RowSectionsOnValue
HomeSectionsCount HomeSpeed HomeWidth HomeHint HomeSlot0 SectionsTitle SectionsName SectionsWidth SectionsHint SectionsSlot0
SectionsBoomLine LineDark MountDiagram MountTractor MountBox MountHitch MountLine1 MountLine2 MountLine3 MountWheel MountText1 MountText2 MountText3
BoomRows BoomLabel0 BoomGap0 BoomSep0 BoomCell0 SectionsHidden
SectionsNumber0 DeveloperTapLayer TapButton0 HeaderBar FillDeveloper SetHint EventDot0 EventTime0 EventTitle0 EventDetail0 EventActive0
MaskDeviceDetails DetailsTitle DetailLabel0 DetailValue0 DetailsBack DetailsNext DetailsNextGroup DetailsPageText DevButtonGroup0 DevButton0
DevicesTitle DevDot0 DevPicture0 DevName0 DevLineA0 DevLineB0 DevSeparator0 PicTractor PicTaskController PicTerminal
PicSeeder PicSprayer PicSpreader PicCultivator PicImplement
SetTcNumber SetTcNumberDetail SetScOnConnect SetScOnField SetTecu SetTecuNumber SetTecuDetail SetNmea SetAbout1 SetAbout2 DeveloperGroup TestSpeed AlarmText
MaskRate SoftKeyMaskRate RateElement0 RateType0 RateSource0 RateNow0 RateElementButton0 RateSourceButton0 RateRow0 RatePrev RateNext RatePageText RatePaging RateAskAgain RateAskAgainGroup RateWarning
MaskTask KeyTask TaskTitle TaskField TaskState TaskStarted TaskImplement TaskTotal0 TaskValue0 TaskTotalRow0 TaskFinish TaskFinishText TaskFinishGroup
TaskImport TaskImportText TaskImportStatus FontButtonOff FontButtonOn
TaskPrev TaskNext TaskPageText TaskPaging TaskListOpen TaskListGroup MaskTaskList TaskListTitle TaskListWork TaskListNoneState TaskListNone TaskListNoneGroup TaskListName0 TaskListField0 TaskListState0 TaskListButton0 TaskListRow0 TaskListPrev TaskListNext TaskListPageText TaskListPaging TaskListBack'''.split()
for _p in ('Home', 'Sections'):
    REQUIRED += [_p + 'Glyph' + g + s for g in ('On', 'Off', 'ShouldOn', 'ShouldOff', 'Manual') for s in ('', 'Block')]
    REQUIRED += [_p + 'GlyphShouldOnMark', _p + 'GlyphShouldOffMark']
ARRAYS = {'BoomLabel0': 6, 'BoomGap0': 5, 'BoomSep0': 5, 'BoomCell0': 64, 'HomeSlot0': 64, 'SectionsSlot0': 64, 'SectionsNumber0': 64, 'TapButton0': 64,
          'EventDot0': 8, 'EventTime0': 8, 'EventTitle0': 8, 'EventDetail0': 8, 'EventActive0': 8,
          'DevButtonGroup0': 6, 'DevButton0': 6, 'DetailLabel0': 21, 'DetailValue0': 21,
          'DevDot0': 6, 'DevPicture0': 6, 'DevName0': 6, 'DevLineA0': 6, 'DevLineB0': 6, 'DevSeparator0': 5,
          'RateElement0': 8, 'RateType0': 8, 'RateSource0': 8, 'RateNow0': 8, 'RateElementButton0': 8, 'RateSourceButton0': 8, 'RateRow0': 8,
          'TaskTotal0': 10, 'TaskValue0': 10, 'TaskTotalRow0': 10,
          'TaskListName0': 7, 'TaskListField0': 7, 'TaskListState0': 7, 'TaskListButton0': 7, 'TaskListRow0': 7}
MULTILINE = {'ProblemText', 'HomeHint', 'SectionsHint', 'AlarmText', 'RateNow0', 'RateWarning'}


def check(P, masks):
    assert 0 in P.objs and all(i <= 65534 for i in P.objs)
    missing = [r for r in REFS if r not in P.objs]
    assert not missing, sorted(set(missing))
    assert not [n for n in REQUIRED if n not in P.names], [n for n in REQUIRED if n not in P.names]
    assert set(P.cols) == MULTILINE, P.cols
    assert all(n in P.names for n in P.lens)
    for name, n in ARRAYS.items():
        assert P.sizes[name] == n and all(P.names[name] + k in P.objs for k in range(n)), name
    for ch in masks.values():
        assert all(P.names[n] in [k[0] for k in ch] for n in ('HeaderDot', 'HeaderStatus'))
    for ch in (masks['MaskHome'], masks['MaskSections']):
        assert all(P.names[n] in [k[0] for k in ch] for n in ('RowSectionControlDot', 'RowSectionControlValue', 'ProblemBox'))
    for ch in masks.values(): assert len(ch) <= 255


def serialise(P):
    pool = b''.join(P.objs[i] for i in sorted(P.objs))
    lines = ['// Generated by the VT pool generator. Do not edit.', '#pragma once', '',
             '#define ISO_DESIGNATOR_WIDTH 160', '#define ISO_DESIGNATOR_HEIGHT 80', '#define ISO_MASK_SIZE 480', '']
    lines += ['#define %s %d' % kv for kv in P.names.items()] + ['']
    lines += ['#define %s_LEN %d' % kv for kv in P.lens.items()] + ['']
    lines += ['#define %s_COLS %d' % kv for kv in P.cols.items()] + ['']
    lines += ['#define %s_COUNT %d' % kv for kv in ARRAYS.items()]
    return pool, '\n'.join(lines) + '\n'


def main():
    try: bold(11)
    except OSError: sys.exit('Install the DejaVu Sans Bold font (fonts-dejavu-core on Debian and Ubuntu)')
    P = build()
    pool, header = serialise(P)
    (HERE / 'AOG_TC.iop').write_bytes(pool)
    with open(HERE / 'AOG_TC.iop.h', 'w', newline='\n') as f: f.write(header)
    print(len(P.objs), 'objects,', len(pool), 'bytes')


if __name__ == '__main__':
    main()
