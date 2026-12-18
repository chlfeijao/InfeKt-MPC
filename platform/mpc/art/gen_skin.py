#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Infekted TI: builds the MPC skin (Plugin Skins/) from our own panel renderer.

    python3 platform/mpc/art/gen_skin.py            # -> platform/mpc/InfeKt/skins/ (TUI.json, Q-Links.json, images)
    python3 platform/mpc/art/gen_skin.py --preview DIR   # also writes what each page looks like (PNG)

Every picture is drawn by render_panel.py (no SDK UI kit): one background per page (chassis, wood
cheeks, section plates, captions), a knob film strip, button and LED pictures. TUI.json places them:

  * 5 function keys: OSC/MIX, FILT/ENV, MOD/ARP, EFFECTS, BROWSER. A key with several units (OSC 1-3,
    LFO 1-3, matrix, arp, FX 1-2 + shimmer) has one sub-tab per unit, picked by the LED selector in the
    page header (bound to the MPC's CurrentSubTab handle) or by pressing the function key again.
  * Each section is one Q-Link row (top-left 13-16, top-right 9-12, bottom-left 5-8, bottom-right 1-4,
    Bank Direction RowTopDown): on a 4-knob MPC (Key 61/37) touching a knob brings its section to the knobs.
  * The patch name on the LCD and every knob's value are live text drawn by the MPC (Titillium Web).

The JSON is written with the SDK's own serializer (tools/gen_ui.py), which keeps the duplicate "version"
keys the MPC's overlay widgets need.
"""
import os
import re
import shutil
import sys

from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
PLUG = os.path.join(ROOT, "platform", "mpc", "InfeKt")
SKINS = os.path.join(PLUG, "skins")
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "third_party", "mpc-plugin-sdk", "tools"))

import render_panel as rp  # noqa: E402
from gen_ui import (Obj, obj, action, dump_json, entry, component_definition, knob_filmstrip_data, button_data,  # noqa: E402
                    label_data, focus_data, control_actions, overlay_component, knob_overlay_data, menu_overlay_data)

# ------------------------------------------------------------------ parameters --------------------------------
TABLES = os.path.join(PLUG, "src", "infekt_tables.h")
# after the 192 patch parameters, in InfektedTI.cpp's order
NAME, MAXV, CUR, PAGE, LETTER, DRIVE, ENTER, BACK, RESCAN, HILITE = range(192, 202)
ROW0, ICON0 = 202, 210
PATH, STATUS = 218, 219
IMPORT = 220
FAV, FAVTEXT = 221, 222
L_CUR, L_PAGE, R_CUR, R_PAGE = 223, 224, 225, 226
L_OPEN, R_OPEN, COPY, MOVE, SWAP, DELETE, RENAME, UNDO, NEWBANK = range(227, 236)
L_HI, L_ROW0, L_ICON0, L_PATH = 236, 237, 245, 253
R_HI, R_ROW0, R_ICON0, R_PATH = 254, 255, 263, 271
LIB_STATUS = 272
Q_BANK_DOWN, Q_BANK_UP, Q_PATCH_DOWN, Q_PATCH_UP, Q_TEXT = range(273, 278)
NROWS = 8


class P:
    def __init__(self, index, name, lo, hi, offset, choices):
        self.index, self.name, self.lo, self.hi, self.offset, self.choices = index, name, lo, hi, offset, choices

    @property
    def bipolar(self):
        return self.offset != 0

    @property
    def handle(self):
        return "Parameter %d" % self.index


def load_params():
    src = open(TABLES).read()
    lists = {}
    for m in re.finditer(r'static const char\* const (kChoices\d+)\[\] = \{(.*?)\};', src):
        lists[m.group(1)] = re.findall(r'"((?:[^"\\]|\\.)*)"', m.group(2))
    body = src[src.index("kParams[] = {"):src.index("kNumParams")]
    params = []
    for m in re.finditer(r'\{"(\w+)", "([^"]*)", k\w+, \d+, k(\w+), (-?\d+), (-?\d+), (-?\d+), (\w+), \d+\}', body):
        _id, name, kind, lo, hi, off, ch = m.groups()
        params.append(P(len(params), name, int(lo), int(hi), int(off), lists[ch] if kind == "Choice" else None))
    assert len(params) == 192, len(params)
    params += [P(NAME, "Patch", 0, 511, 0, None), P(MAXV, "Max Voices", 1, 32, 0, None),
               P(CUR, "Browse", 0, 511, 0, None), P(PAGE, "Page", 0, 63, 0, None),
               P(LETTER, "A-Z", 0, 26, 0, None), P(DRIVE, "Drive", 0, 15, 0, None),
               P(ENTER, "Open", 0, 1, 0, None), P(BACK, "Back", 0, 1, 0, None), P(RESCAN, "Rescan", 0, 1, 0, None),
               P(HILITE, "Row Sel", 0, NROWS, 0, None)]
    params += [P(ROW0 + r, "Row %d" % (r + 1), 0, 1023, 0, None) for r in range(NROWS)]
    params += [P(ICON0 + r, "Icon %d" % (r + 1), 0, 5, 0, None) for r in range(NROWS)]
    params += [P(PATH, "Path", 0, 1023, 0, None), P(STATUS, "Status", 0, 1023, 0, None)]
    params += [P(IMPORT, "Import", 0, 1, 0, None)]
    params += [P(FAV, "Favorite", 0, 1, 0, None), P(FAVTEXT, "Fav Status", 0, 1023, 0, None)]
    params += [P(L_CUR, "Src Browse", 0, 511, 0, None), P(L_PAGE, "Src Page", 0, 63, 0, None),
               P(R_CUR, "Tgt Browse", 0, 511, 0, None), P(R_PAGE, "Tgt Page", 0, 63, 0, None)]
    params += [P(L_OPEN + k, n, 0, 1, 0, None) for k, n in enumerate(
        ["Src Open", "Tgt Open", "Copy", "Move", "Swap", "Delete", "Rename", "Undo", "New Bank"])]
    for side, hi in (("Src", L_HI), ("Tgt", R_HI)):
        params += [P(hi, side + " Sel", 0, NROWS, 0, None)]
        params += [P(hi + 1 + r, "%s Row %d" % (side, r + 1), 0, 1023, 0, None) for r in range(NROWS)]
        params += [P(hi + 9 + r, "%s Icon %d" % (side, r + 1), 0, 5, 0, None) for r in range(NROWS)]
        params += [P(hi + 17, side + " Path", 0, 1023, 0, None)]
    params += [P(LIB_STATUS, "Lib Status", 0, 1023, 0, None)]
    params += [P(Q_BANK_DOWN + k, n, 0, 1, 0, None) for k, n in enumerate(["Bank -", "Bank +", "Patch -", "Patch +"])]
    params += [P(Q_TEXT, "Bank Pos", 0, 1023, 0, None)]
    assert [p.index for p in params] == list(range(len(params)))
    return params


PARAMS = load_params()
BY_NAME = {p.name: p for p in PARAMS}


def pr(name):
    return BY_NAME[name]


# ------------------------------------------------------------------ page spec ---------------------------------
# K(param, label, scale): a knob. B(label, param, id, group): a button (toggle: id 1 of 1; radio: id of group).
# L(param, group, [(id, label)]): a column of LEDs that pick a value (a radio group).
def K(name, label, scale=None, values=True):
    return ("K", pr(name), label, scale, values)


def B(label, name, bid=1, group=1):
    return ("B", label, pr(name), bid, group)


def L(name, group, items):
    return ("L", pr(name), group, items)


def S(title, *items):
    return {"title": title, "knobs": [i for i in items if i[0] == "K"], "buttons": [i for i in items if i[0] == "B"],
            "leds": next((i for i in items if i[0] == "L"), None)}


BLANK = ("K", None, None, None, False)

FMMODE = L("FM Mode", 128, [(0, "FM 1"), (1, "FM 2"), (2, "FM 3"), (3, "NOISE"), (4, "INPUT")])
MIX = S("MIX", K("Osc Balance", "OSC BALANCE"), K("Sub Volume", "SUB OSC"), K("Osc Volume", "OSC VOLUME"),
        K("Noise Volume", "NOISE"), B("SUB TRI", "Sub Shape"))
FM = S("FM", K("FM Amount", "FM AMOUNT"), K("FEnv>FM", "F-ENV > FM"), K("FEnv>O2 Pitch", "F-ENV > PITCH"),
       K("Ring Mod", "RING MOD"), FMMODE)
UNI = S("UNISON · VOICE", K("Unison", "UNISON", ("OFF", "15")), K("Uni Detune", "DETUNE"), K("Uni Spread", "SPREAD"),
        K("Portamento", "PORTAMENTO"), B("POLY", "Key Mode", 0, 6), B("MONO", "Key Mode", 1, 6), B("HOLD", "Key Mode", 5, 6))

LFO_SHAPES = [(0, "SINE"), (1, "TRIANGLE"), (2, "SAW"), (3, "SQUARE"), (4, "S&H"), (5, "S&G")]
VELO = S("VELOCITY", K("Vel>FEnv 1", "> FILT ENV"), K("Vel>Amp", "> VOLUME"), K("Vel>Reso 1", "> RESO"),
         K("Vel>Shape 1", "> SHAPE"))
SEL_MOD = ["LFO 1", "LFO 2", "LFO 3", "MTX A", "MTX B", "ARP"]


def lfo(n, rate, amount, third, keyf, shape, buttons, dests, more):
    return {"name": "LFO %d" % n, "lcd": ("MOD", "LFO %d" % n), "sel": SEL_MOD, "sections": [
        S("LFO %d" % n, K(rate, "RATE"), K(amount, "AMOUNT"), K(third[0], third[1]), K(keyf, "KEYFOLLOW"),
          L(shape, 68, LFO_SHAPES), *buttons),
        S("LFO %d DESTINATIONS" % n, *dests),
        S("LFO %d · MORE" % n, *more),
        VELO]}


def mtx(n, src, dst, amt, title=None):
    return S(title or "SLOT %d" % n, K(src, "SOURCE"), K(dst, "DESTINATION"), K(amt, "AMOUNT"))


SEL_BROWSE = ["BROWSER", "LIBRARIAN"]
TABS = [
    {"key": "OSC/MIX", "subs": [
        {"name": "OSC 1", "lcd": ("OSC", "OSCILLATOR 1"), "sel": ["OSC 1", "OSC 2", "OSC 3"], "sections": [
            S("OSCILLATORS", K("Osc1 Shape", "SHAPE"), K("Osc1 Wave", "WAVE SEL / PW"), K("Osc1 Semi", "SEMITONE"),
              K("Osc1 Keyflw", "KEYFOLLOW")), MIX, FM, UNI]},
        {"name": "OSC 2", "lcd": ("OSC", "OSCILLATOR 2"), "sel": ["OSC 1", "OSC 2", "OSC 3"], "sections": [
            S("OSCILLATORS", K("Osc2 Shape", "SHAPE"), K("Osc2 Wave", "WAVE SEL / PW"), K("Osc2 Semi", "SEMITONE"),
              K("Osc2 Detune", "DETUNE"), B("SYNC", "Osc Sync")), MIX, FM, UNI]},
        {"name": "OSC 3", "lcd": ("OSC", "OSCILLATOR 3"), "sel": ["OSC 1", "OSC 2", "OSC 3"], "sections": [
            S("OSCILLATORS", K("Osc3 Mode", "MODE"), K("Osc3 Volume", "VOLUME"), K("Osc3 Semi", "SEMITONE"),
              K("Osc3 Detune", "DETUNE")), MIX, FM, UNI]},
    ]},
    {"key": "FILT/ENV", "subs": [
        {"name": "FILT/ENV", "lcd": ("FILTER", "FILTERS · ENVELOPES"), "sel": None, "sections": [
            S("FILTERS", K("Cutoff", "CUTOFF"), K("Resonance", "RESONANCE"), K("Filt Env Amt", "ENV AMOUNT"),
              K("Filt Keyflw", "KEYFOLLOW"), L("Filt1 Mode", 8, [(0, "LP"), (1, "HP"), (2, "BP"), (3, "BS")]),
              B("ENV POL", "Env Pol 1")),
            S("FILTER 2 · ROUTING", K("Cutoff 2", "CUTOFF 2"), K("Resonance 2", "RESONANCE 2"),
              K("Filt2 Env Amt", "ENV AMT 2"), K("Filt Balance", "FILTER BAL"),
              L("Routing", 4, [(0, "SER 4"), (1, "SER 6"), (2, "PARALLEL"), (3, "SPLIT")]),
              B("LINK", "Cutoff Link"), B("ENV POL 2", "Env Pol 2")),
            S("FILTER ENVELOPE", K("Filt Attack", "ATTACK"), K("Filt Decay", "DECAY"), K("Filt Sustain", "SUSTAIN"),
              K("Filt Release", "RELEASE")),
            S("AMPLIFIER ENVELOPE", K("Amp Attack", "ATTACK"), K("Amp Decay", "DECAY"), K("Amp Sustain", "SUSTAIN"),
              K("Amp Release", "RELEASE"))]},
    ]},
    {"key": "MOD/ARP", "subs": [
        lfo(1, "LFO1 Rate", "LFO1 Amount", ("LFO1 Symm", "SYMMETRY"), "LFO1 Keyflw", "LFO1 Shape",
            [B("ENV MODE", "LFO1 Env Mode"), B("TRIGGER", "LFO1 Trigger"), B("MONO", "LFO1 Mode")],
            [K("LFO1 Dest", "DESTINATION"), K("LFO1>Osc1", "> OSC 1"), K("LFO1>Osc2", "> OSC 2"), K("LFO1>PW", "> PW")],
            [K("LFO1>Reso", "> RESO"), K("LFO1>Filt Gain", "> FILT GAIN"), K("LFO1 Clock", "CLOCK")]),
        lfo(2, "LFO2 Rate", "LFO2 Amount", ("LFO2 Symm", "SYMMETRY"), "LFO2 Keyflw", "LFO2 Shape",
            [B("ENV MODE", "LFO2 Env Mode"), B("TRIGGER", "LFO2 Trigger"), B("MONO", "LFO2 Mode")],
            [K("LFO2 Dest", "DESTINATION"), K("LFO2>Shape", "> SHAPE"), K("LFO2>FM", "> FM"), K("LFO2>Cutoff 1", "> CUTOFF 1")],
            [K("LFO2>Cutoff 2", "> CUTOFF 2"), K("LFO2>Pan", "> PAN"), K("LFO2 Clock", "CLOCK")]),
        lfo(3, "LFO3 Rate", "LFO3 Amount", ("LFO3 Fade-In", "FADE IN"), "LFO3 Keyflw", "LFO3 Shape",
            [B("MONO", "LFO3 Mode")],
            [K("LFO3 Dest", "DESTINATION"), K("LFO3 Clock", "CLOCK")],
            [K("Uni LFO Phase", "UNISON PHASE")]),
        {"name": "MTX A", "lcd": ("MOD", "MATRIX SLOTS 1 · 4 · 5 · 6"), "sel": SEL_MOD, "sections": [
            mtx(1, "Mx1 Source", "Mx1 Dest", "Mx1 Amount"), mtx(4, "Mx4 Source", "Mx4 Dest", "Mx4 Amount"),
            mtx(5, "Mx5 Source", "Mx5 Dest", "Mx5 Amount"), mtx(6, "Mx6 Source", "Mx6 Dest", "Mx6 Amount")]},
        {"name": "MTX B", "lcd": ("MOD", "MATRIX SLOTS 2 · 3"), "sel": SEL_MOD, "sections": [
            mtx(2, "Mx2A Source", "Mx2A Dest", "Mx2A Amount", "SLOT 2"),
            S("SLOT 2 · B", K("Mx2B Dest", "DESTINATION B"), K("Mx2B Amount", "AMOUNT B")),
            mtx(3, "Mx3A Source", "Mx3A Dest", "Mx3A Amount", "SLOT 3"),
            S("SLOT 3 · B · C", K("Mx3B Dest", "DEST B"), K("Mx3B Amount", "AMOUNT B"), K("Mx3C Dest", "DEST C"),
              K("Mx3C Amount", "AMOUNT C"))]},
        {"name": "ARP", "lcd": ("ARP", "ARPEGGIATOR · PATCH"), "sel": SEL_MOD, "sections": [
            S("ARPEGGIATOR", K("Arp Mode", "MODE"), K("Arp Pattern", "PATTERN"), K("Arp Octaves", "OCTAVES"),
              K("Arp Clock", "CLOCK"), B("HOLD", "Arp Hold")),
            S("GROOVE", K("Note Length", "NOTE LENGTH"), K("Swing", "SWING"), K("Tempo", "TEMPO")),
            S("PATCH", K("Patch Volume", "PATCH VOLUME"), K("Pan", "PANORAMA"), K("Transpose", "TRANSPOSE"),
              K("Max Voices", "MAX VOICES", ("1", "32"))),
            S("PITCH · KEYS", K("Bend Up", "BEND UP"), K("Bend Down", "BEND DOWN"), K("Smooth Mode", "SMOOTH"),
              K("Key Base", "KEY BASE"))]},
    ]},
    {"key": "EFFECTS", "subs": [
        {"name": "FX 1", "lcd": ("FX", "DELAY · CHORUS · DISTORTION"), "sel": ["FX 1", "FX 2", "SHIMMER"], "sections": [
            S("DELAY · REVERB", K("FX Mode", "MODE"), K("FX Send", "SEND"), K("Delay Time", "TIME"),
              K("Delay Feedbk", "FEEDBACK")),
            S("DELAY · TONE", K("Delay Clock", "CLOCK"), K("FX Colour", "COLOUR"), K("Delay Shape", "LFO SHAPE"),
              K("Dry Level", "DRY")),
            S("CHORUS", K("Chorus Mix", "MIX"), K("Chorus Rate", "RATE"), K("Chorus Depth", "DEPTH"),
              K("Chorus Feedbk", "FEEDBACK")),
            S("DISTORTION · BOOST", K("Dist Type", "TYPE"), K("Dist Intens", "INTENSITY"), K("Boost", "BOOST"),
              K("Boost Tune", "TUNE"))]},
        {"name": "FX 2", "lcd": ("FX", "REVERB · PHASER · EQ"), "sel": ["FX 1", "FX 2", "SHIMMER"], "sections": [
            S("REVERB · CHORUS", K("Reverb Decay", "DECAY"), K("Reverb Room", "ROOM"), K("Chorus Delay", "CHO DELAY"),
              K("Chorus Shape", "CHO SHAPE")),
            S("PHASER", K("Phaser Mix", "MIX"), K("Phaser Rate", "RATE"), K("Phaser Depth", "DEPTH"),
              K("Phaser Feedbk", "FEEDBACK")),
            S("PHASER · MORE", K("Phaser Stages", "STAGES"), K("Phaser Freq", "FREQUENCY"), K("Phaser Spread", "SPREAD")),
            S("EQUALIZER", K("EQ Low Gain", "LOW"), K("EQ Mid Gain", "MID"), K("EQ High Gain", "HIGH"),
              K("EQ Mid Freq", "MID FREQ"))]},
        {"name": "SHIMMER", "lcd": ("FX", "SHIMMER · EQ · INPUT"), "sel": ["FX 1", "FX 2", "SHIMMER"], "sections": [
            S("SHIMMER", K("Shim Amount", "AMOUNT"), K("Shim Layers", "LAYERS"), K("Shim Mod", "MOD"),
              K("Shim Tone", "TONE"), B("TAIL", "Shim Tail")),
            S("SHIMMER · MORE", K("Shim Swell", "SWELL"), K("Shim Grain", "GRAIN"), K("Shim Width", "WIDTH"),
              K("Shim W Glide", "W GLIDE", ("0", "15"))),
            S("EQ · FREQUENCIES", K("EQ Low Freq", "LOW FREQ"), K("EQ Mid Q", "MID Q"), K("EQ High Freq", "HIGH FREQ")),
            S("SATURATION · INPUT", K("Satur Type", "SATURATION"), K("Input Mode", "INPUT MODE"),
              K("Input Select", "INPUT SEL"), K("Input Ring", "INPUT RING"))]},
    ]},
    {"key": "BROWSER", "subs": [
        {"name": "BROWSER", "lcd": ("BROWSE", ".SYX PATCHES"), "sel": SEL_BROWSE, "browser": True},
        {"name": "LIBRARIAN", "lcd": ("LIBRARY", "BUILD YOUR OWN BANKS"), "sel": SEL_BROWSE, "librarian": True}]},
]

# ------------------------------------------------------------------ geometry ----------------------------------
COMP_W, COMP_H = 112, 156      # a knob control: focus ring, knob, value line
KNOB_PX = 92                   # film strip frame (knob r 34 + shadow room)
KNOB_FRAMES = 128
BTN_W, BTN_H = 70, 56          # button picture: LED above a rubber key (key at 6,22 58x30)
LED_PX = 28
INK = "ff161e28"
VALUE_RED = "ffe22626"
WHITE = "ffececE8".lower()


def section_xy(i):
    return rp.COLX[i % 2], rp.ROWY[i // 2]


def knob_centres(sec, i):
    x, y = section_xy(i)
    span = rp.SEC_W - (118 if sec["leds"] else 40)
    return [(x + 20 + span * (k + 0.5) / 4, y + 74) for k in range(4)]


def selector_items(d, names, x, y, on=None):
    """LED + caption pairs right-aligned in a section's title strip. Returns [(led_cx, cy, text_x, text_w)]."""
    out = []
    sx = x + rp.SEC_W - 16
    f = rp.font("bold", 14)
    for i in range(len(names) - 1, -1, -1):
        tw = d.textlength(names[i], font=f) / rp.SS
        sx -= tw
        out.append((sx - 11, y + 2, sx, tw))
        sx -= 34
    return list(reversed(out))


# ------------------------------------------------------------------ drawing -----------------------------------
def draw_scale(d, cx, cy, p, scale, r=34):
    import math
    for i in range(11):
        a = math.radians(225 + (-45 - 225) * i / 10)
        rr = r + 13
        px, py = cx + rr * math.cos(a), cy - rr * math.sin(a)
        s = 2.6 if i in (0, 5, 10) else 1.8
        d.ellipse([rp.S(px - s), rp.S(py - s), rp.S(px + s), rp.S(py + s)], fill=rp.WHITE)
    if p.bipolar:
        d.polygon([(rp.S(cx - 5), rp.S(cy - r - 22)), (rp.S(cx + 5), rp.S(cy - r - 22)), (rp.S(cx), rp.S(cy - r - 15))],
                  fill=rp.WHITE)
    if scale is None:
        if p.choices:
            scale = ("", "")
        else:
            scale = (str(p.lo), str(p.hi)) if not p.bipolar else ("%d" % p.lo, "+%d" % p.hi)
    fs = rp.font("semi", 13)
    a = math.radians(225)
    rp.draw_text(d, (cx + (r + 16) * math.cos(a) + 2, cy - (r + 16) * math.sin(a) + 12), scale[0], fs, rp.WHITE)
    a = math.radians(-45)
    rp.draw_text(d, (cx + (r + 16) * math.cos(a) - 2, cy - (r + 16) * math.sin(a) + 12), scale[1], fs, rp.WHITE)


def draw_section(img, d, i, sec, sel_names):
    x, y = section_xy(i)
    rp.section_plate(img, d, x, y, rp.SEC_W, rp.SEC_H, sec["title"])
    if i == 0 and sel_names:
        for (lx, ly, tx, tw), name in zip(selector_items(d, sel_names, x, y), sel_names):
            rp.draw_text(d, (tx, ly), name, rp.font("bold", 14), rp.WHITE, anchor="lm")
    for (cx, cy), k in zip(knob_centres(sec, i), sec["knobs"]):
        if k[1] is None:
            continue
        draw_scale(d, cx, cy, k[1], k[3])
        rp.draw_text(d, (cx, cy + 34 + 28), k[2], rp.font("bold", 17), rp.WHITE)
    if sec["leds"]:
        _, p, _g, items = sec["leds"]
        for j, (_bid, t) in enumerate(items):
            rp.draw_text(d, (x + rp.SEC_W - 80, y + 34 + j * 21), t, rp.font("bold", 14), rp.WHITE, anchor="lm")
    for j, b in enumerate(sec["buttons"]):
        bx = x + 26 + j * 80
        rp.draw_text(d, (bx + 29, y + 194 + 30 + 13), b[1], rp.font("bold", 14), rp.WHITE)


# ---- the browser: a file list on a big LCD, OPEN / BACK / RESCAN / IMPORT keys, four navigation knobs ---------
LIST_X, LIST_Y, LIST_W, LIST_H = 84, 136, 860, 316
PATH_H = 34                    # the inverse title strip with the path
ROWS_Y = LIST_Y + 42           # first row
ROW_H = 30
STATUS_Y = ROWS_Y + NROWS * ROW_H + 6
ICON_PX = 24
NAV_KNOBS = [(CUR, "SCROLL", 214), (PAGE, "PAGE", 414), (LETTER, "A - Z", 614), (DRIVE, "DRIVE", 814)]
NAV_KNOB_Y = 526
NAV_BUTTONS = [("OPEN", ENTER, 140), ("BACK", BACK, 230), ("RESCAN", RESCAN, 320), ("IMPORT", IMPORT, 410)]
NAV_BTN_X = 1040
LCD_BG_HEX = "ff%02x%02x%02x" % rp.LCD_BG


def draw_browser(img, d):
    rp.section_plate(img, d, 48, 96, 1184, 524, "PATCH BROWSER")
    rp.lcd(img, d, LIST_X, LIST_Y, LIST_W, LIST_H, [])
    # inverse title strip (the path is live text over it), thin rule above the status line
    d.rectangle([rp.S(LIST_X), rp.S(LIST_Y), rp.S(LIST_X + LIST_W), rp.S(LIST_Y + PATH_H)], fill=rp.LCD_INK)
    d.line([(rp.S(LIST_X + 8), rp.S(STATUS_Y - 3)), (rp.S(LIST_X + LIST_W - 8), rp.S(STATUS_Y - 3))], fill=rp.LCD_INK,
           width=rp.S(1))
    for p, label, cx in NAV_KNOBS:
        draw_scale(d, cx, NAV_KNOB_Y, PARAMS[p], ("", ""))
        rp.draw_text(d, (cx, NAV_KNOB_Y + 34 + 28), label, rp.font("bold", 17), rp.WHITE)
    for label, _p, by in NAV_BUTTONS:
        rp.button(img, d, NAV_BTN_X, by, 76, 44, label)
    hints = [("WHEEL", "one item"), ("PUSH", "open / load"), ("BACK", "folder up"), ("IMPORT", "bank to SSD")]
    for i, (k, t) in enumerate(hints):
        y = 500 + i * 26
        rp.draw_text(d, (1000, y), k, rp.font("bold", 15), rp.RED, anchor="lm")
        rp.draw_text(d, (1076, y), t, rp.font("semi", 15), rp.WHITE, anchor="lm")


# ---- the librarian: SOURCE list (left), TARGET list (right), operation keys, four navigation knobs ------
PANE_W, PANE_H = 440, 268
PANE_Y = 136
PANE_X = (80, 560)
PANE_ROW_H = 28
LSTATUS_Y, LSTATUS_H = 434, 24
LIB_KNOBS = [(L_CUR, "SRC SCROLL", 180, L_OPEN), (L_PAGE, "SRC PAGE", 360, L_OPEN),
             (R_CUR, "TGT SCROLL", 660, R_OPEN), (R_PAGE, "TGT PAGE", 840, R_OPEN)]
LIB_BUTTONS = [("COPY >", COPY, 1034, 132), ("MOVE >", MOVE, 1034, 222), ("SWAP", SWAP, 1034, 312),
               ("DELETE", DELETE, 1034, 402), ("RENAME", RENAME, 1136, 132), ("UNDO", UNDO, 1136, 222),
               ("NEW BANK", NEWBANK, 1136, 312)]
PLATE_X, PLATE_Y, PLATE_W = 48, 96, 1184


def draw_plate_selector(d, names):
    x = PLATE_X + PLATE_W - rp.SEC_W
    for (lx, ly, tx, tw), name in zip(selector_items(d, names, x, PLATE_Y), names):
        rp.draw_text(d, (tx, ly), name, rp.font("bold", 14), rp.WHITE, anchor="lm")


def plate_selector_children(names):
    img = Image.new("RGB", (8, 8))
    dd = ImageDraw.Draw(img)
    x = PLATE_X + PLATE_W - rp.SEC_W
    ch = []
    for si, ((lx, ly, tx, tw), name) in enumerate(zip(selector_items(dd, names, x, PLATE_Y), names)):
        ch.append(button_entry("select %s" % name, None, si, len(names), lx - LED_PX / 2, ly - LED_PX / 2, "led_on.png",
                               "led_off.png", LED_PX, LED_PX))
        ch.append(hit_entry("select %s tap" % name, None, si, len(names), lx - 10, ly - 12, tw + 22, 24))
    return ch


def draw_librarian(img, d):
    rp.section_plate(img, d, PLATE_X, PLATE_Y, PLATE_W, 524, "LIBRARIAN")
    for x, title in zip(PANE_X, ("SOURCE", "TARGET")):
        rp.lcd(img, d, x, PANE_Y, PANE_W, PANE_H, [])
        d.rectangle([rp.S(x), rp.S(PANE_Y), rp.S(x + PANE_W), rp.S(PANE_Y + PATH_H)], fill=rp.LCD_INK)
    rp.lcd(img, d, PANE_X[0], LSTATUS_Y, PANE_X[1] + PANE_W - PANE_X[0], LSTATUS_H, [])
    # an arrow between the lists: the way COPY and MOVE go
    ax, ay = (PANE_X[0] + PANE_W + PANE_X[1]) / 2, PANE_Y + PANE_H / 2
    d.polygon([(rp.S(ax - 5), rp.S(ay - 9)), (rp.S(ax + 6), rp.S(ay)), (rp.S(ax - 5), rp.S(ay + 9))], fill=rp.RED)
    for p, label, cx, _o in LIB_KNOBS:
        draw_scale(d, cx, NAV_KNOB_Y, PARAMS[p], ("", ""))
        rp.draw_text(d, (cx, NAV_KNOB_Y + 34 + 28), label, rp.font("bold", 17), rp.WHITE)
    for label, _p, bx, by in LIB_BUTTONS:
        rp.button(img, d, bx, by, 76, 44, label)
    hints = [("TOUCH", "a list: wheel"), ("PUSH", "open / listen"), ("SWAP", "mark, then swap"),
             ("UNDO", "last 32 changes")]
    for i, (k, t) in enumerate(hints):
        y = 500 + i * 26
        rp.draw_text(d, (1000, y), k, rp.font("bold", 15), rp.RED, anchor="lm")
        rp.draw_text(d, (1072, y), t, rp.font("semi", 15), rp.WHITE, anchor="lm")


def librarian_children(ch):
    rows_h = NROWS * PANE_ROW_H
    for side, x in enumerate(PANE_X):
        hi, row0, icon0, path, cur, opn = ((L_HI, L_ROW0, L_ICON0, L_PATH, L_CUR, L_OPEN) if side == 0 else
                                           (R_HI, R_ROW0, R_ICON0, R_PATH, R_CUR, R_OPEN))
        ry = PANE_Y + 40
        ch.append(strip_entry("pane %d selection bar" % side, "pane_select.png", NROWS + 1, hi, B4(x, ry, PANE_W, rows_h)))
        for r in range(NROWS):
            y = ry + r * PANE_ROW_H
            ch.append(strip_entry("pane %d icon %d" % (side, r + 1), "list_icons.png", 6, icon0 + r,
                                  B4(x + 10, y + (PANE_ROW_H - ICON_PX) / 2, ICON_PX, ICON_PX)))
            ch.append(text_entry("pane %d row %d" % (side, r + 1), row0 + r, B4(x + 42, y, PANE_W - 50, PANE_ROW_H), INK,
                                 22.0))
            ch.append(text_entry("pane %d row %d selected" % (side, r + 1), row0 + r, B4(x + 42, y, PANE_W - 50, PANE_ROW_H),
                                 LCD_BG_HEX, 22.0, "Bold", ["IndexedEnabling/%d/%d/%s" % (r, NROWS + 1, PARAMS[hi].handle)]))
        ch.append(text_entry("pane %d path" % side, path, B4(x + 10, PANE_Y + 2, PANE_W - 20, PATH_H - 4), LCD_BG_HEX, 22.0,
                             "Bold"))
        ch.append(entry("pane %d list" % side, "ifPaneList", obj(("version", 1), ("handleName", "Data")),
                        B4(x, PANE_Y + PATH_H, PANE_W, PANE_H - PATH_H), "Yes", "Show", "Always",
                        remap=[("Data", PARAMS[cur].handle), ("Enter", PARAMS[opn].handle)]))
    ch.append(text_entry("library status", LIB_STATUS, B4(PANE_X[0] + 12, LSTATUS_Y, PANE_X[1] + PANE_W - PANE_X[0] - 24,
                                                          LSTATUS_H), INK, 19.0, "Bold"))
    for p, _label, cx, opn in LIB_KNOBS:
        ch.append(entry(PARAMS[p].name, "ifKnobNav", obj(("version", 1), ("handleName", "Data")),
                        B4(cx - COMP_W / 2, NAV_KNOB_Y - 62, COMP_W, COMP_H), "Yes", "Hide", "Always",
                        remap=[("Data", PARAMS[p].handle), ("Enter", PARAMS[opn].handle)]))
    for label, p, bx, by in LIB_BUTTONS:
        ch.append(button_entry(label, PARAMS[p], 1, 1, bx - 6, by - 6, "key.png", "key.png", 76 + 12, 44 + 12))
        ch.append(hit_entry(label + " tap", PARAMS[p], 1, 1, bx - 10, by - 10, 96, 84))
    xs = [cx for _p, _l, cx, _o in LIB_KNOBS]
    qrects = [B4(xs[0] - COMP_W / 2 - 4, NAV_KNOB_Y - 62 - 4, xs[-1] - xs[0] + COMP_W + 8, COMP_H + 8)]
    qmap = {13 + j: p for j, (p, _l, _x, _o) in enumerate(LIB_KNOBS)}
    return ch, qrects, qmap


def render_highlight(w=LIST_W, row_h=ROW_H):
    """Film strip: frame r = the selection bar on row r (inverse LCD), frame NROWS = no selection."""
    h = NROWS * row_h
    strip = Image.new("RGBA", (w, h * (NROWS + 1)), (0, 0, 0, 0))
    d = ImageDraw.Draw(strip)
    for r in range(NROWS):
        y = r * h + r * row_h
        d.rounded_rectangle([6, y + 1, w - 7, y + row_h - 2], 4, fill=rp.LCD_INK + (255,))
    return strip


def render_icons():
    """Film strip of 6 list icons drawn in LCD ink with a light fill (readable on the selection bar too):
    none, up, drive, folder, .syx file, patch."""
    S2 = 4
    n = ICON_PX * S2
    strip = Image.new("RGBA", (ICON_PX, ICON_PX * 6), (0, 0, 0, 0))
    ink = rp.LCD_INK + (255,)
    fill = (226, 232, 234, 255)
    for k in range(1, 6):
        im = Image.new("RGBA", (n, n), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        u = n / 24.0
        lw = int(2 * u)
        if k == 1:      # up: an arrow out of a folder
            d.polygon([(12 * u, 2 * u), (21 * u, 11 * u), (15 * u, 11 * u), (15 * u, 21 * u), (9 * u, 21 * u),
                       (9 * u, 11 * u), (3 * u, 11 * u)], fill=fill, outline=ink, width=lw)
        elif k == 2:    # drive: a slab with an LED
            d.rounded_rectangle([2 * u, 7 * u, 22 * u, 18 * u], 2 * u, fill=fill, outline=ink, width=lw)
            d.ellipse([16 * u, 11 * u, 19 * u, 14 * u], fill=(210, 40, 40, 255))
            d.line([(5 * u, 12.5 * u), (12 * u, 12.5 * u)], fill=ink, width=lw)
        elif k == 3:    # folder
            d.polygon([(2 * u, 5 * u), (9 * u, 5 * u), (11 * u, 8 * u), (22 * u, 8 * u), (22 * u, 20 * u), (2 * u, 20 * u)],
                      fill=fill, outline=ink, width=lw)
            d.line([(2 * u, 10 * u), (22 * u, 10 * u)], fill=ink, width=lw)
        elif k == 4:    # .syx file: a page with a folded corner and a waveform
            d.polygon([(5 * u, 2 * u), (15 * u, 2 * u), (20 * u, 7 * u), (20 * u, 22 * u), (5 * u, 22 * u)],
                      fill=fill, outline=ink, width=lw)
            d.line([(15 * u, 2 * u), (15 * u, 7 * u), (20 * u, 7 * u)], fill=ink, width=lw)
            d.line([(7 * u, 15 * u), (9 * u, 11 * u), (11 * u, 18 * u), (13 * u, 12 * u), (15 * u, 16 * u),
                    (18 * u, 14 * u)], fill=(210, 40, 40, 255), width=lw)
        else:           # patch: a small knob
            d.ellipse([3 * u, 3 * u, 21 * u, 21 * u], fill=fill, outline=ink, width=lw)
            d.line([(12 * u, 12 * u), (7 * u, 7 * u)], fill=ink, width=int(2.5 * u))
        strip.paste(im.resize((ICON_PX, ICON_PX), Image.LANCZOS), (0, k * ICON_PX))
    return strip


def render_background(sub):
    img, d = rp.chassis()
    rp.header(img, d, info=sub["lcd"] + ("",), live=True)
    draw_fav(img, d)
    if sub.get("browser"):
        draw_browser(img, d)
        draw_plate_selector(d, sub["sel"])
    elif sub.get("librarian"):
        draw_librarian(img, d)
        draw_plate_selector(d, sub["sel"])
    else:
        for i, sec in enumerate(sub["sections"]):
            draw_section(img, d, i, sec, sub["sel"])
    return rp.finish(img)


def render_knob_strip():
    size = rp.S(KNOB_PX)
    frames = []
    for f in range(KNOB_FRAMES):
        c = Image.new("RGBA", (size, size), (0, 0, 0, 0))
        rp.knob_body(c, KNOB_PX / 2, KNOB_PX / 2, 34, f / (KNOB_FRAMES - 1))
        frames.append(c.resize((KNOB_PX, KNOB_PX), Image.LANCZOS))
    strip = Image.new("RGBA", (KNOB_PX, KNOB_PX * KNOB_FRAMES), (0, 0, 0, 0))
    for i, fr in enumerate(frames):
        strip.paste(fr, (0, i * KNOB_PX))
    return strip


def render_button(lit):
    c = Image.new("RGBA", (rp.S(BTN_W), rp.S(BTN_H)), (0, 0, 0, 0))
    d = ImageDraw.Draw(c)
    rp.button(c, d, 6, 22, 58, 30, None, lit)
    return c.resize((BTN_W, BTN_H), Image.LANCZOS)


def render_key():
    c = Image.new("RGBA", (rp.S(76 + 12), rp.S(44 + 12)), (0, 0, 0, 0))
    d = ImageDraw.Draw(c)
    rp.button(c, d, 6, 6, 76, 44, None, None)
    return c.resize((76 + 12, 44 + 12), Image.LANCZOS)


# ---- the FAV key on the header (every page): stores the sound in the next free favorite position ------
FAV_X, FAV_Y, FAV_W, FAV_H = 478, 14, 60, 36
# BANK - / + and PATCH - / + (every page): step through FAVORITES, the user banks and the factory banks
QK_W, QK_H, QK_Y = 34, 36, 14
QUICK_KEYS = [(Q_BANK_DOWN, 300, -1), (Q_BANK_UP, 338, 1), (Q_PATCH_DOWN, 392, -1), (Q_PATCH_UP, 430, 1)]


def heart(d, cx, cy, r, fill):
    pts = []
    import math
    for k in range(64):
        t = 2 * math.pi * k / 64
        x = 16 * math.sin(t) ** 3
        y = 13 * math.cos(t) - 5 * math.cos(2 * t) - 2 * math.cos(3 * t) - math.cos(4 * t)
        pts.append((cx + x * r / 17, cy - y * r / 17))
    d.polygon(pts, fill=fill)


def render_fav_key():
    c = Image.new("RGBA", (rp.S(FAV_W + 12), rp.S(FAV_H + 12)), (0, 0, 0, 0))
    d = ImageDraw.Draw(c)
    rp.button(c, d, 6, 6, FAV_W, FAV_H, None, None)
    heart(d, rp.S(6 + FAV_W / 2), rp.S(6 + FAV_H / 2 + 1), rp.S(11), rp.RED + (255,))
    return c.resize((FAV_W + 12, FAV_H + 12), Image.LANCZOS)


def render_quick_key(direction):
    c = Image.new("RGBA", (rp.S(QK_W + 12), rp.S(QK_H + 12)), (0, 0, 0, 0))
    d = ImageDraw.Draw(c)
    rp.button(c, d, 6, 6, QK_W, QK_H, None, None)
    cx, cy, a = 6 + QK_W / 2, 6 + QK_H / 2 + 1, 7
    pts = [(cx - a * direction * 0.8, cy - a), (cx + a * direction * 0.8, cy), (cx - a * direction * 0.8, cy + a)]
    d.polygon([(rp.S(x), rp.S(y)) for x, y in pts], fill=rp.WHITE + (255,))
    return c.resize((QK_W + 12, QK_H + 12), Image.LANCZOS)


def draw_fav(img, d):
    img.alpha_composite(render_fav_key().resize((rp.S(FAV_W + 12), rp.S(FAV_H + 12)), Image.LANCZOS),
                        (rp.S(FAV_X - 6), rp.S(FAV_Y - 6)))
    rp.draw_text(d, (FAV_X + FAV_W / 2, FAV_Y + FAV_H + 13), "FAV", rp.font("bold", 14), rp.WHITE)
    for _p, x, direction in QUICK_KEYS:
        img.alpha_composite(render_quick_key(direction).resize((rp.S(QK_W + 12), rp.S(QK_H + 12)), Image.LANCZOS),
                            (rp.S(x - 6), rp.S(QK_Y - 6)))
    rp.draw_text(d, ((QUICK_KEYS[0][1] + QUICK_KEYS[1][1] + QK_W) / 2, QK_Y + QK_H + 13), "BANK", rp.font("bold", 14),
                 rp.WHITE)
    rp.draw_text(d, ((QUICK_KEYS[2][1] + QUICK_KEYS[3][1] + QK_W) / 2, QK_Y + QK_H + 13), "PATCH", rp.font("bold", 14),
                 rp.WHITE)


def fav_children():
    return [button_entry("fav key", PARAMS[FAV], 1, 1, FAV_X - 6, FAV_Y - 6, "fav_key.png", "fav_key.png",
                         FAV_W + 12, FAV_H + 12),
            hit_entry("fav tap", PARAMS[FAV], 1, 1, FAV_X - 8, FAV_Y - 10, FAV_W + 16, FAV_H + 34),
            # on the header LCD: the bank and position (line 1, right) and FAV's message (line 2, right)
            live_label("bank pos", PARAMS[Q_TEXT], rp.LCD_X + 300, rp.LCD_Y + 3, rp.LCD_W - 312, 20, INK, 16.0, "Bold",
                       "right verticallyCentred"),
            live_label("fav status", PARAMS[FAVTEXT], rp.LCD_X + 360, rp.LCD_Y + 24, rp.LCD_W - 372, 28, VALUE_RED, 18.0,
                       "Bold", "right verticallyCentred")] + [
            e for p, x, direction in QUICK_KEYS for e in (
                button_entry("quick %d" % p, PARAMS[p], 1, 1, x - 6, QK_Y - 6, "qkey_%s.png" % ("l" if direction < 0 else "r"),
                             "qkey_%s.png" % ("l" if direction < 0 else "r"), QK_W + 12, QK_H + 12),
                hit_entry("quick %d tap" % p, PARAMS[p], 1, 1, x - 2, QK_Y - 10, QK_W + 4, QK_H + 34))]


def render_led(on):
    c = Image.new("RGBA", (rp.S(LED_PX), rp.S(LED_PX)), (0, 0, 0, 0))
    d = ImageDraw.Draw(c)
    rp.led(c, d, LED_PX / 2, LED_PX / 2, on, r=4.8)
    return c.resize((LED_PX, LED_PX), Image.LANCZOS)


def render_hit():
    return Image.new("RGBA", (4, 4), (0, 0, 0, 0))


# ------------------------------------------------------------------ TUI.json ----------------------------------
def B4(x, y, w, h):
    return "%d %d %d %d" % (round(x), round(y), round(w), round(h))


def knob_component(overlay):
    kx = (COMP_W - KNOB_PX) // 2
    children = [entry("focus", "Focus", focus_data("ffe22626"), B4(0, 0, COMP_W, COMP_H), "No", "Show", "WhenFocussed"),
                entry("knob", "Knob", knob_filmstrip_data("knob.png", KNOB_FRAMES), B4(kx, 16, KNOB_PX, KNOB_PX), "No",
                      "Show", "Always"),
                entry("value", "Label", label_data("Value", VALUE_RED, 22.0, "horizontallyCentred verticallyCentred"),
                      B4(0, 62 + 34 + 36, COMP_W, 24), "No", "Show", "Always")]
    return component_definition(control_actions(overlay), children, "00000000")


def comp_name(p):
    if p.choices and p.index < 192:
        return "ifKnobMenu"
    return "ifKnobBi" if p.bipolar else "ifKnob"


def knob_entry(p, cx, cy):
    return entry(p.name, comp_name(p), obj(("version", 1), ("handleName", "Data")),
                 B4(cx - COMP_W / 2, cy - 62, COMP_W, COMP_H), "Yes", "Hide", "Always", remap=[("Data", p.handle)])


def button_entry(name, p, bid, group, x, y, on="btn_on.png", off="btn_off.png", w=BTN_W, h=BTN_H):
    return entry(name, "Button", button_data(on, off, bid, group), B4(x, y, w, h), "No", "Show", "Always",
                 remap=[("Data", p.handle if p else "CurrentSubTab")])


def hit_entry(name, p, bid, group, x, y, w, h):
    return entry(name, "Button", button_data("hit_area.png", "hit_area.png", bid, group), B4(x, y, w, h), "No", "Show",
                 "Always", remap=[("Data", p.handle if p else "CurrentSubTab")])


def live_label(name, p, x, y, w, h, colour, height, weight="Bold", just="left verticallyCentred"):
    return entry(name, "Label", label_data("Value", colour, height, just, None, weight), B4(x, y, w, h), "No", "Show",
                 "Always", remap=[("Data", p.handle)])


def tab_children(sub, bg):
    ch = [entry("background", "Image", obj(("version", 2), ("imageType", "Regular"), ("colour", "0"), ("image", bg)),
                "0 0 1280 628", "No", "Show", "Always")]
    # the patch name on the header LCD
    ch.append(live_label("patch name", PARAMS[NAME], rp.LCD_X + 8, rp.LCD_Y + 24, rp.LCD_W - 16, 28, INK, 26.0))
    ch += fav_children()
    qrects, qmap = [], {}
    if sub.get("browser"):
        return browser_children(ch + plate_selector_children(sub["sel"]))
    if sub.get("librarian"):
        return librarian_children(ch + plate_selector_children(sub["sel"]))
    for i, sec in enumerate(sub["sections"]):
        x, y = section_xy(i)
        cents = knob_centres(sec, i)
        used = []
        for j, ((cx, cy), k) in enumerate(zip(cents, sec["knobs"])):
            if k[1] is None:
                continue
            ch.append(knob_entry(k[1], cx, cy))
            used.append(cx)
            qmap[13 - 4 * i + j] = k[1].index
        if used:
            # the whole section lights up (it encloses the section's buttons, LEDs and selector too)
            qrects.append(B4(x - 4, y - 14, rp.SEC_W + 8, rp.SEC_H + 18))
        if sec["leds"]:
            _, p, group, items = sec["leds"]
            for j, (bid, t) in enumerate(items):
                ly = y + 34 + j * 21
                ch.append(button_entry("%s led %s" % (p.name, t), p, bid, group, x + rp.SEC_W - 92 - LED_PX / 2,
                                       ly - LED_PX / 2, "led_on.png", "led_off.png", LED_PX, LED_PX))
                ch.append(hit_entry("%s led %s tap" % (p.name, t), p, bid, group, x + rp.SEC_W - 102, ly - 10, 94, 21))
        for j, b in enumerate(sec["buttons"]):
            _, label, p, bid, group = b
            ch.append(button_entry("%s %s" % (p.name, label), p, bid, group, x + 26 + j * 80 - 6, y + 194 - 22))
        if i == 0 and sub["sel"]:
            img = Image.new("RGB", (8, 8))
            dd = ImageDraw.Draw(img)
            n = len(sub["sel"])
            for si, ((lx, ly, tx, tw), name) in enumerate(zip(selector_items(dd, sub["sel"], x, y), sub["sel"])):
                ch.append(button_entry("select %s" % name, None, si, n, lx - LED_PX / 2, ly - LED_PX / 2, "led_on.png",
                                       "led_off.png", LED_PX, LED_PX))
                ch.append(hit_entry("select %s tap" % name, None, si, n, lx - 10, ly - 12, tw + 22, 24))
    return ch, qrects, qmap


def strip_entry(name, image, frames, p, bounds, invalidating=None):
    data = obj(("version", 2), ("imageType", "FilmStrip"), ("colour", "0"), ("image", image), ("numFrames", frames),
               ("handleName", "Data"))
    return entry(name, "Image", data, bounds, "No", "Show", "Always", remap=[("Data", PARAMS[p].handle)],
                 invalidating=invalidating)


def text_entry(name, p, bounds, colour, height, weight="Regular", invalidating=None):
    return entry(name, "Label", label_data("Value", colour, height, "left verticallyCentred", None, weight), bounds, "No",
                 "Hide" if invalidating else "Show", "Always", remap=[("Data", PARAMS[p].handle)], invalidating=invalidating)


ENTER_REMAP = ("Enter", "Parameter %d" % ENTER)


def browser_children(ch):
    rows_h = NROWS * ROW_H
    ch.append(strip_entry("selection bar", "list_select.png", NROWS + 1, HILITE, B4(LIST_X, ROWS_Y, LIST_W, rows_h)))
    for r in range(NROWS):
        y = ROWS_Y + r * ROW_H
        ch.append(strip_entry("icon %d" % (r + 1), "list_icons.png", 6, ICON0 + r,
                              B4(LIST_X + 14, y + (ROW_H - ICON_PX) / 2, ICON_PX, ICON_PX)))
        ch.append(text_entry("row %d" % (r + 1), ROW0 + r, B4(LIST_X + 48, y, LIST_W - 60, ROW_H), INK, 24.0))
        ch.append(text_entry("row %d selected" % (r + 1), ROW0 + r, B4(LIST_X + 48, y, LIST_W - 60, ROW_H), LCD_BG_HEX,
                             24.0, "Bold", ["IndexedEnabling/%d/%d/%s" % (r, NROWS + 1, PARAMS[HILITE].handle)]))
    ch.append(text_entry("path", PATH, B4(LIST_X + 12, LIST_Y + 2, LIST_W - 24, PATH_H - 4), LCD_BG_HEX, 24.0, "Bold"))
    ch.append(text_entry("status", STATUS, B4(LIST_X + 12, STATUS_Y, LIST_W - 24, LIST_Y + LIST_H - STATUS_Y - 2), INK,
                         22.0))
    # the list itself: takes the touch (focus for the data wheel) and the push (ENTER); drawn last, on top
    ch.append(entry("file list", "ifFileList", obj(("version", 1), ("handleName", "Data")),
                    B4(LIST_X, LIST_Y + PATH_H, LIST_W, LIST_H - PATH_H), "Yes", "Show", "Always",
                    remap=[("Data", PARAMS[CUR].handle), ENTER_REMAP]))
    for p, _label, cx in NAV_KNOBS:
        ch.append(entry(PARAMS[p].name, "ifKnobNav", obj(("version", 1), ("handleName", "Data")),
                        B4(cx - COMP_W / 2, NAV_KNOB_Y - 62, COMP_W, COMP_H), "Yes", "Hide", "Always",
                        remap=[("Data", PARAMS[p].handle), ENTER_REMAP]))
    for label, p, by in NAV_BUTTONS:
        ch.append(button_entry(label, PARAMS[p], 1, 1, NAV_BTN_X - 6, by - 6, "key.png", "key.png", 76 + 12, 44 + 12))
        ch.append(hit_entry(label + " tap", PARAMS[p], 1, 1, NAV_BTN_X - 10, by - 10, 96, 84))
    xs = [cx for _p, _l, cx in NAV_KNOBS]
    qrects = [B4(xs[0] - COMP_W / 2 - 4, NAV_KNOB_Y - 62 - 4, xs[-1] - xs[0] + COMP_W + 8, COMP_H + 8)]
    qmap = {13 + j: p for j, (p, _l, _x) in enumerate(NAV_KNOBS)}
    return ch, qrects, qmap


def nav_actions():
    return [action("Mouse Down", "Q-Link", "Data", ""), action("Enter Pressed", "Toggle Switch", "Enter", "")]


def file_list_component(w=LIST_W, h=LIST_H - PATH_H):
    children = [entry("focus", "Focus", focus_data("ffe22626"), B4(0, 0, w, h), "No", "Show",
                      "WhenFocussed")]
    return component_definition(nav_actions(), children, "00000000")


def nav_knob_component():
    kx = (COMP_W - KNOB_PX) // 2
    children = [entry("focus", "Focus", focus_data("ffe22626"), B4(0, 0, COMP_W, COMP_H), "No", "Show", "WhenFocussed"),
                entry("knob", "Knob", knob_filmstrip_data("knob.png", KNOB_FRAMES), B4(kx, 16, KNOB_PX, KNOB_PX), "No",
                      "Show", "Always"),
                entry("value", "Label", label_data("Value", VALUE_RED, 22.0, "horizontallyCentred verticallyCentred"),
                      B4(0, 62 + 34 + 36, COMP_W, 24), "No", "Show", "Always")]
    return component_definition(nav_actions(), children, "00000000")


def build(out_dir, preview_dir=None):
    os.makedirs(out_dir, exist_ok=True)
    for f in os.listdir(out_dir):
        os.remove(os.path.join(out_dir, f))
    render_knob_strip().save(os.path.join(out_dir, "knob.png"))
    render_button(True).save(os.path.join(out_dir, "btn_on.png"))
    render_button(False).save(os.path.join(out_dir, "btn_off.png"))
    render_led(True).save(os.path.join(out_dir, "led_on.png"))
    render_led(False).save(os.path.join(out_dir, "led_off.png"))
    render_hit().save(os.path.join(out_dir, "hit_area.png"))
    render_key().save(os.path.join(out_dir, "key.png"))
    render_fav_key().save(os.path.join(out_dir, "fav_key.png"))
    render_quick_key(-1).save(os.path.join(out_dir, "qkey_l.png"))
    render_quick_key(1).save(os.path.join(out_dir, "qkey_r.png"))
    render_highlight().save(os.path.join(out_dir, "list_select.png"))
    render_highlight(PANE_W, PANE_ROW_H).save(os.path.join(out_dir, "pane_select.png"))
    render_icons().save(os.path.join(out_dir, "list_icons.png"))

    defs = [("ifKnob", knob_component("knob overlay")), ("ifKnobBi", knob_component("knob overlay bipolar")),
            ("ifKnobMenu", knob_component("menu overlay")),
            ("ifFileList", file_list_component()), ("ifKnobNav", nav_knob_component()),
            ("ifPaneList", file_list_component(PANE_W, PANE_H - PATH_H)),
            ("knob overlay", overlay_component("KnobOverlay", knob_overlay_data(False), "ff1e1d1e")),
            ("knob overlay bipolar", overlay_component("KnobOverlay", knob_overlay_data(True), "ff1e1d1e")),
            ("menu overlay", overlay_component("MenuOverlay", menu_overlay_data(), "ff1e1d1e"))]

    tabs, qentries, menus = [], [], {}
    for ti, tab in enumerate(TABS):
        for si, sub in enumerate(tab["subs"]):
            bg = "bg_%d_%d.jpg" % (ti + 1, si + 1)
            img = render_background(sub)
            img.save(os.path.join(out_dir, bg), quality=90, subsampling=0)
            children, qrects, qmap = tab_children(sub, bg)
            tabs.append(obj(("version", 1), ("tabName", sub["name"] if len(tab["subs"]) > 1 else tab["key"]),
                            ("fnKeyIndex", ti), ("fnKeySubIndex", si),
                            ("componentDefinition", component_definition([], children, "ff1e1d1e")),
                            ("qlinkBoundsData", qrects)))
            qentries.append(obj(("Tab", ti + 1), ("SubTab", si + 1), ("Bank Direction", "RowTopDown"),
                                ("Q-Links", Obj(("Q-Link %d" % q, qmap.get(q, -1)) for q in range(1, 17)))))
            if "sections" in sub:
                for sec in sub["sections"]:
                    for k in sec["knobs"]:
                        if k[1] is not None and k[1].choices:
                            menus[k[1].index] = k[1].choices
                    for b in sec["buttons"]:
                        if b[2].choices:
                            menus[b[2].index] = b[2].choices
                    if sec["leds"] and sec["leds"][1].choices:
                        menus[sec["leds"][1].index] = sec["leds"][1].choices
            if preview_dir:
                os.makedirs(preview_dir, exist_ok=True)
                img.save(os.path.join(preview_dir, "bg_%d_%d.png" % (ti + 1, si + 1)))

    # discrete steps for the navigation controls: the data wheel and the Q-Links move one step at a time
    menus[CUR] = [str(i + 1) for i in range(512)]
    menus[PAGE] = [str(i + 1) for i in range(64)]
    menus[LETTER] = ["#"] + [chr(65 + i) for i in range(26)]
    menus[DRIVE] = [str(i + 1) for i in range(16)]
    menus[L_CUR] = menus[R_CUR] = menus[CUR]
    menus[L_PAGE] = menus[R_PAGE] = menus[PAGE]
    page = obj(("version", 1),
               ("componentDefinitions", obj(("version", 2), ("importFiles", []),
                                            ("localComponentDefinitions", [obj(("key", k), ("value", v)) for k, v in defs]))),
               ("replacementStrings", [obj(("key", "Parameter %d" % i), ("value", v)) for i, v in sorted(menus.items())]),
               ("info", obj(("version", 1), ("type", "CompleteDescription"))),
               ("tabs", tabs))
    with open(os.path.join(out_dir, "TUI.json"), "w") as fh:
        fh.write(dump_json(obj(("pageData", page))) + "\n")
    program = Obj(("Q-Link %d" % q, v) for q, v in zip(range(1, 17), [0, 22, 23, 24, 25, 57, 58, 59, 60, 61, 62, 63, 64,
                                                                         8, 47, 34]))
    ql = obj(("version", 4), ("info", obj(("version", 1), ("type", "CompleteDescription"))),
             ("Screen Mode Q-Links", obj(("version", 4), ("map", qentries))),
             ("Program Mode Q-Links", program))
    with open(os.path.join(out_dir, "Q-Links.json"), "w") as fh:
        fh.write(dump_json(ql) + "\n")
    print("skin: %d tabs, %d files -> %s" % (len(tabs), len(os.listdir(out_dir)), out_dir))


if __name__ == "__main__":
    prev = None
    if "--preview" in sys.argv:
        prev = sys.argv[sys.argv.index("--preview") + 1]
    build(SKINS, prev)
