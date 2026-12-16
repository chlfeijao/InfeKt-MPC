#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Infekted TI panel renderer: draws every part of the MPC touch pages ourselves.

The MPC shows a plugin only through its declarative skin (TUI.json): bitmaps, film strips, buttons,
LEDs and text labels placed by coordinates. So the look lives entirely in the bitmaps this script
draws (chassis, wood cheeks, section plates, knobs, buttons, LEDs, LCD); TUI.json only places them.

    python3 platform/mpc/art/render_panel.py mockup OUTDIR    # full page mockups for approval

Pages are 1280 x 628 (one MPC tab). Fonts: Titillium Web (OFL), the MPC's own UI font, so baked labels
match the live text the MPC draws (values, patch name) with the same font.
"""
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
FONTS = os.path.join(HERE, "..", "..", "..", "third_party", "mpc-plugin-sdk", "tools", "fonts")
W, H = 1280, 628
SS = 2  # supersampling

WHITE = (236, 236, 232)
RED = (226, 38, 38)
RED_DIM = (150, 28, 28)
LCD_BG = (176, 190, 196)
LCD_INK = (22, 30, 40)


def font(style, px):
    name = {"bold": "TitilliumWeb-Bold.ttf", "semi": "TitilliumWeb-SemiBold.ttf", "reg": "TitilliumWeb-Regular.ttf",
            "black": "TitilliumWeb-Black.ttf", "roboto": "Roboto.ttf"}[style]
    return ImageFont.truetype(os.path.join(FONTS, name), int(px * SS))


def S(v):
    return int(round(v * SS))


rng = np.random.default_rng(7)


# ---------------------------------------------------------------- materials ----------------------------------
def brushed_metal(w, h, base, spread=10, streak=60):
    """Graphite with horizontal brushing: per-row streaks plus fine noise."""
    n = rng.normal(0, 1, (h, w)).astype(np.float32)
    # horizontal streaks: blur noise along x by a box filter (cumulative sum)
    k = streak
    c = np.cumsum(np.pad(n, ((0, 0), (k, 0)), mode="wrap"), axis=1)
    streaks = (c[:, k:] - c[:, :-k]) / math.sqrt(k)
    fine = rng.normal(0, 1, (h, w)).astype(np.float32)
    tex = streaks * 0.6 + fine * 0.35
    y = np.linspace(1.0, 0.82, h, dtype=np.float32)[:, None]  # light from above
    out = np.empty((h, w, 3), np.float32)
    for i in range(3):
        out[..., i] = base[i] * y + tex * spread * 0.5
    return Image.fromarray(np.clip(out, 0, 255).astype(np.uint8))


def wood_cheek(w, h, left=True):
    """Reddish mahogany end cheek with grain and a 3D bevel."""
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    grain = np.sin((xx * 0.9 + np.sin(yy * 0.013) * 9 + np.sin(yy * 0.051) * 2.5) * 0.55)
    fine = rng.normal(0, 1, (h, w)).astype(np.float32)
    k = 25
    c = np.cumsum(np.pad(fine, ((k, 0), (0, 0)), mode="wrap"), axis=0)
    fine = (c[k:, :] - c[:-k, :]) / math.sqrt(k)
    t = 0.5 + 0.18 * grain + 0.09 * fine
    dark = np.array([58, 14, 10], np.float32)
    light = np.array([132, 38, 26], np.float32)
    col = dark + (light - dark) * t[..., None]
    # bevel: cylinder shading across the width, brighter on the inner edge
    u = xx / (w - 1)
    if not left:
        u = 1 - u
    shade = 0.62 + 0.55 * np.sin(np.clip(u, 0, 1) * math.pi * 0.92 + 0.12)
    col *= shade[..., None]
    # top/bottom rounded ends
    end = np.minimum(yy, h - 1 - yy) / (w * 0.6)
    col *= np.clip(0.55 + end, 0, 1)[..., None]
    img = Image.fromarray(np.clip(col, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    hx = w - 3 if left else 2
    d.line([(hx, 6), (hx, h - 6)], fill=(190, 90, 70), width=1)  # varnish highlight
    return img


# ---------------------------------------------------------------- components ---------------------------------
def draw_text(d, xy, text, f, fill, anchor="mm"):
    d.text((S(xy[0]), S(xy[1])), text, font=f, fill=fill, anchor=anchor)


def section_plate(img, d, x, y, w, h, title, title_w=None):
    # recessed black plate
    sh = Image.new("RGBA", (S(w) + S(16), S(h) + S(16)), (0, 0, 0, 0))
    ImageDraw.Draw(sh).rounded_rectangle([S(8), S(10), S(w) + S(8), S(h) + S(8)], S(6), fill=(0, 0, 0, 150))
    sh = sh.filter(ImageFilter.GaussianBlur(S(4)))
    img.alpha_composite(sh, (S(x) - S(8), S(y) - S(8)))
    d.rounded_rectangle([S(x), S(y), S(x + w), S(y + h)], S(5), fill=(18, 18, 20), outline=(52, 52, 56), width=S(1))
    # title label: white caps on a black box, as on the hardware's section headers
    f = font("bold", 19)
    tw = d.textlength(title, font=f) / SS
    bw = title_w or tw + 26
    d.rounded_rectangle([S(x + 10), S(y - 12), S(x + 10 + bw), S(y + 14)], S(3), fill=(10, 10, 11), outline=(70, 70, 74), width=S(1))
    draw_text(d, (x + 10 + bw / 2, y + 1), title, f, WHITE)


def knob(img, d, cx, cy, value, label, sub=None, bipolar=False, scale=("0", "127"), r=34):
    """Rubber knob: dotted scale, ribbed black skirt, satin cap, white pointer."""
    # scale dots
    a0, a1 = 225, -45
    for i in range(11):
        a = math.radians(a0 + (a1 - a0) * i / 10)
        rr = r + 13
        px, py = cx + rr * math.cos(a), cy - rr * math.sin(a)
        big = i in (0, 5, 10)
        s = 2.6 if big else 1.8
        d.ellipse([S(px - s), S(py - s), S(px + s), S(py + s)], fill=WHITE)
    if bipolar:
        d.polygon([(S(cx - 5), S(cy - r - 22)), (S(cx + 5), S(cy - r - 22)), (S(cx), S(cy - r - 15))], fill=WHITE)
    fs = font("semi", 13)
    a = math.radians(a0)
    draw_text(d, (cx + (r + 16) * math.cos(a) + 2, cy - (r + 16) * math.sin(a) + 12), scale[0], fs, WHITE)
    a = math.radians(a1)
    draw_text(d, (cx + (r + 16) * math.cos(a) - 2, cy - (r + 16) * math.sin(a) + 12), scale[1], fs, WHITE)
    knob_body(img, cx, cy, r, value)
    if label:
        draw_text(d, (cx, cy + r + 28), label, font("bold", 17), WHITE)
    if sub:
        draw_text(d, (cx, cy + r + 46), sub, font("semi", 14), RED)


def knob_body(img, cx, cy, r, value):
    size = S(2 * r + 24)
    k = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    kd = ImageDraw.Draw(k)
    c = size / 2
    R = S(r)
    # drop shadow (light from top left, long soft shadow to the lower right like the photo)
    shadow = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    ImageDraw.Draw(shadow).ellipse([c - R + S(5), c - R + S(7), c + R + S(5), c + R + S(7)], fill=(0, 0, 0, 190))
    shadow = shadow.filter(ImageFilter.GaussianBlur(S(5)))
    k.alpha_composite(shadow)
    # skirt with ribs
    kd.ellipse([c - R, c - R, c + R, c + R], fill=(24, 24, 26))
    for i in range(36):
        a = 2 * math.pi * i / 36
        x1, y1 = c + (R - S(2)) * math.cos(a), c + (R - S(2)) * math.sin(a)
        x2, y2 = c + (R * 0.78) * math.cos(a), c + (R * 0.78) * math.sin(a)
        shade = int(38 + 22 * math.cos(a + 2.3))
        kd.line([(x1, y1), (x2, y2)], fill=(shade, shade, shade + 2), width=max(1, S(1)))
    # satin cap with radial gradient
    cr = R * 0.74
    cap = np.zeros((size, size, 4), np.float32)
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    dist = np.hypot(xx - c, yy - c)
    hl = np.hypot(xx - (c - cr * 0.35), yy - (c - cr * 0.45))
    v = 34 + 40 * np.clip(1 - hl / (cr * 1.4), 0, 1) ** 2
    cap[..., 0] = v
    cap[..., 1] = v
    cap[..., 2] = v + 2
    cap[..., 3] = np.clip((cr - dist) * 1.5, 0, 1) * 255
    k.alpha_composite(Image.fromarray(cap.astype(np.uint8)))
    kd = ImageDraw.Draw(k)
    kd.ellipse([c - cr, c - cr, c + cr, c + cr], outline=(70, 70, 74), width=max(1, S(1)))
    # pointer
    a = math.radians(225 - 270 * value)
    kd.line([(c + cr * 0.15 * math.cos(a), c - cr * 0.15 * math.sin(a)),
             (c + R * 0.92 * math.cos(a), c - R * 0.92 * math.sin(a))], fill=(245, 245, 242), width=S(4))
    img.alpha_composite(k, (S(cx) - size // 2, S(cy) - size // 2))


def led(img, d, cx, cy, on, r=5.5):
    if on:
        g = Image.new("RGBA", (S(40), S(40)), (0, 0, 0, 0))
        ImageDraw.Draw(g).ellipse([S(8), S(8), S(32), S(32)], fill=(255, 40, 30, 150))
        g = g.filter(ImageFilter.GaussianBlur(S(5)))
        img.alpha_composite(g, (S(cx) - S(20), S(cy) - S(20)))
        d.ellipse([S(cx - r), S(cy - r), S(cx + r), S(cy + r)], fill=(255, 52, 40), outline=(120, 10, 10), width=S(1))
        d.ellipse([S(cx - r * 0.45), S(cy - r * 0.6), S(cx + r * 0.1), S(cy - r * 0.05)], fill=(255, 190, 170))
    else:
        d.ellipse([S(cx - r), S(cy - r), S(cx + r), S(cy + r)], fill=(70, 14, 12), outline=(30, 6, 6), width=S(1))
        d.ellipse([S(cx - r * 0.45), S(cy - r * 0.6), S(cx), S(cy - r * 0.15)], fill=(110, 40, 36))


def button(img, d, x, y, w=54, h=42, label=None, lit=None, sub=None):
    """Grey rubber key; optional LED above and white label below."""
    sh = Image.new("RGBA", (S(w + 20), S(h + 20)), (0, 0, 0, 0))
    ImageDraw.Draw(sh).rounded_rectangle([S(10), S(12), S(w + 10), S(h + 12)], S(4), fill=(0, 0, 0, 200))
    sh = sh.filter(ImageFilter.GaussianBlur(S(3)))
    img.alpha_composite(sh, (S(x - 10), S(y - 10)))
    key = np.zeros((S(h), S(w), 4), np.float32)
    yy = np.linspace(0, 1, S(h), dtype=np.float32)[:, None]
    v = 104 - 30 * yy + rng.normal(0, 2.5, (S(h), S(w)))
    key[..., 0] = v
    key[..., 1] = v
    key[..., 2] = v + 4
    key[..., 3] = 255
    ki = Image.fromarray(np.clip(key, 0, 255).astype(np.uint8))
    m = Image.new("L", ki.size, 0)
    ImageDraw.Draw(m).rounded_rectangle([0, 0, ki.size[0] - 1, ki.size[1] - 1], S(4), fill=255)
    ki.putalpha(m)
    img.alpha_composite(ki, (S(x), S(y)))
    d.rounded_rectangle([S(x), S(y), S(x + w), S(y + h)], S(4), outline=(140, 140, 146), width=S(1))
    if lit is not None:
        led(img, d, x + w / 2, y - 12, lit)
    if label:
        draw_text(d, (x + w / 2, y + h + 13), label, font("bold", 14), WHITE)
    if sub:
        draw_text(d, (x + w / 2, y + h + 27), sub, font("semi", 12), RED)


def led_list(img, d, x, y, items, on_index, dy=21):
    for i, t in enumerate(items):
        led(img, d, x, y + i * dy, i == on_index, r=4.8)
        draw_text(d, (x + 12, y + i * dy), t, font("bold", 14), WHITE, anchor="lm")


def lcd(img, d, x, y, w, h, lines, bpm=None):
    """Backlit dot-matrix style LCD in a black bezel with screws (text = what the MPC can draw live)."""
    d.rounded_rectangle([S(x - 14), S(y - 14), S(x + w + 14), S(y + h + 14)], S(6), fill=(14, 14, 16), outline=(80, 80, 86), width=S(1))
    for sx, sy in ((x - 7, y - 7), (x + w + 7, y - 7), (x - 7, y + h + 7), (x + w + 7, y + h + 7)):
        d.ellipse([S(sx - 3), S(sy - 3), S(sx + 3), S(sy + 3)], fill=(120, 120, 126))
        d.line([(S(sx - 2), S(sy)), (S(sx + 2), S(sy))], fill=(40, 40, 44), width=S(1))
    glass = np.zeros((S(h), S(w), 3), np.float32)
    yy, xx = np.mgrid[0:S(h), 0:S(w)].astype(np.float32)
    vign = 1 - 0.18 * (((xx / S(w)) - 0.5) ** 2 * 2 + ((yy / S(h)) - 0.5) ** 2 * 2)
    for i in range(3):
        glass[..., i] = LCD_BG[i] * vign
    # faint pixel grid of a dot-matrix glass
    grid = ((xx % S(3)) < SS * 0.5) | ((yy % S(3)) < SS * 0.5)
    glass[grid] *= 0.965
    gi = Image.fromarray(np.clip(glass, 0, 255).astype(np.uint8)).convert("RGBA")
    img.alpha_composite(gi, (S(x), S(y)))
    for (tx, ty, text, size, style, inv) in lines:
        f = font(style, size)
        if inv:
            tw = d.textlength(text, font=f) / SS
            d.rectangle([S(x + tx - 4), S(y + ty - size * 0.62), S(x + tx + tw + 4), S(y + ty + size * 0.62)], fill=LCD_INK)
            draw_text(d, (x + tx, y + ty), text, f, LCD_BG, anchor="lm")
        else:
            draw_text(d, (x + tx, y + ty), text, f, LCD_INK, anchor="lm")


def logo(d, x, y):
    f = font("black", 30)
    draw_text(d, (x, y), "INFEKTED", f, WHITE, anchor="lm")
    tw = d.textlength("INFEKTED", font=f) / SS
    d.line([(S(x + tw + 9), S(y - 15)), (S(x + tw + 9), S(y + 15))], fill=WHITE, width=S(2))
    draw_text(d, (x + tw + 16, y), "TI", font("black", 30), RED, anchor="lm")


# ---------------------------------------------------------------- pages -------------------------------------
CHEEK = 30
INNER_X0, INNER_X1 = CHEEK, W - CHEEK


def chassis():
    img = brushed_metal(S(W), S(H), (52, 53, 56)).convert("RGBA")
    # darker lower band like the hardware's two-tone top plate
    left = wood_cheek(S(CHEEK), S(H), True).convert("RGBA")
    right = wood_cheek(S(CHEEK), S(H), False).convert("RGBA")
    img.alpha_composite(left, (0, 0))
    img.alpha_composite(right, (S(W - CHEEK), 0))
    d = ImageDraw.Draw(img)
    # inner shadow next to the cheeks
    for i in range(10):
        a = int(120 * (1 - i / 10))
        d.line([(S(CHEEK + i), 0), (S(CHEEK + i), S(H))], fill=(0, 0, 0, a), width=SS)
        d.line([(S(W - CHEEK - 1 - i), 0), (S(W - CHEEK - 1 - i), S(H))], fill=(0, 0, 0, a), width=SS)
    return img, d


# Header: the logo on the left, the big backlit LCD on the right (patch name + what is being edited).
LCD_X, LCD_Y, LCD_W, LCD_H = 560, 14, 660, 54


def header(img, d, patch="A001 j0kr waves", info=("SINGLE", "Cutoff", "93"), live=False):
    """live=True: draw only the static parts (the MPC draws the patch name over the glass)."""
    logo(d, 52, 34)
    draw_text(d, (54, 64), "VIRTUAL ANALOGUE  ·  INFEKT-FM1 ENGINE", font("semi", 12), (150, 150, 156), anchor="lm")
    lines = [(10, 13, info[0], 14, "bold", True)]
    if info[1]:
        lines.append((24 + d.textlength(info[0], font=font("bold", 14)) / SS, 13, info[1] + ("  " + info[2] if info[2] else ""),
                      15, "semi", False))
    if not live:
        lines.append((10, 37, patch, 24, "bold", False))
    lcd(img, d, LCD_X, LCD_Y, LCD_W, LCD_H, lines)


SEC_W, SEC_H = 586, 256
COLX = (48, 646)
ROWY = (96, 362)


def section(img, d, col, row, title, knobs, buttons=None, leds=None, select=None):
    x, y = COLX[col], ROWY[row]
    section_plate(img, d, x, y, SEC_W, SEC_H, title)
    # select LEDs in the title strip (which unit the knobs edit), as on the hardware
    if select:
        names, on = select
        sx = x + SEC_W - 16
        for i in range(len(names) - 1, -1, -1):
            t = names[i]
            tw = d.textlength(t, font=font("bold", 14)) / SS
            sx -= tw
            draw_text(d, (sx, y + 2), t, font("bold", 14), WHITE, anchor="lm")
            led(img, d, sx - 11, y + 2, i == on, r=4.6)
            sx -= 34
    has_side = bool(leds)
    span = SEC_W - (118 if has_side else 40)
    for i, kd in enumerate(knobs):
        cx = x + 20 + span * (i + 0.5) / 4 + (0 if has_side else 0)
        label, sub, val = kd[0], kd[1], kd[2]
        bip = kd[3] if len(kd) > 3 else False
        sc = kd[4] if len(kd) > 4 else (("-64", "+63") if bip else ("0", "127"))
        knob(img, d, cx, y + 74, val, label, sub, bip, sc)
    if leds:
        items, on = leds
        led_list(img, d, x + SEC_W - 92, y + 34, items, on)
    if buttons:
        bx = x + 26
        for b in buttons:
            if b is None:
                bx += 40
                continue
            label, lit = b[0], b[1]
            sub = b[2] if len(b) > 2 else None
            button(img, d, bx, y + 194, 58, 30, label, lit, sub)
            bx += 80


def finish(img):
    return img.resize((W, H), Image.LANCZOS).convert("RGB")


def page_osc():
    img, d = chassis()
    header(img, d)
    section(img, d, 0, 0, "OSCILLATORS",
            [("SHAPE", "MODE", 0.5), ("WAVE SEL / PW", None, 0.0), ("SEMITONE", "PORTAMENTO", 0.5, True, ("-48", "+48")),
             ("DETUNE 2/3", "UNISON DETUNE", 0.14)],
            buttons=[("SELECT", None), ("EDIT", False), ("OSC3 ON", False), None, ("MONO", False), ("SYNC", True, "PANIC")],
            select=(["OSC1", "OSC2", "OSC3"], 0))
    section(img, d, 1, 0, "MIX",
            [("OSC BALANCE", "PANORAMA", 0.57, True), ("SUB OSC", "OSC3 VOLUME", 0.53), ("OSC VOLUME", "SATURATION", 0.5),
             ("NOISE", "RING MOD", 0.0)],
            buttons=[("SUB SHAPE", True), ("NOISE CLR", False)])
    section(img, d, 0, 1, "FM",
            [("FM AMOUNT", "FM MODE", 0.0), ("FE > PITCH", None, 0.5, True), ("FE > FM", None, 0.5, True),
             ("OSC PHASE", "PUNCH", 0.0)],
            leds=(["FM 1", "FM 2", "FM 3", "NOISE", "INPUT"], 0))
    section(img, d, 1, 1, "UNISON · VOICE",
            [("UNISON", "VOICES", 0.0, False, ("OFF", "16")), ("DETUNE", None, 0.2), ("SPREAD", None, 0.5),
             ("PORTAMENTO", None, 0.0)],
            buttons=[("POLY", True), ("MONO", False), None, ("TRANSP -", None), ("TRANSP +", None)])
    return finish(img)


def page_filter():
    img, d = chassis()
    header(img, d, info=("SINGLE", "Resonance", "42"))
    section(img, d, 0, 0, "FILTERS",
            [("CUTOFF", None, 0.73), ("RESONANCE", "RESONANCE 2", 0.33), ("ENV AMOUNT", "KEYFOLLOW", 0.25),
             ("FILTER BAL", None, 0.5, True)],
            leds=(["LP", "HP", "BP", "BS"], 0),
            buttons=[("EDIT", False), ("FILT 1", True), ("FILT 2", False), ("MODE", None)])
    section(img, d, 1, 0, "FILTER 2 · ROUTING",
            [("CUTOFF 2", "CUTOFF LINK", 0.5, True), ("RESONANCE 2", None, 0.1), ("ENV AMT 2", None, 0.0),
             ("KEYFLW 2", None, 0.5, True)],
            leds=(["SER 4", "SER 6", "PARALLEL", "SPLIT"], 0),
            buttons=[("ROUTING", None), ("SATUR", False), ("ENV POL", True)])
    section(img, d, 0, 1, "FILTER ENVELOPE",
            [("ATTACK", None, 0.0), ("DECAY", None, 0.36), ("SUSTAIN", "SUSTAIN SLOPE", 0.0), ("RELEASE", None, 0.0)])
    section(img, d, 1, 1, "AMPLIFIER ENVELOPE",
            [("ATTACK", "PATCH VOLUME", 0.0), ("DECAY", None, 1.0), ("SUSTAIN", "SUSTAIN SLOPE", 1.0), ("RELEASE", "TEMPO", 0.5)])
    return finish(img)


def page_mod():
    img, d = chassis()
    header(img, d, info=("SINGLE", "LFO1 Rate", "48"))
    section(img, d, 0, 0, "MODULATORS",
            [("RATE", "LFO CONTOUR", 0.38), ("AMOUNT", None, 0.5, True), ("SYMMETRY", None, 0.5, True), ("KEYFOLLOW", None, 0.0)],
            leds=(["SINE", "TRIANGLE", "SAW", "SQUARE", "S&H", "S&G"], 0),
            buttons=[("EDIT", False), ("ENV MODE", False), ("SHAPE", None), ("TRIGGER", True)],
            select=(["LFO1", "LFO2", "LFO3"], 0))
    section(img, d, 1, 0, "MATRIX",
            [("SOURCE", None, 0.0), ("DESTINATION", None, 0.0), ("AMOUNT", None, 0.5, True), ("SLOT", None, 0.0, False, ("1", "6"))],
            leds=(["SLOT 1", "SLOT 2", "SLOT 3", "SLOT 4", "SLOT 5", "SLOT 6"], 0),
            buttons=[("SELECT", None), ("MOD", True)])
    section(img, d, 0, 1, "ARPEGGIATOR",
            [("MODE", None, 0.0), ("PATTERN", None, 0.0), ("OCTAVES", None, 0.0, False, ("1", "4")), ("CLOCK", None, 0.25)],
            buttons=[("EDIT", False), ("ARP ON", False, "HOLD")])
    section(img, d, 1, 1, "GROOVE · LFO DESTINATIONS",
            [("NOTE LENGTH", None, 0.5), ("SWING", None, 0.0), ("> OSC 1", None, 0.5, True), ("> CUTOFF", None, 0.5, True)],
            buttons=[("OSC 1", True), ("OSC 2", False), ("PW", False), ("RESO", False), ("FILT GAIN", False)])
    return finish(img)


def page_fx():
    img, d = chassis()
    header(img, d, info=("SINGLE", "FX Send", "64"))
    section(img, d, 0, 0, "DELAY · REVERB",
            [("SEND", None, 0.5), ("TIME", "PRE-DELAY", 0.41), ("FEEDBACK", "DAMPING", 0.0), ("COLOUR", None, 0.5, True)],
            buttons=[("SELECT", None), ("EDIT", False), ("CLOCK", False)],
            select=(["DELAY", "REVERB"], 1))
    section(img, d, 1, 0, "CHORUS · PHASER",
            [("MIX", None, 0.32), ("RATE", None, 0.52), ("DEPTH", None, 0.13), ("FEEDBACK", None, 0.5, True)],
            buttons=[("SELECT", None), ("EDIT", False)],
            select=(["CHORUS", "PHASER"], 0))
    section(img, d, 0, 1, "DISTORTION · BOOST",
            [("TYPE", None, 0.0, False, ("OFF", "HP")), ("INTENSITY", None, 0.0), ("BOOST", None, 0.0), ("TUNE", None, 0.25)],
            buttons=[("SELECT", None), ("EDIT", False)],
            select=(["DIST", "ANALOG BOOST"], 0))
    section(img, d, 1, 1, "SHIMMER · EQ",
            [("AMOUNT", "LOW EQ", 0.94), ("LAYERS", "MID EQ", 0.25), ("MOD", "HIGH EQ", 0.29), ("TONE", "Q-FACTOR", 0.34)],
            buttons=[("SELECT", None), ("EDIT", False)],
            select=(["SHIMMER", "EQ"], 0))
    return finish(img)


def page_browser():
    img, d = chassis()
    header(img, d, patch="B014 Hoover Pad", info=("BROWSE", "SSD", "Virus"))
    section_plate(img, d, 48, 92, 1184, 532, "PATCH BROWSER")
    # big LCD: the file manager
    rows = [("..", "", False), ("Virus B Factory.syx", "128", False), ("Virus C Bank A.syx", "128", True),
            ("TI Leads/", "dir", False), ("Trance Pads 2005.syx", "64", False), ("my_bass.syx", "1", False)]
    lines = [(14, 20, "SSD  /media/MPC-SSD/Virus/", 15, "bold", True)]
    for i, (n, c, sel) in enumerate(rows):
        lines.append((14, 52 + i * 31, ("> " if sel else "   ") + n, 19, "semi", sel))
        lines.append((370, 52 + i * 31, c, 15, "semi", False))
    lines.append((470, 20, "PATCHES  ·  Virus C Bank A", 15, "bold", True))
    pats = ["A001 Init Saw", "A002 Hoover Pad", "A003 Tsunami MS", "A004 Rave Stab", "A005 Acid Line", "A006 Sync Lead"]
    for i, n in enumerate(pats):
        lines.append((470, 52 + i * 31, ("> " if i == 1 else "   ") + n, 19, "semi", i == 1))
    lcd(img, d, 250, 140, 760, 236, lines)
    draw_text(d, (630, 136), "", font("bold", 12), WHITE)
    # value knobs under the display, as the hardware's VALUE 1-3
    for i, (lab, sub, v) in enumerate([("VALUE 1", "DRIVE", 0.2), ("VALUE 2", "FILE", 0.4), ("VALUE 3", "PATCH", 0.1)]):
        knob(img, d, 410 + i * 170, 470, v, lab, sub)
    # left button column (EXIT / LOAD / STORE), right column (PART / PARAMETERS)
    for j, (lab, sub, lit) in enumerate([("EXIT", None, None), ("LOAD", "AUDITION", True), ("STORE", "RANDOM", None)]):
        button(img, d, 120, 170 + j * 110, 68, 48, lab, lit, sub)
    for j, (lab, sub, lit) in enumerate([("BANK -", None, None), ("BANK +", None, None), ("RESCAN", "DRIVES", False)]):
        button(img, d, 1082, 170 + j * 110, 68, 48, lab, lit, sub)
    led_list(img, d, 1080, 520, ["SSD", "SD CARD", "USB"], 0)
    return finish(img)


PAGES = [("1-OSC-MIX", page_osc), ("2-FILTER-ENV", page_filter), ("3-MOD-ARP", page_mod),
         ("4-EFFECTS", page_fx), ("5-BROWSER", page_browser)]


def main():
    if len(sys.argv) < 3 or sys.argv[1] != "mockup":
        sys.exit(__doc__)
    out = sys.argv[2]
    os.makedirs(out, exist_ok=True)
    for name, fn in PAGES:
        p = os.path.join(out, "InfektedTI-%s.png" % name)
        fn().save(p)
        print("wrote", p)


if __name__ == "__main__":
    main()
