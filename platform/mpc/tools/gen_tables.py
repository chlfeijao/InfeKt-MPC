#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Generates the MPC plugin's tables from the upstream data.

Inputs:
  platform/mpc/tools/params.json        the FM-1 panel's parameter rows (upstream ui.c, 1.26)
  platform/mpc/InfeKt/Content/Syx/*.syx factory banks A and B (see Content/Syx/CREDITS.txt; shipped for the browser)

Outputs:
  platform/mpc/InfeKt/src/infekt_tables.h   parameter table, choice lists, factory patches
  platform/mpc/InfeKt/ui.json               the touch-screen pages (SDK ui.json format)

Every factory patch must round-trip through the parameters: a choice list or an integer
range is widened when a factory patch uses a value beyond the panel's display range, so
selecting a program never changes a byte.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PLUG = os.path.join(HERE, "..", "InfeKt")
BANKS = [("A", "factory_InfeKt_A_001-128.syx"), ("B", "factory_InfeKt_B_001-128.syx")]

SHIM_DEFAULTS = [0, 0, 100, 64, 0, 0, 0, 57]
SHIM_DEFAULT_WGLIDE = 5
EXT_BYTES = 21  # 8 shimmer values, 12 shimmer routes, the W GLIDE


def split_frames(data):
    frames, cur, active = [], [], False
    for c in data:
        if c == 0xF0:
            cur, active = [c], True
        elif active and c == 0xF7:
            cur.append(c)
            frames.append(bytes(cur))
            active = False
        elif active and c >= 0xF8:
            continue
        elif active and (c & 0x80):
            active = False
        elif active:
            cur.append(c)
    return frames


def load_bank(path):
    """[(patch256, ext21 or None)] in file order."""
    out = []
    for f in split_frames(open(path, "rb").read()):
        if len(f) == 267 and f[1:5] == b"\x00\x20\x33\x01":
            s = sum(f[5:265]) & 0x7F
            if s != f[265]:
                sys.exit("bad checksum in %s" % path)
            out.append([list(f[9:265]), None])
        elif len(f) >= 10 and f[1:4] == b"\x7d\x49\x58" and out:
            n = f[7]
            if len(f) != 10 + n or n > EXT_BYTES:
                sys.exit("bad extension frame in %s" % path)
            if (sum(f[4:8 + n]) & 0x7F) != f[8 + n]:
                sys.exit("bad extension checksum in %s" % path)
            ext = SHIM_DEFAULTS + [0] * 12 + [SHIM_DEFAULT_WGLIDE]
            for i in range(n):
                ext[i] = f[8 + i] & 0x7F
            out[-1][1] = ext
    if len(out) != 128:
        sys.exit("%s: expected 128 patches, found %d" % (path, len(out)))
    return out


def patch_name(p):
    raw = bytes(b if 32 <= b < 127 else 32 for b in p[240:250])
    return raw.decode("ascii").rstrip() or "(unnamed)"


def main():
    meta = json.load(open(os.path.join(HERE, "params.json")))
    enums = meta["enums"]
    banks = [(letter, load_bank(os.path.join(PLUG, "Content", "Syx", fn))) for letter, fn in BANKS]
    patches = [(letter, i, p, ext) for letter, bank in banks for i, (p, ext) in enumerate(bank)]

    # --- the parameters: one per distinct patch byte / shimmer value, in panel order -----
    params = []      # dicts: id, name, src ('patch'|'shim'), index, kind ('int'|'choice'), lo, hi, choices
    seen = set()
    rows = meta["rows"]
    for row in rows:
        src = "shim" if row["f"] == "shim" else "patch"
        for p in row["p"]:
            key = (src, p["b"])
            if key in seen:
                continue
            seen.add(key)
            k, m = p["k"], p["m"]
            name = p["n"]
            if k == "WPW":
                name += " Wave"
            d = {"id": ("b%d" % p["b"]) if src == "patch" else ("shim%d" % p["b"]),
                 "name": name, "src": src, "index": p["b"], "row": row["tag"], "menu": row["menu"],
                 "label": p["l"]}
            if k in ("ENUM", "SXEN"):
                names = list(enums[p["e"]])
                if m:
                    names = names[:m + 1] + ["WAVE %d" % (i - len(names) + 2) for i in range(len(names), m + 1)]
                d.update(kind="choice", choices=names)
            elif k in ("OFFON", "O3ON"):
                d.update(kind="choice", choices=["Off", "On"])
            elif k == "PLUS1":
                d.update(kind="choice", choices=[str(i + 1) for i in range((m or 3) + 1)])
            elif k in ("BI", "SEMI"):
                d.update(kind="int", lo=-64, hi=63, offset=64)
            else:
                d.update(kind="int", lo=0, hi=(m or 127), offset=0)
            params.append(d)
    # the patch volume first: parameter 0 is nudged by the MPC on every prepare
    vol = [p for p in params if p["id"] == "b91"]
    params = vol + [p for p in params if p["src"] == "patch" and p["id"] != "b91"] + [p for p in params if p["src"] == "shim"]

    # values each parameter takes in the factory banks: widen ranges so nothing is clamped
    def raw_of(pr, patch, ext):
        if pr["src"] == "patch":
            return patch[pr["index"]]
        e = ext or (SHIM_DEFAULTS + [0] * 12 + [SHIM_DEFAULT_WGLIDE])
        return e[20] if pr["index"] == 8 else e[pr["index"]]

    for pr in params:
        mx = max(raw_of(pr, p, e) for _l, _i, p, e in patches)
        if pr["kind"] == "choice":
            if mx >= len(pr["choices"]):
                # a byte whose meaning depends on a mode (the effects): shown as its raw value
                pr.update(kind="int", lo=0, hi=127, offset=0)
                pr.pop("choices")
        elif mx - pr["offset"] > pr["hi"]:
            pr["hi"] = mx - pr["offset"]

    names = [p["name"] for p in params]
    dups = {n for n in names if names.count(n) > 1}
    if dups:
        sys.exit("duplicate parameter names: %s" % sorted(dups))

    # --- infekt_tables.h ---------------------------------------------------------------------
    def cstr(s):
        return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'

    L = ["/* SPDX-License-Identifier: GPL-3.0-only */",
         "/* Generated by platform/mpc/tools/gen_tables.py: do not edit. */",
         "#pragma once", "#include <cstdint>", "", "namespace infekt_tables {", "",
         "enum Src : uint8_t { kPatch, kShim };", "enum Kind : uint8_t { kInt, kChoice };", ""]
    for i, p in enumerate(params):
        if p["kind"] == "choice":
            L.append("static const char* const kChoices%d[] = {%s};" % (i, ", ".join(cstr(c) for c in p["choices"])))
    L += ["", "struct ParamDef {", "    const char* id;", "    const char* name;", "    Src src;",
          "    uint8_t index;      /* the patch byte, or the shimmer value (8: W GLIDE) */", "    Kind kind;",
          "    int lo, hi;         /* kInt: the shown range; raw = shown + offset */", "    int offset;",
          "    const char* const* choices;", "    int numChoices;", "};", "",
          "static const ParamDef kParams[] = {"]
    for i, p in enumerate(params):
        if p["kind"] == "choice":
            L.append("    {%s, %s, %s, %d, kChoice, 0, %d, 0, kChoices%d, %d}," % (
                cstr(p["id"]), cstr(p["name"]), "kPatch" if p["src"] == "patch" else "kShim",
                p["index"], len(p["choices"]) - 1, i, len(p["choices"])))
        else:
            L.append("    {%s, %s, %s, %d, kInt, %d, %d, %d, nullptr, 0}," % (
                cstr(p["id"]), cstr(p["name"]), "kPatch" if p["src"] == "patch" else "kShim",
                p["index"], p["lo"], p["hi"], p["offset"]))
    L += ["};", "static constexpr int kNumParams = %d;" % len(params), ""]
    L += ["static constexpr int kNumFactory = %d;" % len(patches),
          "static constexpr uint8_t kShimDefaults[8] = {%s};" % ", ".join(map(str, SHIM_DEFAULTS)),
          "static constexpr uint8_t kShimDefaultWGlide = %d;" % SHIM_DEFAULT_WGLIDE, "",
          "struct FactoryPatch {", "    const char* name;      /* \"A001 j0kr waves\" */",
          "    uint8_t patch[256];", "    uint8_t ext[21];       /* shimmer values, routes, W GLIDE */", "};", "",
          "static const FactoryPatch kFactory[kNumFactory] = {"]
    for letter, i, p, ext in patches:
        e = ext or (SHIM_DEFAULTS + [0] * 12 + [SHIM_DEFAULT_WGLIDE])
        L.append("    {%s, {%s}, {%s}}," % (cstr("%s%03d %s" % (letter, i + 1, patch_name(p))),
                                           ",".join(map(str, p)), ",".join(map(str, e))))
    L += ["};", "", "} // namespace infekt_tables", ""]
    with open(os.path.join(PLUG, "src", "infekt_tables.h"), "w") as fh:
        fh.write("\n".join(L))

    # --- ui.json: six pages (the MPC's six function keys), one Q-Link row of four per line ------
    # The FM-1 panel's main rows, regrouped by task. Every other parameter is still saved, automatable
    # and set by the programs; a later version can add pages for them.
    by_name = {p["name"]: p for p in params}
    by_name["Max Voices"] = {"name": "Max Voices", "kind": "int", "lo": 1, "hi": 32}
    layout = [
        ("OSC", [["Osc1 Shape", "Osc1 Wave", "Osc1 Semi", "Osc1 Keyflw"],
                 ["Osc2 Shape", "Osc2 Wave", "Osc2 Semi", "Osc2 Detune"],
                 ["Osc Sync", "FM Amount", "FM Mode", "Osc3 Mode"],
                 ["Osc Balance", "Sub Volume", "Osc Volume", "Noise Volume"]]),
        ("FILTER", [["Cutoff", "Resonance", "Filt Env Amt", "Filt Keyflw"],
                    ["Cutoff 2", "Resonance 2", "Filt2 Env Amt", "Filt2 Keyflw"],
                    ["Filt1 Mode", "Filt2 Mode", "Routing", "Filt Balance"],
                    ["Satur Type", "Ring Mod", "Noise Colour", "Cutoff Link"]]),
        ("ENV", [["Amp Attack", "Amp Decay", "Amp Sustain", "Amp Release"],
                 ["Filt Attack", "Filt Decay", "Filt Sustain", "Filt Release"],
                 ["Unison", "Uni Detune", "Uni Spread", "Uni LFO Phase"],
                 ["Key Mode", "Portamento", "Max Voices", "Patch Volume"]]),
        ("LFO", [["LFO1 Rate", "LFO1 Shape", "LFO1 Amount", "LFO1 Dest"],
                 ["LFO2 Rate", "LFO2 Shape", "LFO2 Amount", "LFO2 Dest"],
                 ["LFO3 Rate", "LFO3 Shape", "LFO3 Amount", "LFO3 Dest"],
                 ["Mx1 Source", "Mx1 Dest", "Mx1 Amount", "Mod Spare"]]),
        ("FX", [["FX Mode", "FX Send", "Delay Time", "Delay Feedbk"],
                ["Chorus Mix", "Chorus Rate", "Chorus Depth", "Chorus Feedbk"],
                ["Dist Type", "Dist Intens", "Boost", "Boost Tune"],
                ["Shim Amount", "Shim Layers", "Shim Mod", "Shim Tone"]]),
        ("ARP", [["Arp Mode", "Arp Pattern", "Arp Octaves", "Arp Clock"],
                 ["Note Length", "Swing", "Arp Hold", "Tempo"],
                 ["Phaser Mix", "Phaser Rate", "Phaser Depth", "Phaser Feedbk"],
                 ["Dry Level", "Reverb Decay", "Pan", "FX Colour"]]),
    ]
    pages = []
    for name, lines in layout:
        controls = []
        for line in lines:
            for n in line:
                controls.append(widget_for(by_name[n]) if n in by_name else "empty")
        pages.append({"name": name, "controls": controls})
    ui = {"kit": "mpc-red", "qlinkGroups": "rows", "pages": pages,
          "style": {"background": "ff1e1d1e", "accent": "ffd31145"}}
    with open(os.path.join(PLUG, "ui.json"), "w") as fh:
        json.dump(ui, fh, indent=2)
        fh.write("\n")
    print("%d parameters (+ plugin settings), %d factory patches, %d pages" % (len(params), len(patches), len(pages)))


def widget_for(p):
    if p["kind"] == "choice":
        n = len(p["choices"])
        if 2 <= n <= 4 and not all(c.isdigit() for c in p["choices"]):
            return {"param": p["name"], "widget": "switch"}
        return {"param": p["name"], "widget": "knob", "overlay": "menu"}
    if p["lo"] < 0:
        return {"param": p["name"], "widget": "knob", "polarity": "bipolar"}
    return {"param": p["name"], "widget": "knob"}


if __name__ == "__main__":
    main()
