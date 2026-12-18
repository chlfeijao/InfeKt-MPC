#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Builds the InfeKt MPC plugin with the MPC Plugin SDK's build script.

The SDK's tools/build.py compiles a project's src/*.cpp. The InfeKt engine is C (engine/*.c),
and does not compile as C++, so this wrapper runs the SDK build unchanged except for one step:
for each library it builds (native, arm32, arm64, desktop), the engine is first compiled as C
with the same compiler, target and CPU, and the objects are linked into that library.

    python3 platform/mpc/build.py                 # everything (native + arm32 + arm64), validated
    python3 platform/mpc/build.py --target arm32  # SDK options pass through

Output: platform/mpc/InfeKt/build/InfeKt - VST - Infekted TI/  (copy that folder into "VST2 Plugins").
Needs Python 3 and zig (the SDK installs it on first use, or set ZIG=/path/to/zig).
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
SDK = os.path.join(ROOT, "third_party", "mpc-plugin-sdk")
ENGINE = os.path.join(ROOT, "engine")
PROJECT = os.path.join(HERE, "InfeKt")

# The engine's build options. The C++ wrapper sees the same ones (sy_synth's layout depends on them).
ENGINE_DEFINES = [
    "SY_MAX_VOICES=32",       # voice pool (MAX VOICES 1..32); a 32-bit MPC cannot play more anyway
    "SY_DELAY_FRAMES=32768",  # delay line per channel: 0.74 s at 44.1 kHz (as the desktop plugin)
    "SY_UNI_CAP",             # unison caps and stealing
    "HYB_RV_BITS=32",
    "SY_OSC_CLEAN=0",         # the measured (ORIGINAL) oscillators only: CLEAN mode compiled out
]
ENGINE_CFLAGS = ["-std=gnu99", "-O2", "-fPIC", "-ffunction-sections", "-fdata-sections",
                 "-fvisibility=hidden", "-ffp-contract=off", "-fno-math-errno", "-w"]

sys.path.insert(0, os.path.join(SDK, "tools"))
import build as sdk  # noqa: E402  (the SDK's tools/build.py)


def engine_sources():
    return sorted(os.path.join(ENGINE, f) for f in os.listdir(ENGINE) if f.endswith(".c"))


def compile_engine(cxx_argv, label, obj_dir):
    """Compiles engine/*.c with the compiler of cxx_argv (zig c++ ... -target T -mcpu=C ...)."""
    if "c++" not in cxx_argv:
        raise sdk.BuildError("platform/mpc/build.py supports the zig toolchain only (the default)")
    i = cxx_argv.index("c++")
    cc = cxx_argv[:i] + ["cc"]
    target = []
    for j, a in enumerate(cxx_argv):
        if a == "-target" and j + 1 < len(cxx_argv):
            target += ["-target", cxx_argv[j + 1]]
        elif a.startswith("-mcpu=") or a in ("-g", "-O0"):
            target.append(a)
    os.makedirs(obj_dir, exist_ok=True)
    objs = []
    for src in engine_sources():
        obj = os.path.join(obj_dir, os.path.basename(src)[:-2] + ".o")
        argv = cc + ENGINE_CFLAGS + target + ["-I" + ENGINE] + ["-D" + d for d in ENGINE_DEFINES] + ["-c", src, "-o", obj]
        p = subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if p.returncode != 0:
            sdk.log(p.stdout)
            raise sdk.BuildError("engine build (%s) failed on %s" % (label, os.path.basename(src)))
        objs.append(obj)
    sdk.log("  [%s] engine: %d C files" % (label, len(objs)))
    return objs


_orig_compile = sdk.Builder.compile


def compile_with_engine(self, label, argv, output, allow_version_script_retry=False):
    obj_dir = os.path.join(PROJECT, "build", "engine-obj", label.replace(" ", "_").replace("/", "_"))
    objs = compile_engine(argv, label, obj_dir)
    i = argv.index("c++") + 1
    argv = argv[:i] + ["-I" + ENGINE] + argv[i:] + objs
    return _orig_compile(self, label, argv, output, allow_version_script_retry)


sdk.Builder.compile = compile_with_engine


def main():
    gen = os.path.join(HERE, "tools", "gen_tables.py")
    subprocess.check_call([sys.executable, gen])
    args = [PROJECT] + sys.argv[1:]
    for d in ENGINE_DEFINES:
        args += ["--define", d]
    return sdk.main(args)


if __name__ == "__main__":
    sys.exit(main())
