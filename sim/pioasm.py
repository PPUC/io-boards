# PlatformIO pre-script for the simulator environments.
#
# The firmware includes the pioasm output of its .pio programs (*.pio.h,
# not checked in). An RP2040 build generates them; a native build cannot.
# This generates any that are missing or older than their source, with the
# pioasm of the RP2040 toolchain when it is installed, and otherwise stops
# with what to run instead.

import os
import subprocess
import sys

Import("env")  # noqa: F821

project = env.subst("$PROJECT_DIR")  # noqa: F821
packages = os.path.expanduser(os.path.join("~", ".platformio", "packages"))
pioasm = None
for name in ("tool-pioasm-rp2040-earlephilhower",):
    for exe in ("pioasm", "pioasm.exe"):
        candidate = os.path.join(packages, name, exe)
        if os.path.exists(candidate):
            pioasm = candidate

missing = []
for root, _, files in os.walk(os.path.join(project, "src")):
    for f in files:
        if not f.endswith(".pio"):
            continue
        source = os.path.join(root, f)
        header = source + ".h"
        if os.path.exists(header) and os.path.getmtime(header) >= os.path.getmtime(source):
            continue
        if pioasm is None:
            missing.append(header)
            continue
        subprocess.check_call([pioasm, "-o", "c-sdk", source, header])

if missing:
    sys.stderr.write(
        "The simulator needs the generated PIO headers, and no pioasm was found.\n"
        "Build one firmware environment first: pio run -e IO_16_8_1\n"
        "Missing:\n  " + "\n  ".join(missing) + "\n")
    env.Exit(1)  # noqa: F821
