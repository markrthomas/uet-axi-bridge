#!/usr/bin/env python3
"""yosys_compat.py — make rtl/*.sv readable by the open-source Yosys frontend.

Yosys' built-in SystemVerilog frontend (0.33, the Ubuntu 24.04 package that CI
installs) understands packages and fully qualified `pkg::NAME` references but
not `import pkg::*;`. Rather than bend the RTL to one tool, the formal flow
runs each module through this filter:

  * drop every `import uet_pkg::*;` line, and
  * qualify every identifier the package defines (localparams + typedefs) as
    `uet_pkg::NAME`.

The package file itself is copied through unchanged. Output goes to a build
directory; rtl/ is never modified.

usage: yosys_compat.py <pkg.sv> <outdir> <module.sv> [<module.sv> ...]
"""
import pathlib
import re
import shutil
import sys

PKG = "uet_pkg"


def package_names(pkg_text: str) -> list[str]:
    names = set(re.findall(r"\blocalparam\b[^=;]*?\b(\w+)\s*=", pkg_text))
    names |= set(re.findall(r"\}\s*(\w+)\s*;", pkg_text))            # struct typedefs
    names |= set(re.findall(r"\btypedef\b[^;{}]*?\b(\w+)\s*;", pkg_text))
    return sorted(names, key=len, reverse=True)


def convert(text: str, names: list[str]) -> str:
    text = re.sub(rf"^\s*import\s+{PKG}::\*\s*;\s*$\n?", "", text, flags=re.M)
    pat = re.compile(r"(?<![\w:$`])\b(" + "|".join(map(re.escape, names)) + r")\b")
    out = []
    for line in text.splitlines(keepends=True):
        code, sep, comment = line.partition("//")
        out.append(pat.sub(rf"{PKG}::\1", code) + sep + comment)
    return "".join(out)


def main(argv: list[str]) -> int:
    if len(argv) < 4:
        print(__doc__, file=sys.stderr)
        return 2
    pkg, outdir, mods = pathlib.Path(argv[1]), pathlib.Path(argv[2]), argv[3:]
    outdir.mkdir(parents=True, exist_ok=True)
    shutil.copy(pkg, outdir / pkg.name)
    names = package_names(pkg.read_text())
    for m in map(pathlib.Path, mods):
        (outdir / m.name).write_text(convert(m.read_text(), names))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
