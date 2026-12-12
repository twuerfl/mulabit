#!/usr/bin/env python3
"""Licences of the libraries linked into the programs.

Usage: third-party-licenses.py <target triple> [<output file>]

Fails if a library has a licence that is not in ACCEPTED (new dependency:
check the licence first). With an output file: writes the list of the
libraries and all licence texts, part of every package.
"""
import json
import os
import re
import subprocess
import sys

PROGRAMS = ["mulabit-cli", "mulabit-gui", "mulabit-mcp"]
# Permissive licences: compatible with MIT OR Apache-2.0, notice to be kept.
# The font licences concern the fonts embedded in the GUI.
ACCEPTED = {
    "MIT", "MIT-0", "Apache-2.0", "Apache-2.0 WITH LLVM-exception", "0BSD",
    "BSD-2-Clause", "BSD-3-Clause", "ISC", "Zlib", "Unicode-3.0", "Unlicense",
    "OFL-1.1", "Ubuntu-font-1.0",
}
LICENCE_FILE = re.compile(r"^(licen[sc]e|copying|copyright|notice|unlicense)", re.I)
FONT_LICENCE = re.compile(r"^(OFL|UFL|.*licen[sc]e|.*Regular)\.txt$", re.I)


def accepted(expression):
    """SPDX expression: every AND term needs one accepted OR alternative."""
    expression = expression.replace("/", " OR ")
    # no nesting beyond "(A OR B) AND C" in practice; anything else fails
    terms = re.split(r"\s+AND\s+", expression)
    return all(
        any(a.strip(" ()") in ACCEPTED for a in re.split(r"\s+OR\s+", term))
        for term in terms
    )


def run(*args):
    return subprocess.run(
        args, check=True, capture_output=True, text=True, encoding="utf-8"
    ).stdout


def libraries(target):
    tree = run(
        "cargo", "tree", "--locked", "-e", "normal,no-proc-macro", "--target", target,
        *[a for p in PROGRAMS for a in ("-p", p)], "--prefix", "none", "-f", "{p}",
    )
    linked = {tuple(line.split()[:2]) for line in tree.splitlines() if line.strip()}
    packages = json.loads(run("cargo", "metadata", "--locked", "--format-version", "1"))
    found = [
        p for p in packages["packages"]
        if (p["name"], "v" + p["version"]) in linked and not p["name"].startswith("mulabit")
    ]
    return sorted(found, key=lambda p: (p["name"], p["version"]))


def texts(package):
    """(file name, text) of the licence files of a library."""
    folder = os.path.dirname(package["manifest_path"])
    files = [os.path.join(folder, f) for f in os.listdir(folder) if LICENCE_FILE.match(f)]
    fonts = os.path.join(folder, "fonts")
    if os.path.isdir(fonts):
        files += [os.path.join(fonts, f) for f in os.listdir(fonts) if FONT_LICENCE.match(f)]
    result = []
    for path in sorted(files):
        if os.path.isfile(path):
            with open(path, encoding="utf-8", errors="replace") as f:
                result.append((os.path.basename(path), f.read().replace("\r\n", "\n").strip()))
    return result


def main():
    found = libraries(sys.argv[1])
    bad = [p for p in found if not accepted(p["license"] or "")]
    for p in bad:
        print(f"licence not accepted: {p['name']} {p['version']}: {p['license']}")
    print(f"{len(found)} libraries, {len(bad)} not accepted")
    if bad or not found:
        sys.exit(1)
    if len(sys.argv) < 3:
        return
    own_text = {}  # text -> libraries that carry it
    without = []
    for p in found:
        label = f"{p['name']} {p['version']}"
        carried = texts(p)
        if not carried:
            without.append(p)
        for name, text in carried:
            own_text.setdefault((name, text), []).append(label)
    with open(sys.argv[2], "w", encoding="utf-8", newline="\n") as out:
        out.write(
            "Third-party libraries in the MULABIT programs\n\n"
            "MULABIT itself is licensed under MIT OR Apache-2.0 (LICENSE-MIT,\n"
            "LICENSE-APACHE). The programs contain the libraries below under their own\n"
            "licences. The source of each library is at the address given, for libraries\n"
            "of crates.io also at https://crates.io/crates/<name>/<version>.\n\n"
        )
        for p in found:
            out.write(f"{p['name']} {p['version']}: {p['license']}; {p['repository'] or ''}\n")
        out.write(
            "\nThe following libraries carry no licence file. Their copyright holders are\n"
            "the authors named; the texts of their licences are in LICENSE-MIT and\n"
            "LICENSE-APACHE (conditions and disclaimer) or below:\n\n"
        )
        for p in without:
            authors = ", ".join(re.sub(r"\s*<[^>]*>", "", a) for a in p["authors"])
            out.write(f"{p['name']} {p['version']}: {p['license']}; "
                      f"{authors or 'the contributors of ' + (p['repository'] or p['name'])}\n")
        for (name, text), users in own_text.items():
            out.write(f"\n{'=' * 78}\n{name} of {', '.join(users)}\n{'=' * 78}\n\n{text}\n")


main()
