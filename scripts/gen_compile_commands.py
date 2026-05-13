#!/usr/bin/env python3
"""Emit compile_commands.json for clangd / C++ extension (paths = this machine)."""
from __future__ import annotations

import json
import os
from pathlib import Path


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    root_s = str(root)

    def entry(rel_cpp: str, extra_include: list[str], out_rel: str) -> dict:
        src = root / rel_cpp
        out = root / out_rel
        args = [
            "g++",
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-fPIC",
            "-MMD",
            "-MP",
            f"-I{root_s}/dependancies/sfml/include",
            *[f"-I{p}" for p in extra_include],
            "-c",
            str(src),
            "-o",
            str(out),
        ]
        return {"directory": root_s, "arguments": args, "file": str(src)}

    entries: list[dict] = []

    for path in sorted(root.glob("src/**/*.cpp")):
        rel = path.relative_to(root).as_posix()
        obj = "build/" + rel[4:].replace(".cpp", ".o")
        entries.append(entry(rel, [], obj))

    for path in sorted((root / "examples").glob("*/main.cpp")):
        rel = path.relative_to(root).as_posix()
        slug = path.parent.name
        entries.append(
            entry(rel, [f"{root_s}/include"], f"build/examples_{slug}.o")
        )

    out_path = root / "compile_commands.json"
    out_path.write_text(json.dumps(entries, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {len(entries)} entries to {out_path}")


if __name__ == "__main__":
    main()
