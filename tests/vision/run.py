#!/usr/bin/env python3
"""Compile the production vision parser and run native tests with a HAL stub."""

import argparse
import ast
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent.parent


def phone_reports():
    sender = ast.parse(
        (PROJECT / "termux_vision_send.py").read_text(encoding="utf-8-sig")
    )
    for statement in sender.body:
        if isinstance(statement, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "REPORTS"
            for target in statement.targets
        ):
            return ast.literal_eval(statement.value)
    raise ValueError("REPORTS is missing from termux_vision_send.py")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default=os.environ.get("CC", "gcc"))
    parser.add_argument("--cc-arg", action="append", default=[])
    args = parser.parse_args()
    compiler = shutil.which(args.cc)
    if compiler is None:
        parser.error(f"C compiler not found: {args.cc}")

    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env["PATH"]
    with tempfile.TemporaryDirectory(prefix="xiaoche-vision-") as temp:
        exe = Path(temp) / ("test_vision.exe" if os.name == "nt" else "test_vision")
        subprocess.run(
            [compiler, *args.cc_arg, "-std=c11", "-Wall", "-Wextra", "-Werror",
             "-I", str(HERE), "-I", str(PROJECT / "Core" / "Inc"),
             str(HERE / "test_vision.c"), str(PROJECT / "Core" / "Src" / "Vision.c"),
             "-o", str(exe)],
            check=True,
            env=env,
        )
        native = subprocess.run([str(exe)], env=env)
        reports = phone_reports()
        passed = 0
        for text, expected, _ in reports:
            result = subprocess.run(
                [str(exe), "--sample", text, str(expected)], env=env
            )
            success = result.returncode == 0
            passed += success
            label = "PASS" if success else "FAIL"
            print(f"{label}  {text} -> {expected}", flush=True)
        print(f"{passed}/{len(reports)} original phone samples passed")
        return 0 if native.returncode == 0 and passed == len(reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
