#!/usr/bin/env python3
"""Run the opt-in native firmware regression suite on a clean checkout."""

import argparse
import gzip
import hashlib
import itertools
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
MANIFEST = json.loads((HERE / "manifest.json").read_text())


def git(root, *args):
    return subprocess.check_output(("git", "-C", str(root), *args))


def prepare_clock_compiler(directory, native_cc):
    # Historical unaffected probes link a standalone SystemCoreClock symbol.
    # The primary suites instead inject their own DWT/clock projection.
    (directory / "clock.c").write_text(
        "#include <stdint.h>\nuint32_t SystemCoreClock = 72000000U;\n"
    )
    wrapper = directory / "cc"
    wrapper.write_text(
        '#!/bin/bash\n'
        'for arg in "$@"; do\n'
        '    if [[ "$arg" == -c ]]; then exec "$REFACTOR_NATIVE_CC" "$@"; fi\n'
        'done\n'
        'exec "$REFACTOR_NATIVE_CC" "$@" "$(dirname "$0")/clock.c"\n'
    )
    wrapper.chmod(0o755)
    return dict(
        PATH=str(directory) + os.pathsep + os.environ["PATH"],
        CC=str(wrapper),
        REFACTOR_NATIVE_CC=native_cc,
    )


def suite_command(suite, root, sha):
    fixture = str(HERE / "fixtures" / suite["fixture"])
    prefix = [sys.executable, "-B", fixture] if suite["language"] == "python" else ["bash", fixture]
    suffix = ["candidate"] if suite["mode"].endswith("candidate") else []
    return [*prefix, str(root), sha, *suffix]


def compare(name, actual, expected):
    if actual == expected:
        return
    for line, (want, got) in enumerate(
        itertools.zip_longest(expected.splitlines(keepends=True), actual.splitlines(keepends=True)),
        start=1,
    ):
        if want != got:
            raise RuntimeError(
                f"{name}: first trace mismatch at line {line}\n  expected: {want!r}\n  actual:   {got!r}"
            )
    raise RuntimeError(f"{name}: trace bytes differ")


def run_suite(name, suite, root, sha, env, clock_env):
    env = dict(env)
    if suite["mode"].startswith("clock-") or suite["mode"] == "clock":
        env.update(clock_env)
    if suite["mode"] == "clock-projected":
        env["PROJECT_P2B"] = "1"

    expected = gzip.decompress((HERE / "goldens" / f"{name}.txt.gz").read_bytes())
    if hashlib.sha256(expected).hexdigest() != suite["sha256"]:
        raise RuntimeError(f"{name}: golden trace does not match its provenance checksum")
    result = subprocess.run(
        suite_command(suite, root, sha), cwd=root, env=env, stdout=subprocess.PIPE, timeout=120
    )
    if result.returncode:
        tail = result.stdout.decode(errors="replace").splitlines()[-15:]
        raise RuntimeError(f"{name}: probe exited {result.returncode}\n" + "\n".join(tail))
    compare(name, result.stdout, expected)
    rows = result.stdout.splitlines()
    if len(rows) != suite["rows"]:
        raise RuntimeError(f"{name}: expected {suite['rows']} trace rows")
    details = []
    for label, prefix in (("cases", b"case "), ("assertions", b"PASS ")):
        if suite[label] is not None:
            count = sum(row.startswith(prefix) for row in rows)
            if count != suite[label]:
                raise RuntimeError(f"{name}: expected {suite[label]} {label}, got {count}")
            details.append(f"{count} {label}")
    details.append(f"{len(rows)} matching trace rows")
    print(f"PASS {name}: {', '.join(details)}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, default=HERE.parent.parent)
    parser.add_argument("--expect-sha", help="require this exact full Git HEAD")
    parser.add_argument("--suite", action="append", choices=MANIFEST["suites"],
                        help="run only the named suite (repeatable)")
    args = parser.parse_args()
    root = args.repo.resolve()
    try:
        sha = git(root, "rev-parse", "HEAD").decode().strip()
        if args.expect_sha is not None and sha != args.expect_sha:
            raise RuntimeError(f"expected HEAD {args.expect_sha}, found {sha}")
        if git(root, "status", "--porcelain"):
            raise RuntimeError("firmware checkout must be clean; use a separate checkout for edits")
        if sys.flags.optimize:
            raise RuntimeError("run without Python optimization so probe assertions remain enabled")
        tools = {name: shutil.which(name) for name in ("cc", "bash", "nm", "awk", "timeout")}
        absent = [name for name, path in tools.items() if path is None]
        if absent:
            raise RuntimeError(f"missing native tools: {', '.join(absent)}")
        env = dict(os.environ, LC_ALL="C", PYTHONHASHSEED="0", PYTHONDONTWRITEBYTECODE="1")
        for key in ("PYTHONOPTIMIZE", "PROJECT_P2B"):
            env.pop(key, None)
        env["CC"] = tools["cc"]
        names = args.suite or list(MANIFEST["suites"])
        with tempfile.TemporaryDirectory(prefix="firmware-refactor-") as tmp:
            clock_env = prepare_clock_compiler(Path(tmp), tools["cc"])
            for name in names:
                run_suite(name, MANIFEST["suites"][name], root, sha, env, clock_env)
        print(f"PASS {len(names)} native suites on {sha}")
    except (OSError, subprocess.SubprocessError, RuntimeError) as error:
        print(f"FAIL {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
