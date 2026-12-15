"""Repository hygiene: every file that git tracks (or would track) must be publishable as is.

The forbidden strings are assembled at run time, so this file never contains one itself.
"""
from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
EM_DASH = chr(0x2014)
SKIP_DIRS = {".git", ".venv", "__pycache__", ".pytest_cache", ".ruff_cache", "build", "dist"}


def _repo_files() -> list[Path]:
    """Tracked files plus untracked files that are not ignored: what the next commit can contain."""
    try:
        out = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"], cwd=ROOT,
                             capture_output=True, check=True).stdout
        names = [name for name in out.decode("utf-8").split("\0") if name]
        files = [ROOT / name for name in names if (ROOT / name).is_file()]
        if files:
            return files
    except (OSError, subprocess.CalledProcessError):
        pass
    # Not a git checkout (for example an unpacked source archive): walk the tree instead.
    return [p for p in ROOT.rglob("*") if p.is_file() and not SKIP_DIRS & set(p.relative_to(ROOT).parts)
            and not any(part.endswith(".egg-info") for part in p.parts)]


FILES = _repo_files()


def _text(path: Path) -> str | None:
    """The file as text, or None for a binary file."""
    data = path.read_bytes()
    if b"\0" in data:
        return None
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return None


def _searchable(path: Path) -> str:
    """Text to scan: the file itself, or the printable ASCII runs of a binary file."""
    text = _text(path)
    if text is not None:
        return text
    return "\n".join(run.decode("ascii") for run in re.findall(rb"[\x20-\x7e]{6,}", path.read_bytes()))


def _hits(pattern: re.Pattern, skip_binary: bool = False) -> list[str]:
    found = []
    for path in FILES:
        if skip_binary and _text(path) is None:
            continue
        for match in pattern.finditer(_searchable(path)):
            found.append(f"{path.relative_to(ROOT).as_posix()}: {match.group(0)[:60]!r}")
    return found


def test_there_are_files_to_check():
    names = {p.relative_to(ROOT).as_posix() for p in FILES}
    assert len(FILES) >= 30
    for expected in ("README.md", "LICENSE", "pyproject.toml", ".gitignore", ".github/workflows/ci.yml",
                     "firmware/hil_bench/hil_bench.ino", "firmware/hil_bench/hil_core.h",
                     "firmware/host_test/hil_core_harness.c", "src/hil_bridge/cli.py", "src/hil_bridge/parity.py",
                     "logs/live_mavlink_audit.jsonl", "logs/live_hardware_audit.jsonl"):
        assert expected in names, f"{expected} is not part of the repository"


def test_zero_em_dashes_in_every_file():
    encoded = EM_DASH.encode("utf-8")
    offenders = [p.relative_to(ROOT).as_posix() for p in FILES if encoded in p.read_bytes()]
    assert offenders == [], f"U+2014 found in: {offenders}"


def test_zero_em_dash_escapes_and_entities():
    spellings = ["&" + "mdash;", "&#" + "8212;", "&#x" + "2014;", "\\" + "u2014", "\\" + "N{EM DASH}",
                 "\\" + "xe2" + "\\" + "x80" + "\\" + "x94"]
    pattern = re.compile("|".join(re.escape(s) for s in spellings), re.IGNORECASE)
    assert _hits(pattern) == []


def test_no_build_output_or_environment_files_are_tracked():
    for path in FILES:
        parts = path.relative_to(ROOT).parts
        assert parts[0] not in (".venv", "build", "dist"), f"{path} must not be in the repository"
        assert "__pycache__" not in parts, f"{path} is build output"
        assert not path.name.endswith((".pyc", ".o", ".exe", ".elf", ".hex", ".tlog", ".torn")), f"{path} is build or run output"
    ignore = (ROOT / ".gitignore").read_text(encoding="utf-8").split()
    for entry in (".venv/", "__pycache__/", ".ruff_cache/", "*.torn"):
        assert entry in ignore, f"{entry} is missing from .gitignore"


@pytest.mark.parametrize("label, pattern", [
    ("Windows user profile path", r"[A-Za-z]:[\\/]+Users[\\/]"),
    ("Windows user profile path (escaped or URL form)", r"(?i)\bUsers(\\\\|/|%5C)[A-Za-z0-9._-]+(\\\\|/|%5C)(AppData|Desktop|Documents|Downloads|OneDrive)"),
    ("Linux home directory", r"/home/[A-Za-z0-9._-]+"),
    ("macOS home directory", r"/Users/[A-Za-z0-9._-]+"),
    ("WSL mount of a user profile", r"/mnt/[a-z]/Users/"),
    ("Windows machine name", r"\b(DESKTOP|LAPTOP)-[A-Z0-9]{6,}\b"),
    ("private network address", r"\b(192\.168\.\d{1,3}\.\d{1,3}|10\.\d{1,3}\.\d{1,3}\.\d{1,3}|172\.(1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3})\b"),
    ("private host name", r"\b[a-z0-9-]+\.(lan|corp|internal|intranet|home\.arpa)\b"),
])
def test_no_personal_paths_or_private_hosts(label, pattern):
    assert _hits(re.compile(pattern)) == [], label


def test_no_email_addresses():
    pattern = re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+(\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}")
    assert _hits(pattern) == []


def test_no_account_names_in_lowercase():
    """The author's name appears as a name (LICENSE, pyproject). It must never appear as a login or path part."""
    author = next(line for line in (ROOT / "LICENSE").read_text(encoding="utf-8").splitlines()
                  if line.startswith("Copyright")).split()[-2]
    logins = {author.lower(), author.lower()[:5]}
    pattern = re.compile("|".join(rf"(?<![A-Za-z]){re.escape(login)}(?![A-Za-z])" for login in logins))
    assert _hits(pattern) == []


@pytest.mark.parametrize("label, pattern", [
    ("private key block", "-----BEGIN [A-Z ]*" + "PRIVATE KEY-----"),
    ("AWS access key", r"\bAKIA[0-9A-Z]{16}\b"),
    ("GitHub token", r"\bgh[pousr]_[A-Za-z0-9]{30,}\b"),
    ("GitHub fine-grained token", r"\bgithub_pat_[A-Za-z0-9_]{30,}\b"),
    ("API secret key", r"\bsk-[A-Za-z0-9_-]{20,}\b"),
    ("Slack token", r"\bxox[abprs]-[A-Za-z0-9-]{10,}\b"),
    ("Google API key", r"\bAIza[0-9A-Za-z_-]{35}\b"),
    ("bearer token", r"(?i)\bbearer\s+[A-Za-z0-9._-]{20,}"),
    ("hard-coded credential", r"(?i)\b(password|passwd|secret|api[_-]?key|access[_-]?token|auth[_-]?token)\b"
                              r"\s*[:=]\s*['\"][^'\"\s]{6,}['\"]"),
])
def test_no_secrets(label, pattern):
    assert _hits(re.compile(pattern), skip_binary=True) == [], label


def test_serial_port_and_compiler_are_never_hard_coded():
    """The port comes from --port and the compiler from the PATH: neither is written into the code."""
    assert "--port" in (ROOT / "src" / "hil_bridge" / "hud.py").read_text(encoding="utf-8")
    pattern = re.compile(r"""["'](COM\d+|/dev/tty[A-Za-z]+\d+|[A-Za-z]:[\\/][^"'\n]*(gcc|cc|clang)(\.exe)?)["']""")
    for path in FILES:
        if path.suffix == ".py" and "src" in path.relative_to(ROOT).parts:
            match = pattern.search(path.read_text(encoding="utf-8"))
            assert match is None, f"{path.name} hard-codes {match.group(0) if match else ''}"


def test_workflow_is_read_only_and_time_limited():
    """CI gets a read-only token, cannot hang for hours, and leaves no credentials in the checkout."""
    workflow = (ROOT / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
    assert re.search(r"^permissions:\n  contents: read\n", workflow, re.MULTILINE), "top-level permissions: contents: read"
    assert "write" not in re.findall(r"^\s+[a-z-]+: (read|write|none)\s*$", workflow, re.MULTILINE)
    jobs = re.findall(r"^  ([a-z0-9-]+):\n((?:    .*\n|\n)+)", workflow.split("\njobs:\n", 1)[1], re.MULTILINE)
    assert jobs, "no jobs found in the workflow"
    for name, body in jobs:
        assert re.search(r"^    timeout-minutes: \d+$", body, re.MULTILINE), f"job {name} has no timeout-minutes"
    assert workflow.count("uses: actions/checkout@") == workflow.count("persist-credentials: false")
    assert "pull_request_target" not in workflow
    assert "HIL_REQUIRE_COMPILER" in workflow, "CI must fail, not skip, when the parity test has no compiler"
    assert "hil-bench parity" in workflow and "pytest" in workflow and "ruff check" in workflow
