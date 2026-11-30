"""Automatic experiment records.

Every batch run appends one entry to the "自动实验记录" section at the end of PROGRESS.md, tagged with a code
version (hash of all controller/simulation sources + config.yaml), so a result can always be traced back to the
code that produced it (the project has no git history).
"""
import datetime
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SOURCE_DIRS = ("sim", "perception", "control", "fsm", "eval", "viz")
SECTION = "## 自动实验记录"


def code_version():
    """Short content hash of the sources that determine task behaviour."""
    h = hashlib.sha256()
    files = sorted(p for d in SOURCE_DIRS for p in (ROOT / d).rglob("*.py")) + [ROOT / "config.yaml"]
    for p in files:
        h.update(str(p.relative_to(ROOT)).encode())
        h.update(p.read_bytes())
    return h.hexdigest()[:8]


def append_progress(title, lines, version=None, path=ROOT / "PROGRESS.md"):
    """Append a dated entry (title + bullet lines) under the auto-record section of PROGRESS.md.
    `version` should be taken when the run starts (sources may be edited while a long batch runs)."""
    text = path.read_text(encoding="utf-8")
    if SECTION not in text:
        text = text.rstrip() + f"\n\n{SECTION}\n（由 experiments/record.py 自动追加；code 为源码哈希）\n"
    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    entry = f"\n### {stamp} {title} (code {version or code_version()})\n" + "".join(f"- {ln}\n" for ln in lines)
    path.write_text(text.rstrip() + "\n" + entry, encoding="utf-8")
