#!/usr/bin/env bash
# Keep release guidance in four files and validate local Markdown links.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"

python3 - <<'PY'
from pathlib import Path
import re
import subprocess
from urllib.parse import unquote, urlsplit

expected = {
    Path("README.md"),
    Path("docs/ARCHITECTURE.md"),
    Path("docs/VALIDATION.md"),
    Path("docs/HARDWARE.md"),
}
tracked = subprocess.check_output(
    ["git", "ls-files", "-z", "*.md", "*.rst", "*.adoc", "*.pdf", "*.docx"],
    text=True,
)
actual = {Path(name) for name in tracked.split("\0") if name}
if actual != expected:
    raise SystemExit(
        f"Release documentation set mismatch: missing {sorted(expected - actual)}, "
        f"extra {sorted(actual - expected)}"
    )

broken = []
for doc in sorted(expected):
    markdown = doc.read_text(encoding="utf-8")
    for link in re.findall(r"\[[^\]\n]+\]\(([^)\n]+)\)", markdown):
        target = urlsplit(link.strip("<>"))
        if target.scheme or target.netloc or not target.path:
            continue
        if not (doc.parent / unquote(target.path)).exists():
            broken.append(f"{doc}: {link}")
if broken:
    raise SystemExit("Broken local documentation links:\n" + "\n".join(broken))
print("Four release documents and their local links verified.")
PY
