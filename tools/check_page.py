#!/usr/bin/env python3
"""Checks the setup page: its script parses, and every element the script looks up exists.

    python3 tools/check_page.py        (needs node)
"""
import re
import subprocess
import sys
from pathlib import Path

PAGE = Path(__file__).resolve().parent.parent / "main" / "web" / "index.html"


def main():
    html = PAGE.read_text(encoding="utf-8")
    scripts = re.findall(r"<script>\n(.*?)</script>", html, re.S)
    if not scripts:
        sys.exit("no script found in the page")
    code = "\n".join(scripts)
    r = subprocess.run(["node", "--check", "-"], input=code, text=True, capture_output=True)
    if r.returncode:
        sys.exit(r.stderr)
    ids = re.findall(r'\bid="([^"]+)"', html)
    twice = sorted({i for i in ids if ids.count(i) > 1})
    used = set(re.findall(r"""\$\(["']#([A-Za-z][\w-]*)["']\)""", code))
    missing = sorted(used - set(ids))
    if missing or twice:
        sys.exit("missing ids: %s; duplicate ids: %s" % (missing, twice))
    print("setup page: script parses, %d ids used, all present" % len(used))


if __name__ == "__main__":
    main()
