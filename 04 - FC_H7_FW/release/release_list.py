#!/usr/bin/env python3
"""The published releases for the site, where the app reads them (ADR 0025):  release_list.py OUT_FOLDER

It writes manifest.json and a copy of the last firmware files, since the assets of a GitHub release cannot be read by a web page.
Drafts and pre-releases stay out. The app does not have to trust this list: the drone checks the signature."""
import hashlib
import json
import os
import re
import sys
import urllib.request

REPOSITORY = os.environ.get("GITHUB_REPOSITORY", "ACwing-UAV/ACwing_FW")
BOARDS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "board")
KEEP = 10                                                           # versions for each board
NAME = re.compile(r"ACwing-FC-(\w+)-(\d+\.\d+\.\d+)\.signed\.bin")  # as sign_release.py writes it


def get(url):
    head = {"User-Agent": "release-list"}
    if url.startswith("https://api.github.com/") and os.environ.get("GH_TOKEN"):
        head["Authorization"] = "Bearer " + os.environ["GH_TOKEN"]
    with urllib.request.urlopen(urllib.request.Request(url, headers=head), timeout=60) as r:
        return r.read()


def published(fetch=get):
    found = []
    for page in range(1, 100):
        some = json.loads(fetch(f"https://api.github.com/repos/{REPOSITORY}/releases?per_page=100&page={page}"))
        found += [r for r in some if not r["draft"] and not r["prerelease"]]
        if len(some) < 100:
            break
    return found


def letter(board):
    """The revision that the drone tells the app (CAPS hwRev)."""
    with open(os.path.join(BOARDS, board, "board_pins.h"), encoding="utf-8") as f:
        return re.search(r"#define\s+BOARD_HW_REV\s+'(\w)'", f.read()).group(1)


def number(version):
    return tuple(int(x) for x in version.split("."))


def build(out, releases, fetch=get):
    boards = {}
    for r in releases:
        for a in r["assets"]:
            m = NAME.fullmatch(a["name"])
            if m:
                boards.setdefault(letter(m[1]), []).append((m[2], a, r))
    os.makedirs(out, exist_ok=True)
    fc = {}
    for hw, files in sorted(boards.items()):
        files.sort(key=lambda f: number(f[0]), reverse=True)
        fc[hw] = []
        for version, a, r in files[:KEEP]:
            data = fetch(a["browser_download_url"])
            sha = hashlib.sha256(data).hexdigest()
            if len(data) != a["size"] or a.get("digest") not in (None, "sha256:" + sha):
                sys.exit(f"STOP: {a['name']} arrived damaged")
            with open(os.path.join(out, a["name"]), "wb") as f:
                f.write(data)
            fc[hw].append({"version": version, "file": a["name"], "size": len(data), "sha256": sha, "date": r["published_at"][:10], "page": r["html_url"]})
    with open(os.path.join(out, "manifest.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump({"schema": 1, "fc": fc}, f, indent=1)
        f.write("\n")
    return fc


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    done = build(sys.argv[1], published())
    print("releases: " + (", ".join(f"rev {hw}: {' '.join(e['version'] for e in v)}" for hw, v in done.items()) or "none yet"))
