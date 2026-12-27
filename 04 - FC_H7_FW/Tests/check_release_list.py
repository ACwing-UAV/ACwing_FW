#!/usr/bin/env python3
"""The list of the releases for the app (release/release_list.py), with releases invented here: no network."""
import hashlib
import json
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "release"))
import release_list as rl  # noqa: E402

FILES = {}


def release(version, board="fc_b", **more):
    name = f"ACwing-FC-{board}-{version}.signed.bin"
    data = FILES["https://files/" + name] = (name * 40).encode()
    boot = {"name": f"ACwing-bootloader-{board}-{version}.bin", "size": 5, "browser_download_url": "https://files/none"}
    return {"draft": False, "prerelease": False, "published_at": "2027-01-02T03:04:05Z", "html_url": "https://page/" + version, **more,
            "assets": [boot, {"name": name, "size": len(data), "digest": "sha256:" + hashlib.sha256(data).hexdigest(), "browser_download_url": "https://files/" + name}]}


def fetch(url):
    if "/releases?" in url:
        page = int(url.rsplit("=", 1)[1])
        return json.dumps(ALL[100 * (page - 1):100 * page]).encode()
    return FILES[url]


def stops(f, *a):
    try:
        f(*a)
    except SystemExit:
        return True
    return False


ALL = [release(f"0.{n}.0") for n in range(1, 13)] + [release("0.9.1"), release("0.99.0", draft=True), release("0.98.0", prerelease=True), release("0.5.0", "nucleo_h743")]
ALL += [{"draft": True, "prerelease": False, "assets": []}] * 90 + [release("0.20.0")]       # the last one on the second page
with tempfile.TemporaryDirectory() as out:
    rl.build(out, rl.published(fetch), fetch)
    with open(os.path.join(out, "manifest.json"), encoding="utf-8") as f:
        m = json.load(f)
    b = m["fc"]["B"]
    assert m["schema"] == 1 and set(m["fc"]) == {"B", "N"}, m["fc"].keys()
    assert [x["version"] for x in b] == ["0.20.0", "0.12.0", "0.11.0", "0.10.0", "0.9.1", "0.9.0", "0.8.0", "0.7.0", "0.6.0", "0.5.0"], b
    assert b[0]["date"] == "2027-01-02" and b[0]["page"] == "https://page/0.20.0"
    for x in b:
        with open(os.path.join(out, x["file"]), "rb") as f:
            data = f.read()
        assert len(data) == x["size"] and hashlib.sha256(data).hexdigest() == x["sha256"]
    assert len(os.listdir(out)) == 1 + 10 + 1, "manifest, ten of the flight board, one of the NUCLEO"
    assert rl.build(out, [], fetch) == {}, "no release yet"
    FILES["https://files/ACwing-FC-fc_b-0.20.0.signed.bin"] = b"another"
    assert stops(rl.build, out, rl.published(fetch), fetch), "a damaged file must stop the site"
print("release list: good")
