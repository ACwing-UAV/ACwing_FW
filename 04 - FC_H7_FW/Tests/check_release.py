#!/usr/bin/env python3
"""A whole release with keys made for this test: keys.py, make release, sign_release.py (ADR 0025). The real keys are not needed."""
import contextlib
import io
import os
import shutil
import subprocess
import sys
import tempfile

TOP = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(TOP, "release"))
import key_table  # noqa: E402
import keys  # noqa: E402
import sign_release  # noqa: E402

DEV = os.path.join(key_table.KEYS, "dev-ecdsa-p256.pem")
PASSWORDS = ("a test password 1", "a test password 2")
done = bad = 0


def check(ok, what):
    global done, bad
    done += 1
    if not ok:
        bad += 1
        print("FAIL " + what)


def refused(what, reason, f, *a):
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            f(*a)
    except SystemExit as e:
        return check(reason in str(e), f"{what}: refused, but for: {e}")
    return check(False, what + ": not refused")


def copy(source, target, **files):
    shutil.copytree(source, target)
    for name, data in files.items():
        with open(os.path.join(target, name + ".bin"), "wb") as f:
            f.write(data)
    return target


def make_release(table):
    r = subprocess.run(["make", "-j4", "release", "BOARD=fc_b", "KEY_RELEASE=" + table], cwd=TOP, capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stdout[-2000:] + r.stderr[-2000:])


def main():
    work = tempfile.mkdtemp(prefix="acwing_release_")
    table, folder, build = os.path.join(work, "keys.c"), os.path.join(work, "keys"), os.path.join(TOP, "build", "release")
    pem = keys.make(folder, PASSWORDS, table)

    refused("a second pair", "already in the repository", keys.make, folder + "2", PASSWORDS, table)
    refused("keys over others", "already", keys.make, folder, PASSWORDS, table + "2")
    refused("keys in the repository", "inside a git repository", keys.make, os.path.join(TOP, "x"), PASSWORDS, table + "2")
    refused("one password", "must be different", keys.make, folder + "2", (PASSWORDS[0],) * 2, table + "2")
    check(all(os.stat(p).st_mode & 0o077 == 0 and "ENCRYPTED" in open(p, encoding="ascii").readline() for p in pem), "private files, encrypted")
    check([keys.which(p, w, table) for p, w in zip(pem, PASSWORDS)] == ["release", "reserve"], "keys.py check")
    refused("wrong password", "wrong password", keys.which, pem[0], PASSWORDS[1], table)

    make_release(table)
    out = os.path.join(work, "out")
    for p, w, name in zip(pem, PASSWORDS, ("release", "reserve")):
        os.environ["RELEASE_KEY_PASSWORD"] = w
        check(sign_release.release(p, build, out, table) == name, f"signed with the {name} key")
    check(len(os.listdir(out)) == 3, "image, bootloader, sums")

    boot, app = (sign_release.read(os.path.join(build, n + ".bin")) for n in ("ACwing_boot_H7", "ACwing_FC_H7"))
    release, reserve = key_table.read(table)
    dev = key_table.read(key_table.DEV_KEY)[0]
    del os.environ["RELEASE_KEY_PASSWORD"]
    refused("signed with the development key", "not a release key", sign_release.release, DEV, build, out, table)
    check(not any(n.endswith(".signed.bin") for n in os.listdir(out)), "the image signed with a wrong key is deleted")
    for what, files in (("bootloader", {"ACwing_boot_H7": boot.replace(release, dev)}), ("firmware", {"ACwing_FC_H7": app.replace(reserve, dev)})):
        refused(f"{what} with the development key", f"the {what} accepts the development key", sign_release.release, pem[0],
                copy(build, os.path.join(work, what), **files), out, table)
    refused("built with other keys", "not built with the release keys", sign_release.release, pem[0],
            copy(build, os.path.join(work, "other"), ACwing_FC_H7=app.replace(release, bytes(91))), out, table)
    key_table.write(table + "3", dev, reserve)
    refused("development key in the table", "among the release keys", sign_release.release, pem[0], build, out, table + "3")

    keys.withdraw(table)                                             # the release key was stolen
    os.environ["RELEASE_KEY_PASSWORD"] = PASSWORDS[0]
    refused("withdrawn, old build", "not a release key", sign_release.release, pem[0], build, out, table)
    make_release(table)
    check(release not in sign_release.read(os.path.join(build, "ACwing_FC_H7.bin")), "the next firmware does not know the stolen key")
    os.environ["RELEASE_KEY_PASSWORD"] = PASSWORDS[1]
    check(sign_release.release(pem[1], build, out, table) == "reserve" and keys.which(pem[1], PASSWORDS[1], table) == "reserve", "the reserve key alone")
    refused("withdrawn twice", "nothing to withdraw", keys.withdraw, table)
    shutil.rmtree(work)
    print(f"release: {done} checks, {bad} failed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
