#!/usr/bin/env python3
"""The two release keys (ADR 0025). On your own computer, never on a shared one:  pip install imgtool==2.5.0

  keys.py new [--folder ~/ACwing-keys]   once: makes both keys, with a password each, and writes the public halves in the repository
  keys.py check FILE                     opens a copy of a key and says which one it is. To be done for every copy
  keys.py withdraw                       release key stolen: the next firmware accepts the reserve key alone

The private halves stay in the folder, outside the repository. Nothing is sent anywhere."""
import argparse
import getpass
import os
import sys

import imgtool.keys as ik

import key_table

NAMES = ("release", "reserve")
PASSWORD_MIN = 12


def stop(text):
    sys.exit("STOP: " + text)


def in_repository(folder):
    while True:
        if os.path.exists(os.path.join(folder, ".git")):
            return True
        up = os.path.dirname(folder)
        if up == folder:
            return False
        folder = up


def new_password(name):
    while True:
        p = getpass.getpass(f"Password of the {name} key (at least {PASSWORD_MIN} characters): ")
        if len(p) < PASSWORD_MIN:
            print("Too short.")
        elif p != getpass.getpass("Again: "):
            print("Not the same.")
        else:
            return p


def make(folder, passwords, table=key_table.RELEASE_KEYS):
    folder = os.path.realpath(os.path.expanduser(folder))
    files = [os.path.join(folder, f"acwing-{n}.pem") for n in NAMES]
    if in_repository(folder):
        stop("the folder is inside a git repository, choose another one")
    if os.path.exists(table):
        stop(f"{os.path.basename(table)} is already in the repository: other keys would lock out the drones that have it")
    if any(os.path.exists(f) for f in files):
        stop(f"there are keys in {folder} already")
    if passwords[0] == passwords[1]:
        stop("the two passwords must be different: the first one goes to GitHub, the second one never")
    os.makedirs(folder, mode=0o700, exist_ok=True)
    keys = [ik.ECDSA256P1.generate() for _ in NAMES]
    for key, file, password in zip(keys, files, passwords):
        os.close(os.open(file, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600))
        key.export_private(file, passwd=password.encode())
    key_table.write(table, *(k.get_public_bytes() for k in keys))
    return files


def which(file, password, table=key_table.RELEASE_KEYS):
    try:
        key = ik.load(file, passwd=password.encode())
    except ValueError:
        stop("wrong password, or damaged file")
    public = key.get_public_bytes()
    known_keys = key_table.read(table)
    for name, known in zip(NAMES[-len(known_keys):], known_keys):
        if public == known:
            return name
    stop("this key is not one of those in the repository")


def withdraw(table=key_table.RELEASE_KEYS):
    keys = key_table.read(table)
    if len(keys) != 2:
        stop("there is one key only: nothing to withdraw")
    key_table.write(table, keys[1])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="what", required=True)
    sub.add_parser("new").add_argument("--folder", default="~/ACwing-keys")
    sub.add_parser("check").add_argument("file")
    sub.add_parser("withdraw")
    a = ap.parse_args()
    if a.what == "withdraw":
        withdraw()
        print("Only the reserve key is left in release_pubkeys.c. Next: 03 - Docs/guides/release.md")
        return
    if a.what == "check":
        print(f"good: this is the {which(a.file, getpass.getpass('Password: '))} key")
        return
    files = make(a.folder, [new_password(n) for n in NAMES])
    print("\nMade:\n  " + "\n  ".join(files) + f"\nPublic halves, to be committed: {os.path.relpath(key_table.RELEASE_KEYS)}\n"
          "Now the copies and GitHub: 03 - Docs/guides/release.md")


if __name__ == "__main__":
    main()
