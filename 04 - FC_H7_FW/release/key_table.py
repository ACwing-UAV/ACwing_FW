"""The file of the public keys in C (../../00 - FC_FW/Boot/keys): written by keys.py, read before a release is signed."""
import base64
import os
import re

KEYS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "00 - FC_FW", "Boot", "keys")
RELEASE_KEYS = os.path.join(KEYS, "release_pubkeys.c")
DEV_KEY = os.path.join(KEYS, "dev_pubkey.c")


def _array(name, der):
    rows = "\n".join("    " + " ".join(f"0x{b:02x}," for b in der[i:i + 8]) for i in range(0, len(der), 8))
    return f"const unsigned char {name}[] = {{\n{rows}\n}};\nconst unsigned int {name}_len = {len(der)};\n"


def write(path, release, reserve=None):
    """reserve None: the other key was withdrawn, only one is left."""
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("/* Made by release/keys.py. Do not edit: the drones with this bootloader accept their keys for ever (ADR 0025). */\n"
                + _array("ecdsa_pub_key", release) + ("#define KEY_RESERVE\n" + _array("ecdsa_reserve_key", reserve) if reserve else ""))


def read(path):
    """The keys in the file, DER, the release one first."""
    with open(path, encoding="utf-8") as f:
        text = f.read()
    return [bytes(int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})", body)) for body in re.findall(r"\[\]\s*=\s*\{(.*?)\}", text, re.S)]


def pem(der):
    b = base64.b64encode(der).decode()
    return "-----BEGIN PUBLIC KEY-----\n" + "\n".join(b[i:i + 64] for i in range(0, len(b), 64)) + "\n-----END PUBLIC KEY-----\n"
