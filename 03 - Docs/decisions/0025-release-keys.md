# 0025. Two release keys: one in GitHub, one in reserve

- **Status:** Accepted. The tools are tested on the PC, the keys are still to be made
- **Date:** 2026-12-27

## Context

The bootloader starts only signed images. So far the only key is the development one, and its private half is in the public repository:
since firmware 0.46.0 the drone takes an image over Bluetooth, so **anyone could sign one that it accepts**.

The bootloader is never updated in the field. The keys inside it stay there as long as the drone lives.

## Decision

### 1. Two keys, both accepted by the bootloader

| Key | Signs | Private half |
|---|---|---|
| release | every release | secret of GitHub Actions, and copies of the owner |
| reserve | nothing, until the first one is lost or stolen | **never on GitHub**: copies of the owner, not connected to anything |

Without the reserve key, losing the first one would mean the debugger on every drone.

### 2. The release key is a secret of GitHub

Choice of the owner, for releases made by a tag alone. A key only on the owner's computer would be safer: with this choice, who can approve
a run of the environment `release` can sign. What limits it:

- the secret belongs to the **environment `release`**: only tags `v*`, and each run waits for the approval of the owner;
- the file is encrypted, and its password is a second secret;
- the build runs in another job, without the key. The job that signs compiles nothing; its actions are fixed by commit and its packages by
  hash;
- the release is a **draft**: the owner publishes it.

### 3. Builds that cannot be mixed

- `make release` puts the two public halves in the bootloader **and** in the firmware, which checks what it receives with the same code.
- `sign_release.py` refuses files that contain the development key or miss a release key, and verifies its own signature.
- The bench goes on with the development key. A drone with a release bootloader refuses its images, and the other way round.

### 4. The list of the releases

- When a release is published, changed or withdrawn, `release-list.yml` builds the documentation site again. `release_list.py` puts in
  `releases/` a `manifest.json` and the last 10 versions of each board, because a web page cannot read the files of a GitHub release.
- The app shows the newest version for the revision of the drone (`hwRev` of CAPS) and keeps the file on the device. It installs nothing by
  itself.
- **The list is not trusted.** Whoever changes the site can offer an old version, or hide a new one, but not make the drone accept a file
  that is not signed.
- Not done, from ADR 0015 §4–5: `minApp` and the version of the app itself. They are needed with the first firmware that an older app cannot
  drive, and when the app is in the stores.

## Consequences

- **The two public halves must be in the repository before the first drone leaves the bench.** Changing them later takes the debugger.
- A stolen release key can be withdrawn only in part. A firmware signed with the reserve key and built without the stolen one refuses it over
  USB and Bluetooth; the bootloader still starts it, for whoever holds the drone and a debugger.
- After that the drone has one key left. A new bootloader with two new keys is then due, with the debugger.
- The debugger port stays open: it can write any bootloader. Closing it (RDP of the chip) is another decision.
- A release has the motors off, as every build until the first flight (`MOTORS_ENABLE` in the Makefile).

## Alternatives considered

- **Release key only on the owner's computer:** nothing to steal from GitHub, one command by hand for each release. Safer, not chosen for
  the convenience. `sign_release.py` works there too, so the choice can be changed without touching a drone.
- **Hardware token:** the key cannot be copied, but it takes a second one in reserve and other code to sign.
- **One key:** simpler, and no way back after a loss.
