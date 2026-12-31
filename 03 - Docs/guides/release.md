# Release of the firmware

Files for a drone that leaves the bench: the bootloader, once, with the debugger; the signed firmware, from the app or from the PC. For the
reasons see [ADR 0025](../decisions/0025-release-keys.md).

## Once: the keys

On your own computer, in a copy of the repository. **Never on a shared machine, and never paste a key or a password in a chat.**

1. Make the two keys. It asks for two different passwords: write them in your password manager.

    ```bash
    pip3 install imgtool==2.5.0
    ```

    ```bash
    python3 "04 - FC_H7_FW/release/keys.py" new
    ```

2. Copy `acwing-release.pem` and `acwing-reserve.pem` from `~/ACwing-keys` to **two USB sticks, kept in two places**. The passwords do not go
   on the sticks.
3. Open each copy from its stick. A copy never opened is not a copy.

    ```bash
    python3 "04 - FC_H7_FW/release/keys.py" check /Volumes/STICK/acwing-reserve.pem
    ```

4. Delete `acwing-reserve.pem` from the computer.
5. Commit `00 - FC_FW/Boot/keys/release_pubkeys.c` with a pull request. It has the public halves only.

## Once: GitHub

In the repository, **Settings › Environments › New environment**, name `release`:

1. **Required reviewers:** yourself. Leave "Prevent self-review" off.
2. Turn off "Allow administrators to bypass configured protection rules".
3. **Deployment branches and tags:** "Selected branches and tags", then a **tag** rule `v*`.
4. **Environment secrets** (not the ones of the repository, which every workflow can read):

    | Name | Value |
    |---|---|
    | `RELEASE_KEY` | the whole content of `acwing-release.pem` |
    | `RELEASE_KEY_PASSWORD` | its password |

    This command puts the file in the clipboard of a Mac:

    ```bash
    pbcopy < ~/ACwing-keys/acwing-release.pem
    ```

GitHub never shows a secret again: the copies on the sticks are the only ones you can read. Turn on two-factor authentication for every
account that can write in the repository.

## Each release

1. Raise the version in `app_task.h` and merge it. The CI of main must be green.
2. Put the tag on main:

    ```bash
    git tag v0.47.0 origin/main && git push origin v0.47.0
    ```

3. In **Actions › release**, look at the job `build`, then approve the job `sign`. **Approve only a tag that you pushed yourself.**
4. In **Releases** there is a draft with the signed firmware, the bootloader and `SHA256SUMS`. Try it on a drone, then publish it.
5. A few minutes later the app offers it. To withdraw a version, edit the release and tick "Set as a pre-release": the drones that have it keep it.

A new drone needs both files, with the debugger:

```bash
STM32_Programmer_CLI -c port=SWD mode=UR -w ACwing-bootloader-fc_a-0.47.0.bin 0x08000000 -v -w ACwing-FC-fc_a-0.47.0.signed.bin 0x08020000 -v -rst
```

After that the updates come from the app.

## Without GitHub

The same files on your computer, with the ARM toolchain. It asks for the password:

```bash
make -C "04 - FC_H7_FW" release
```

```bash
python3 "04 - FC_H7_FW/release/sign_release.py" --key ~/ACwing-keys/acwing-release.pem
```

The files are in `04 - FC_H7_FW/build/signed`.

## Release key lost

The drones are fine. Take the copy on the stick. If there is none left, sign with the reserve key, "Without GitHub", and plan new
bootloaders: there is no reserve any more.

## Release key stolen, or a release you did not make

1. Delete the two secrets and the environment. Change the password of the GitHub account and check who has access.
2. Take the stolen key out of the next firmware, raise the version, and merge both:

    ```bash
    python3 "04 - FC_H7_FW/release/keys.py" withdraw
    ```

3. Sign that firmware with the reserve key, "Without GitHub", and send it to every drone. From then on they refuse the stolen key over USB
   and Bluetooth.
4. The bootloader still accepts it, for whoever has the drone and a debugger. A new bootloader closes that too.
