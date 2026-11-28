# Development, Pull Request & Release Workflow Guide

This repository uses a clean **GitFlow + Automated UAT Pre-release -> Production Release** workflow so `main` always contains the clean, production-ready firmware (`transmitter/transmitter.ino` & `receiver/receiver.ino`) while every feature PR, special variant, and version release is tracked automatically.

---

## 1. Branch Strategy

| Branch | Purpose |
| :--- | :--- |
| **`main`** | **Protected production branch.** Direct pushes & force-pushes are blocked for everyone; updates must arrive via Pull Request with passing CI checks (`Compile TX (Arduino Uno) & RX (Arduino Nano)`). |
| **`development`** | Active integration branch where all firmware feature/fix PRs are merged first. |
| **`feat/*`, `fix/*`, `docs/*`** | Short-lived branches created from `development` for individual changes. |
| **`variant/*`** | Optional hardware/firmware variants (such as `variant/morse-test` for the Morse Code Edition). |

> **Optional Reviewer Rule:** Currently `required_approving_review_count` is `0` so a solo maintainer (1–2 person team) can merge PRs after Arduino CI compiles successfully. When collaborating with a team, raise `required_approving_review_count` to `1` in **Settings -> Rules -> Rulesets**.

---

## 2. Adding New Features via Pull Request

1. Branch off `development`:
   ```bash
   git checkout development && git pull
   git checkout -b feat/new-telemetry-channel
   ```
2. Use **Conventional Commit PR titles** so the Release Notes generator categorizes your PR automatically:
   - `feat: ...` -> **Features**
   - `fix: ...` -> **Bug Fixes**
   - `perf: ...` / `refactor: ...` -> **Improvements & CI**
   - `docs: ...` -> **Documentation**
3. Open a Pull Request into **`development`**.
   - GitHub Actions (`Arduino Firmware CI`) automatically installs `arduino-cli`, `RF24`, `TM1637`, and `Servo`, and compiles both **Arduino Uno (TX)** and **Arduino Nano (RX)** to guarantee zero build regressions!
4. Merge the PR into **`development`**.

---

## 3. Releasing New Firmware (UAT Pre-release -> Production Release)

Whenever `development` has one or more merged PRs ready for hardware testing:

1. **Open a Release PR**: `development` -> `main` (titled e.g. `release: v7.1.0 - Release Summary`) and merge using a **merge commit**.
2. **Create a UAT Pre-release**:
   - Either push a tag ending in `-uat.1` (e.g. `git tag v7.1.0-uat.1 && git push origin v7.1.0-uat.1`), **OR**
   - Go to **Actions -> Release & Package Microcontroller Firmware -> Run workflow**, enter `v7.1.0-uat.1` and choose **`uat-prerelease`**.
   - GitHub Actions automatically:
     - Discovers **every PR** merged into `development` & `main` since the previous release and categorizes them in the Pre-release description with a UAT checklist.
     - Compiles `transmitter.ino` (`arduino:avr:uno`) and `receiver.ino` (`arduino:avr:nano`) into `.hex` binaries and bundles `Universal-RC-Firmware-<tag>.zip`.
     - Publishes the **Pre-release** under **Releases**.
3. **Promote to Production Release**:
   - After flashing & field-testing the UAT release, push tag `v7.1.0` (or run the workflow with `production-release`).
   - GitHub Actions attaches the compiled `.hex` binaries + firmware `.zip` and publishes the **Production Release** summarizing all PRs since the previous stable release!
