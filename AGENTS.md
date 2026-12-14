# AGENTS.md

This repo controls firmware for deployed Relod devices. Treat it as hardware-adjacent production code.

## First Read

1. `README.md`
2. `docs/measurement-payload.md`
3. `docs/ota-safety.md`
4. `platformio.ini`
5. `relod_sparkfun_v8_0/src/main.cpp`

## Operating Rules

- Work on a feature branch and open a PR. Do not push directly to `main`.
- Keep payload changes additive and optional. Existing deployed devices must keep working.
- Do not require auth, change provisioning, or alter sleep cadence unless a device rollout plan exists.
- Do not make OTA behavior more permissive. OTA must only apply newer/allowed firmware and must verify the downloaded binary.
- Keep generated build output out of source control.
- Prefer small, named helper functions over growing `loop()` with inline workflow code.
- Document every new payload field with units, producer semantics, and whether older devices omit it.
- Assume the server may ignore unknown fields. Firmware must not depend on immediate backend adoption.

## Commands

```sh
scripts/check
platformio run -d relod_sparkfun_v8_0 -e sparkfun_c6
platformio run -d relod_sparkfun_v8_0 -e sparkfun_c6 --target upload
platformio device monitor -d relod_sparkfun_v8_0 -b 115200
```

If `platformio` is not installed, install PlatformIO Core before attempting firmware validation.

## Agent Workflow

1. Check `git status -sb` before editing.
2. Read the linked GitHub issue and this repo guidance.
3. Inspect the actual firmware and vendored library APIs before choosing function names.
4. Make the smallest hardware-safe source change that satisfies the issue.
5. Update docs and validation rails in the same PR when behavior or contracts change.
6. Run `scripts/check`; if hardware validation is unavailable, say that explicitly in the PR.
7. Open a PR with issue links, validation evidence, and hardware rollout caveats.

## Current Known Constraints

- Production SparkFun source is `relod_sparkfun_v8_0/src/main.cpp`, built with `platformio run -d relod_sparkfun_v8_0 -e sparkfun_c6`.
- `relod_sparkfun_v8_0/VERSION` is its version source; `docs/ota-release-runbook.md` governs releases.
- SparkFun ESP32-C6 Thing Plus is the only supported board. Legacy XIAO and experiment sketches are on the `archive/legacy-sketches` branch, not on `main`.
- The measurement endpoint is `https://relod.fly.dev/measurement`.
- The firmware metadata endpoint is `https://relod.fly.dev/latest_firmware`.
- New SparkFun OTA validates CA/hostname, board/profile, newer version, size and SHA-256. Hardware validation remains mandatory before rollout.
