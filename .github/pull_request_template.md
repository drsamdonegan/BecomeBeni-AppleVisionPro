## What this changes

<!-- A short description, and the issue it fixes if there is one. -->

## Checks

- [ ] `swift test --package-path apple/BeniCore`
- [ ] `sh integration/beni-link-loopback.sh /tmp/beni-link` (stand-in Beni)
- [ ] `cd bridge && .venv/bin/python -m pytest -q` (if the Mac helpers changed)
- [ ] Builds for the visionOS simulator

## Tried on a real Beni?

- [ ] Yes, supervised (say what you tried, BecomeBeni build, visionOS version and Beni firmware)
- [ ] No

## Safety impact

<!-- Does this change driving, moves, speed, the stops, or what happens when the headset or link goes away? If yes, explain how you checked it. "None" is fine for docs or UI text. -->

- [ ] No pairing keys, device ids, Wi-Fi details, team id or personal logs are included
