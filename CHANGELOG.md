# Changelog

## 0.2.0 (2026-12-22)

- BecomeBeni now flies Beni from Vision Pro alone. The headset holds Beni's owner session and runs
  the control loop, safety checks, head look with body turns, two-hand drive, stand and sit.
- Voice (listen, hold to talk, open mic, Beni noise filter), horn, moves, SD recording, gears and
  Fast all run on the headset.
- Flight logs in Settings.
- The Mac is needed only to pair with Beni, build the app and copy the pairing across. The Mac
  bridge and its launcher are removed (they remain in the repository history, version 0.1.0).
- New: a check that runs the headset's link against a stand-in Beni on a Mac.
- Known limit: no independent stop if the headset vanishes mid-drive; the SILENCE test has not
  been run on a real Beni.

## 0.1.0 (2026-12-21)

- First public version: Vision Pro app with a Mac bridge.
