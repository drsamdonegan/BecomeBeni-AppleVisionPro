# Changelog

## 0.3.0 (unreleased)

- **Top speed: Fast** now asks for Beni's sport gear in the bits Mondo documents for it (54–55).
  Earlier versions sent it in the obstacle avoidance bits (56–57), and Beni stayed at about 1 m/s.
- The app drives in the sport gear only after Beni reports it, and turns Fast off if it does not.
- In Fast, speed builds slowly and is full by 80% of the reach. Turning is gentler at speed.
- **Gear** (Soft, Standard) is now **Avoid obstacles** (Off, On), as Mondo documents those bits.
- Beni's own speed limit is no longer changed automatically. **Raise to 8** sets it when you ask.
- **Not yet confirmed on a real Beni.** Mondo lists 24.9 km/h: make the first drive in a large,
  clear space with small pushes.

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
