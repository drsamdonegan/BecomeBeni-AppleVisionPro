# BecomeBeni - Apple Vision Pro

**Pilot a Beni robot first-person from Apple Vision Pro, with no other computer in the loop.** You
see through Beni's camera, look around by turning your head, drive with both hands, and talk and
listen through Beni.

<!-- Demo video goes here: a 20-40 s clip of the headset view while driving. -->

> **Not affiliated with Mondo Robotics.** BecomeBeni is an independent hobby project. It is not
> made, endorsed or supported by Mondo Robotics. "Beni" is their trademark and is used here only
> to say what this software works with. BecomeBeni talks to Beni's **stock, unmodified firmware**;
> it does not flash or change the robot. **Use it at your own risk** (see [Safety](#safety) and the
> Apache-2.0 [licence](LICENSE)).

## Features

Everything below except the sport gear in **Top speed: Fast** has been flown on a real Beni by the
maintainer (one robot and one headset, 22 December 2026).

- **First-person view.** Beni's camera on a large panel in Vision Pro.
- **Look.** Turn your head and Beni tilts and turns its body to follow.
- **Two-hand tank drive.** Pinch with both hands and push each hand forward or back, like tank
  tracks. Let go to stop.
- **Top speed.** **Normal** stays in Beni's slow gear, about 1 m/s. **Fast** asks Beni for its sport
  gear for forward pushes: speed builds slowly and is full by 80% of the reach set in **Settings**.
  Fast switches itself off if Beni does not report that gear. Reverse is unchanged. **The sport
  gear is not yet confirmed on a real Beni.** Mondo lists a top speed of 24.9 km/h, so see
  [First drive in Fast](#first-drive-in-fast).
- **Raise to 8.** Shown when Beni reports its own speed limit and it is below 8 m/s. Beni keeps the
  new limit, in every app.
- **Avoid obstacles** (Off, On) sends the setting Mondo documents for Beni's own avoidance. Before
  0.3.0 this control was labelled **Gear**. Do not rely on it to stop Beni.
- **Voice.** **Listen** plays Beni's microphone in the headset. **Hold to talk** and **Open mic**
  play your voice through Beni's speaker. **Beni noise** filters Beni's motor and fan sound.
- **Moves.** Horn, jump, flips in four directions and a dance, each only when Beni is standing and
  still.
- **Recording.** Record to Beni's own SD card.
- **Stand and sit** from the headset.
- **Flight logs.** **Settings** keeps logs of recent flights, which you can share.

## How it works

```
Vision Pro (BecomeBeni app)  <->  Beni (stock firmware, owner session over Wi-Fi)
```

The headset holds Beni's owner session itself and runs the control loop, including every safety
check. A Mac is needed only once: to pair with Beni over Bluetooth, build the app, and copy the
pairing into it.

## What you need

- A Beni robot on its stock firmware.
- Apple Vision Pro with Developer Mode on.
- A Mac with Bluetooth, Xcode 16 or later with the visionOS SDK,
  [XcodeGen](https://github.com/yonaskolb/XcodeGen) (`brew install xcodegen`) and Python 3.11+.
- An Apple developer account to sign the app for your headset.

## Install (once, on the Mac)

### 1. Set up the Mac helpers

```sh
cd bridge
python3 -m venv .venv
.venv/bin/pip install -e '.[dev]'
```

### 2. Pair the Mac with Beni

Close the Mondo app, keep only your Beni nearby and powered on, then run:

```sh
bridge/.venv/bin/python -m benibridge.owner_pair
```

Confirm on Beni when asked. The pairing is saved in `~/.config/beni-fpv/pair.json`. Keep that
folder private: never commit, paste or share it.

### 3. Build and install the app

```sh
cd apple/BeniFPV
xcodegen generate
open BeniFPV.xcodeproj
```

In Xcode, set the **BeniFPV** target's `BUNDLE_PREFIX` build setting (for example `com.yourname`)
and your **Team**, pick your Vision Pro and press Run. Or from the command line:

```sh
xcodebuild -project BeniFPV.xcodeproj -scheme BeniFPV -destination 'generic/platform=visionOS' \
  -allowProvisioningUpdates BUNDLE_PREFIX=com.yourname DEVELOPMENT_TEAM=YOURTEAMID build
```

### 4. Copy the pairing to the headset

With the headset unlocked and paired with the Mac in Xcode (find its id with
`xcrun devicectl list devices`):

```sh
export BECOMEBENI_BUNDLE_ID=com.yourname.becomebeni
bridge/.venv/bin/python -m benibridge.fpv_install <device id>
```

This copies only the three pairing values into the app's container. The app moves them into its
Keychain and deletes the file the first time it opens.

## First flight

1. Stand Beni on a clear, level floor, away from stairs, edges, people and pets, with someone
   watching it directly.
2. Close the Mondo app on your phone: Beni accepts one controller at a time.
3. On Vision Pro, join **Beni's Wi-Fi** (or the network Beni is on, and set Beni's address in
   **Settings**).
4. Open **BecomeBeni** and choose **Start FPV**.
5. Choose **Stand** if Beni is sitting, then **Begin**.
6. Pinch with both hands to drive and let go to stop. Turn your head to look.
7. **Stop** ends the flight and levels Beni. **Sit** sits Beni down.

### First drive in Fast

**Top speed: Fast** is selected by default, and the app asks Beni for the sport gear, at rest, as soon
as driving starts. **Normal**, in the driving controls, keeps to the slow gear.

The sport gear has only been checked against a stand-in Beni on a Mac. Its real speed, stopping
distance and stability have not been measured, and Mondo lists 24.9 km/h. Make the first drive in a
large, clear, level space with people well back and someone watching Beni. Start with small pushes
and work up.

## Known limits

- **No independent stop if the headset vanishes mid-drive.** If the battery dies, Wi-Fi drops or
  the app is killed while you are pushing, nothing else sends a stop. What Beni does then has not
  been measured. Let go of the pinch before taking the headset off. See [docs/SAFETY.md](docs/SAFETY.md).
- Installing needs a Mac, Xcode and an Apple developer account. There is no TestFlight or App
  Store build, and pairing cannot yet be done from the app itself.
- Tested on one Beni and one Vision Pro.
- The sport gear used by Fast is not yet confirmed on a real Beni. Its speed, stopping distance and
  stability have not been measured.

## Safety

Read [docs/SAFETY.md](docs/SAFETY.md) before driving. In short:

- Always have someone watching Beni directly. In first-person view you cannot see your own
  surroundings, or what is beside or behind Beni.
- Drive only on a clear, level floor. Never use moves or Fast near stairs, edges, people, pets or
  anything fragile. Never try a flip on a table or stand.
- Letting go with both hands stops the wheels. Release before taking the headset off.
- Software stops do not replace supervision. The software comes with no warranty and the authors
  accept no liability for damage or injury (see LICENSE, sections 7 and 8).

## For developers

| Path | What it is |
| --- | --- |
| `apple/BeniFPV` | The visionOS app (XcodeGen `project.yml`) |
| `apple/BeniCore` | Beni link, control loop and shared logic, with unit tests |
| `integration/` | Runs the headset's link code against a stand-in Beni on a Mac, no robot needed |
| `bridge/` | Mac helpers: Bluetooth pairing and copying it to the app |

```sh
swift test --package-path apple/BeniCore
sh integration/beni-link-loopback.sh /tmp/beni-link
cd bridge && .venv/bin/python -m pytest -q
```

The recorded test vectors in `apple/BeniCore/Tests` were generated from the earlier Mac bridge,
which is in this repository's history (the first commits).

See [CONTRIBUTING.md](CONTRIBUTING.md) and [CHANGELOG.md](CHANGELOG.md).

## Licence

Apache License 2.0. See [LICENSE](LICENSE), and [NOTICE](NOTICE) for third-party credits:
[nebi](https://github.com/lukaville/nebi) (Apache-2.0) and
[Beni is Alive](https://github.com/JameZUK/Beni-is-Alive) (MIT), which made talking to a stock
Beni possible.
