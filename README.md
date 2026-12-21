# BecomeBeni - Apple Vision Pro

Pilot a Beni robot first-person from Apple Vision Pro. You see through Beni's camera, look
around by turning your head, drive with both hands, and talk and listen through Beni.

> **Not affiliated with Mondo Robotics.** BecomeBeni is an independent hobby project. It is not
> made, endorsed or supported by Mondo Robotics. "Beni" is their trademark and is used here only
> to say what this software works with. BecomeBeni talks to Beni's **stock, unmodified firmware**
> over the same kind of owner connection the phone app uses; it does not flash or change the
> robot. **Use it at your own risk** (see [Safety](#safety) and the Apache-2.0 [licence](LICENSE)).

## Features

- **First-person view.** Beni's camera on a large panel in Vision Pro, up to 60 pictures a second.
- **Look.** Turn your head and Beni turns and tilts to follow, within safe tilt and lean limits.
- **Two-hand tank drive.** Pinch with both hands and push each hand forward or back, like tank
  tracks. A gentle curve gives fine control at low speed.
- **Fast.** An optional higher top speed for forward pushes. The first 70% of a push stays at
  normal speed and only the last 30% uses Beni's faster gear. Reverse is unchanged.
- **Voice.** Listen to Beni's microphone and talk through Beni's speaker (hold Talk, or open
  mic), with automatic gain for your voice and adjustable cleaning of Beni's motor noise.
- **Moves.** Horn, jump, flips in four directions and a dance, each only when Beni is standing,
  steady and still.
- **Recording.** Start and stop recording on Beni's own SD card.
- **Practice mode.** Drive a simulated Beni with the real controls before trying the robot.
- **Safety stops.** The wheels stop if the picture freezes, your hands are lost, the link drops or
  Beni tilts or leans too far. See [docs/SAFETY.md](docs/SAFETY.md).

## How it works

```
Vision Pro app  <->  Mac bridge (Python)  <->  Beni (stock firmware, owner session over Wi-Fi)
```

The visionOS app (`apple/`) shows the picture and sends your head and hand positions. The Mac
bridge (`bridge/`) holds Beni's owner session, turns your input into Beni's drive commands and
applies every safety check. The headset never talks to Beni directly. The app finds the Mac by
Bonjour on the local network, and the link is signed with a key that only your Mac and your app
share.

## What you need

- A Beni robot on its stock firmware.
- Apple Vision Pro on visionOS 2 or later, with Developer Mode on.
- A Mac with Bluetooth (for the one-time pairing), Xcode 16 or later with the visionOS SDK,
  [XcodeGen](https://github.com/yonaskolb/XcodeGen) (`brew install xcodegen`) and Python 3.11+.
- An Apple developer account to sign the app for your headset.
- A Wi-Fi network that the Mac, the headset and Beni can all reach. A home network or a phone
  hotspot shared by all three is usually easiest.

## Quick start

### 1. Set up the Mac bridge

```sh
cd bridge
python3 -m venv .venv
.venv/bin/pip install -e '.[paired,pairing,bonjour,preview,dev]'
.venv/bin/python -m benibridge.paired_runtime    # downloads the pinned MIT transport (see NOTICE)
.venv/bin/python -m benibridge.pan_key --create  # this Mac's private app key
```

### 2. Pair the Mac with Beni (once)

Close the Mondo app, keep only your Beni nearby and powered on, then run:

```sh
bridge/.venv/bin/python -m benibridge.owner_pair
```

Confirm on Beni when asked. This gives the Mac its own owner identity in `~/.config/beni-fpv/`.
Keep that folder private: never commit or share it.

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

Then give the installed app this Mac's key. The headset must be unlocked and paired with the Mac
in Xcode; find its id with `xcrun devicectl list devices`:

```sh
export BECOMEBENI_BUNDLE_ID=com.yourname.becomebeni
bridge/.venv/bin/python -m benibridge.fpv_install <device id>
```

### 4. Pilot

1. Stand Beni on a clear, level floor, away from stairs, people and pets.
2. Double-click **BecomeBeni.command** on the Mac and press Return. The Mac finds Beni on its
   hotspot or on your network by itself; type `BENI=<address>` at the prompt to set it by hand.
3. Open **BecomeBeni** on Vision Pro. It finds the Mac automatically.
4. Pinch with both hands to drive; let go to stop. Turn your head to look.

Type `PRACTICE` at the Mac prompt to try the controls on a simulated Beni first. `STAND` and
`SIT` stand Beni up or sit it down; `QUIT` closes. Each run writes a short report to
`bridge/.build/pitch-reports/`.

## Experimental: Beni direct (no Mac)

The app also has a **Beni direct (no Mac, look only)** window: the headset holds Beni's owner
session itself and shows Beni's camera and status without the Mac. It is **experimental and
read-only**: it never drives, stands, sits or moves Beni. `fpv_install` copies only the Mac's
three pairing keys to the app, which moves them into its Keychain and deletes the file.

Driving without the Mac is not built yet. With no Mac in between, nothing can stop the wheels if
the headset app is suspended (headset taken off, a crash), so it waits on the **SILENCE** test:
type `SILENCE` at the Mac prompt with Beni standing on a clear floor. The Mac goes completely quiet
mid-push and measures whether Beni stops by itself within 350 ms. Do not drive without the Mac
unless that test passes on your Beni.

## Safety

Read [docs/SAFETY.md](docs/SAFETY.md) before driving. In short:

- Always have someone watching Beni directly. In first-person view you cannot see your own
  surroundings well, and you cannot see what is beside or behind Beni.
- Drive only on a clear, level floor. Never use moves or Fast near stairs, edges, people, pets or
  anything fragile. Never try a flip on a table or stand.
- Beni can move quickly with Fast on. Start in practice mode, then at low speed.
- Letting go with both hands stops the wheels. If anything looks wrong, let go and close the Mac
  window.
- Software stops do not replace supervision. The software comes with no warranty and the authors
  accept no liability for damage or injury (see LICENSE, sections 7 and 8).

## Repository layout

| Path | What it is |
| --- | --- |
| `apple/BeniFPV` | The visionOS app (XcodeGen `project.yml`) |
| `apple/BeniCore` | Shared Swift logic with unit tests (`swift test`) |
| `bridge/benibridge` | The Mac bridge: Beni session, drive, voice, moves, safety |
| `bridge/voice/BeniClean.swift` | The noise cleaner the bridge compiles on first use |
| `bridge/tests` | Python tests (`cd bridge && .venv/bin/python -m pytest -q`) |
| `docs/PROTOCOL.md` | The headset to Mac wire format |

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).

## Licence

Apache License 2.0. See [LICENSE](LICENSE), and [NOTICE](NOTICE) for third-party credits:
[nebi](https://github.com/lukaville/nebi) (Apache-2.0) and
[Beni is Alive](https://github.com/JameZUK/Beni-is-Alive) (MIT), which made talking to a stock
Beni possible.
