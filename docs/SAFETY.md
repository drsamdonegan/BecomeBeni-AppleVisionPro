# Safety

BecomeBeni moves a real robot that can drive quickly, jump and flip. Software stops reduce risk;
they do not remove it. **Always have a person watching Beni directly**, and drive only on a clear,
level floor away from stairs, edges, people, pets and fragile things. You use BecomeBeni at your
own risk, with no warranty (see [LICENSE](../LICENSE), sections 7 and 8).

## What is different without a Mac

The headset is the only controller. Earlier versions ran the control loop on a Mac, which kept
watching Beni if the headset went away. Now there is nothing in between, so:

- **If the headset vanishes in the middle of a push** (flat battery, lost Wi-Fi, the app killed),
  **nothing else sends a stop.** What Beni's wheels do then has not been measured.
- The SILENCE test, which measures whether Beni stops by itself when its controller goes quiet
  (against a limit of 350 ms from loss of control to stopped wheels), was added in the Mac version
  but **has not been run on a real Beni**. The maintainer chose to fly the headset-only version
  without it. The 350 ms limit is therefore unproven for this mode.
- Leaving the FPV view, pressing **Stop** or sending the app to the background zeroes the wheels
  and levels Beni first, within the background time visionOS allows. That covers taking the
  headset off normally, not a crash or a dead battery.

**Release the pinch before taking the headset off.**

## Before you drive

- Charge Beni. The headset will not drive below 26% charge, and standing up needs 30%.
- Close the Mondo phone app: Beni takes one controller at a time.
- Keep your own surroundings clear: in first-person view you cannot see the room around you well.

## What stops the wheels

The wheels go to zero on the next 20 ms heartbeat when:

- either pinch ends, or a hand or head reading is older than 150 ms;
- no picture from Beni has been decoded for 0.5 s;
- a gap in Beni's packets lasts 60 ms.

A fault, a low battery, stale status, Beni not standing, a tilt of more than 25° forward or back
(40° in the sport gear) or a lean of more than 8° sideways stops driving and levels Beni. After a
pause, both hands must let go before a pinch can drive again. Speed changes are ramped; gear changes happen only with the
wheels at zero, and Beni brakes in the sport gear before leaving it, for up to 3 s.

## Top speed

**Top speed: Fast** uses Beni's sport gear for forward pushes only. Reverse never uses it. **This gear
is not yet confirmed on a real Beni:** its speed, stopping distance and stability have not been
measured. Mondo lists 24.9 km/h. Make the first drive in a large, clear, level space with people
well back, and start with small pushes. **Normal** stays in the slow gear, about 1 m/s.

[Mondo's protocol reference](https://github.com/Mondo-Robotics/Beni-SDK/blob/main/docs/protocol-reference.en.md#cmdrcjoystick-joystick-command)
puts the gear in bits 54–55 of the drive command and obstacle avoidance in bits 56–57. Another
library calls bits 54–55 a posture trigger. Fast is selected by default, so the app asks for the gear
as soon as driving starts, with Beni at rest, and drives in it only once Beni reports it. If Beni
does not, or sits down, Fast stays off.

The app reads Beni's own top-speed setting and changes it only if you press **Raise to 8** (8 m/s,
the maximum in Mondo's SDK guide), while Beni is at rest. That setting stays on the robot and also
applies in the Mondo app.

## Moves (jump, flips, dance, horn)

- Moves start only when Beni is standing and still, with fresh tracking and pictures, healthy body
  and power status, at least 26% charge and not charging.
- Opening **Moves** pauses driving and head steering. After a move, driving resumes only when Beni
  has been within 4° of level for 1 s, and the next move waits at least 3 s.
- **Stop** cannot recall a jump or flip already triggered.
- Never try a flip on a table, a stand or a soft or uneven surface. Leave plenty of space all
  around: flips can land off to the side.

## What the app never changes

BecomeBeni does not flash or modify Beni's firmware. It never sets the emergency-stop
bit in the drive command, and the only robot setting it changes is the top speed above, when you ask.

## If something goes wrong

Let go with both hands. Press **Stop**. If Beni keeps moving, pick it up or switch it off.
