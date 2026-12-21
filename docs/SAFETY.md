# Safety

BecomeBeni moves a real robot that can drive quickly, jump and flip. Software stops reduce risk;
they do not remove it. **Always have a person watching Beni directly**, and drive only on a clear,
level floor away from stairs, edges, people, pets and fragile things. You use BecomeBeni at your
own risk, with no warranty (see [LICENSE](../LICENSE), sections 7 and 8).

## Before you drive

- Try the controls in practice mode first (`PRACTICE` at the Mac prompt).
- Charge Beni. The bridge will not drive below 26% charge, and moves are refused while charging.
- Close the Mondo phone app. Only one program should control Beni at a time; the Mac launcher
  refuses to start while another bridge program is running.
- Keep the headset's surroundings clear too: in first-person view you cannot see the room around
  you well.

## What stops the wheels

The Mac bridge, not the headset, decides what Beni does. It sends zero wheels when:

- you let go of the pinch, or your hands stop being tracked;
- Beni's picture stops reaching the Mac for 0.5 s, or a headset command is older than 0.25 s;
- the headset link drops (the run keeps Beni still until the headset rejoins);
- Beni is not standing, reports a body fault, a battery below 26% or faulty, or its own autonomous
  interaction is active;
- Beni tilts more than 25° forward or back, leans more than 8° sideways, or its wheels spin
  unexpectedly fast (these checks pause only for the planned motion of a jump or flip).

Speed rises gradually (at least 0.3 s from zero to full) and falls immediately. If the headset
stays away for 10 minutes, the Mac sits Beni down.

## Fast

Fast uses Beni's faster gear for the last 30% of a forward push only. The gear changes only while
the wheels are at zero, and the new gear starts with a short zero-wheel pause. Reverse never uses
Fast. On its first live run the bridge may raise Beni's own top-speed setting to the documented
maximum so the faster gear can take effect; set `SPEEDSET=OFF` at the Mac prompt to leave Beni's
setting unchanged. This setting stays on the robot and also applies in the phone app.

## Moves (jump, flips, dance, horn)

- Moves start only when Beni is standing and has been still for half a second, with no drive
  input, fresh tracking and a fresh picture, and not in Fast.
- After a move, driving resumes only when Beni has been within 4° of level for 1 s, and the next move waits
  at least 3 s.
- Never try a flip on a table, a stand or a soft or uneven surface. Leave plenty of space all
  around: flips can land off to the side.

## Settings the bridge never changes

BecomeBeni does not flash or modify Beni's firmware. It does not set Beni's posture bits or its
emergency-stop bit in the drive command, and it changes no robot setting other than the optional
top speed above.

## Without the Mac (experimental)

The Beni direct window is look-only and sends no drive, posture or move command. Driving without
the Mac needs Beni to stop by itself within 350 ms when its controller goes silent. The `SILENCE`
test at the Mac prompt measures this, mid-push on a standing Beni on a clear floor; until it passes
on your robot, drive only through the Mac.

## If something goes wrong

Let go with both hands. Then close the Mac window (or press Control-C in it); the bridge sends
zero wheels as it closes. If Beni keeps moving, pick it up or switch it off.
