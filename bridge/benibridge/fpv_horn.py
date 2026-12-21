"""Beni's built-in trumpet on the current FPV owner session. Independent of the intercom."""


def request_horn(link) -> bool:
    """Submit one horn request. True means submitted, with no claim about audible playback."""
    if not getattr(link, "ready", False) or getattr(link, "closing", True):
        return False
    try:
        # The live link has already loaded and verified these modules via paired_runtime.load().
        from beni import media
        from beni.transport.core import AppCore

        core = link.core
        # Keep only the latest horn reply for diagnostics. Leave intercom replies alone.
        for seq, (topic, _) in tuple(core.responses_raw.items()):
            if topic == "device/cmd/speaker/play_rsp":
                core.responses_raw.pop(seq)
                core.responses.pop(seq, None)

        # Only this fixed command may use the owner transport. Session.request stays disabled.
        # nebi 0.2.0 domains/audio.py identifies speaker ID 0 as the standard trumpet.wav.
        seq = AppCore.request(core, "/cmd/speaker/play", media.speaker_play_data(0),
                              topic="app/cmd/speaker/play_cmd")
        core.pending.pop(seq, None)
        return True
    except Exception:
        # No retries. A sound effect failure must never interrupt the drive loop.
        return False
