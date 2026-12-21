"""Log the return codes of Beni's replies to the horn, SD recording and parameter commands.
Log only: chained onto the link's on_plain hook, never consumes a reply, never raises."""
from __future__ import annotations

import time

TOPICS = ("device/cmd/speaker/play_rsp", "device/cmd/camera/record_rsp",
          "device/cmd/parameter/query_rsp", "device/cmd/parameter/update_rsp")
# Mondo protocol reference, speaker/play_rsp: 0 accepted, 1 invalid sound, 2 submission failed,
# 3 duplicate suppressed, 4 invalid format ("acceptance does not mean playback completed")
SPEAKER = {0: "accepted", 1: "invalid sound id", 2: "submission failed", 3: "duplicate suppressed",
           4: "invalid format"}


class Replies:
    def __init__(self, link, clock=time.monotonic):
        self.link, self.clock = link, clock
        self.log = []                 # [Mac time, topic tail, {field: value}]
        self.types = {}
        before = link.core.on_plain

        def observe(topic, raw):
            if before is not None:
                before(topic, raw)
            if topic in TOPICS:
                self._add(topic, raw)

        link.core.on_plain = observe

    def _add(self, topic, raw):
        try:
            kind = self.types.get(topic)
            if kind is None:
                from nebi.catalog.registry import CATALOG
                kind = self.types[topic] = CATALOG.get_proto_class(topic.removeprefix("device"))
            data = kind.FromString(raw).data
            fields = {f.name: (round(v, 4) if isinstance(v, float) else v)
                      for f, v in data.ListFields() if not isinstance(v, bytes)}
            if topic.endswith("speaker/play_rsp") and "ret_code" in fields:
                fields["meaning"] = SPEAKER.get(fields["ret_code"], "unknown")
        except Exception as exc:
            fields = {"unreadable": type(exc).__name__}
        if len(self.log) < 500:
            self.log.append([round(self.clock(), 3), topic.removeprefix("device/cmd/"), fields])
