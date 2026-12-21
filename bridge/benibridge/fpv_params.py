"""Beni's own top-speed setting, raised to the documented maximum for Fast.

At the start of a live run: query md_function.max_speed (param 1) and max_yaw_rate (param 2, read
only) with the documented /cmd/parameter/query (nebi 0.2.0 domains/system.py, mode_type 1). If
max_speed is below CEILING, set it to CEILING once with /cmd/parameter/update while Beni is at
rest with the wheels at zero, then read it back. Only max_speed is ever set. Neither nebi nor Mondo
documents a range: CEILING is nebi's catalog value for max_speed (2.0 m/s), the only documented
number, never exceeded. A failed query, refusal or timeout changes nothing more and is logged.
Never in PRACTICE; SPEEDSET=OFF skips the set. Never raises into the FPV loop."""
from __future__ import annotations

PARAMS = {"max_speed": 1, "max_yaw_rate": 2}
CEILING = 2.0                  # m/s: nebi catalog md_function.max_speed, the only documented value
MODE = 1
TIMEOUT = 2.
QUERY, UPDATE = "/cmd/parameter/query", "/cmd/parameter/update"


class TopSpeed:
    def __init__(self, link, allow_set=True, clock=None):
        self.link, self.allow_set = link, allow_set
        self.log = []                 # [time, what, details]
        self.values = {}              # name -> m/s or deg/s as read
        self.codes = {}               # name -> ret_code of the last query
        self.pending = {}             # seq -> (kind, name, sent)
        self.stage = "query"          # query -> decide -> set -> verify -> done | off
        self.before = self.after = None
        self.set_code = None
        self.why = None
        self.cap = None               # max_speed in force (after any set)

    def note(self, now, what, **kw):
        if len(self.log) < 50:
            self.log.append([round(now, 3), what, kw])

    def _send(self, kind, name, now, value=None):
        from beni.transport.core import AppCore
        from nebi.catalog.registry import CATALOG
        msg = CATALOG.get_proto_class(f"{kind}_req")()
        msg.data.mode_type = MODE
        msg.data.param_id = PARAMS[name]
        if value is not None:
            msg.data.param_value = float(value)
        seq = AppCore.request(self.link.core, kind, msg.data.SerializeToString())
        self.pending[seq] = (kind, name, now)

    def _replies(self, now):
        from nebi.catalog.registry import CATALOG
        core = self.link.core
        got = []
        for seq, (kind, name, sent) in tuple(self.pending.items()):
            raw = core.responses_raw.pop(seq, None)
            if raw is None:
                if now - sent > TIMEOUT:
                    self.pending.pop(seq)
                    got.append((kind, name, None, None))
                continue
            self.pending.pop(seq)
            core.responses.pop(seq, None)
            core.pending.pop(seq, None)
            data = CATALOG.get_proto_class(f"{kind}_rsp").FromString(raw[1]).data
            value = round(float(data.param_value), 4) if kind == QUERY and data.HasField("param_value") else None
            got.append((kind, name, int(data.ret_code) if data.HasField("ret_code") else None, value))
        return got

    def step(self, now, at_rest, practice=False):
        if self.stage in ("done", "off"):
            return
        if practice:
            self.stage, self.why = "off", "practice"
            return
        if not getattr(self.link, "ready", False) or getattr(self.link, "closing", False):
            return
        try:
            self._step(now, at_rest)
        except Exception as exc:
            self.stage, self.why = "off", f"error: {type(exc).__name__}"
            self.note(now, "top speed setting: error, nothing more sent", error=type(exc).__name__)

    def _step(self, now, at_rest):
        for kind, name, code, value in self._replies(now):
            if kind == QUERY:
                self.codes[name] = code
                if code == 0 and value is not None:
                    self.values[name] = value
                self.note(now, f"read {name}", ret_code=code, value=value)
            else:
                self.set_code = code
                self.note(now, "set max_speed", ret_code=code, value=CEILING)
        if self.pending:
            return
        if self.stage == "query":
            for name in PARAMS:
                self._send(QUERY, name, now)
            self.stage = "decide"
        elif self.stage == "decide":
            self.before = self.values.get("max_speed")
            self.cap = self.before
            if self.before is None:
                self.stage, self.why = "done", "max_speed unreadable: nothing set"
            elif self.before >= CEILING:
                self.stage, self.why = "done", f"already {self.before:g} m/s: nothing set"
            elif not self.allow_set:
                self.stage, self.why = "done", "SPEEDSET=OFF: nothing set"
            else:
                self.stage = "set"
        elif self.stage == "set" and at_rest:
            self._send(UPDATE, "max_speed", now, CEILING)
            self.stage = "verify"
        elif self.stage == "verify":
            if self.set_code != 0:
                self.stage, self.why = "done", f"set refused or unanswered (ret_code {self.set_code})"
                return
            self.values.pop("max_speed", None)
            self._send(QUERY, "max_speed", now)
            self.stage = "readback"
        elif self.stage == "readback":
            self.after = self.values.get("max_speed")
            self.cap = self.after if self.after is not None else self.cap
            self.stage, self.why = "done", f"max_speed {self.before:g} -> {self.after} m/s"

    def summary(self):
        return dict(values=self.values, query_codes=self.codes, before=self.before,
                    set_to=CEILING if self.set_code is not None else None, set_code=self.set_code,
                    after=self.after, cap=self.cap, outcome=self.why or self.stage,
                    ceiling=CEILING, ceiling_source="nebi 0.2.0 catalog md_function.max_speed",
                    range_documented=False, log=self.log)
