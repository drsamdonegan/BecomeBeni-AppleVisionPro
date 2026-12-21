"""Minimal H.265 Annex-B helpers: split a byte stream into NAL units and access units."""
from __future__ import annotations

from typing import Iterable, Iterator

NAL_VPS, NAL_SPS, NAL_PPS, NAL_AUD, NAL_PREFIX_SEI = 32, 33, 34, 35, 39
PARAMETER_SET_TYPES = {NAL_VPS, NAL_SPS, NAL_PPS}


def nal_type(nal: bytes) -> int:
    return (nal[0] >> 1) & 0x3F


def is_vcl(t: int) -> bool:
    return t < 32


def is_irap(t: int) -> bool:
    return 16 <= t <= 23


def split_nals(data: bytes) -> list[bytes]:
    """Return NAL units without start codes."""
    nals: list[bytes] = []
    i = data.find(b"\x00\x00\x01")
    while i != -1:
        start = i + 3
        j = data.find(b"\x00\x00\x01", start)
        end = len(data) if j == -1 else j
        nal = data[start:end]
        # A 4-byte start code leaves one zero at the end of the previous NAL;
        # trailing zero bytes are never part of a NAL.
        nal = nal.rstrip(b"\x00") if j != -1 else nal
        if nal:
            nals.append(nal)
        i = j
    return nals


def _starts_new_au(nal: bytes, seen_vcl: bool) -> bool:
    if not seen_vcl:
        return False
    t = nal_type(nal)
    if t in (NAL_VPS, NAL_SPS, NAL_PPS, NAL_AUD, NAL_PREFIX_SEI):
        return True
    # first_slice_segment_in_pic_flag is the first bit after the 2-byte NAL header.
    return is_vcl(t) and len(nal) > 2 and bool(nal[2] & 0x80)


def access_units(nals: Iterable[bytes]) -> Iterator[tuple[bytes, bool]]:
    """Group NAL units into access units. Yields (annex_b_bytes, is_keyframe)."""
    current: list[bytes] = []
    seen_vcl = False
    key = False
    headers: set[int] = set()
    for nal in nals:
        if _starts_new_au(nal, seen_vcl):
            yield b"".join(b"\x00\x00\x00\x01" + n for n in current), key and headers == PARAMETER_SET_TYPES
            current, seen_vcl, key = [], False, False
            headers.clear()
        current.append(nal)
        t = nal_type(nal)
        if t in PARAMETER_SET_TYPES:
            headers.add(t)
        if is_vcl(t):
            seen_vcl = True
            key = key or is_irap(t)
    if current and seen_vcl:
        yield b"".join(b"\x00\x00\x00\x01" + n for n in current), key and headers == PARAMETER_SET_TYPES


def is_keyframe(access_unit: bytes) -> bool:
    """The wire keyframe flag promises that a fresh decoder can restart on this unit."""
    types = {nal_type(n) for n in split_nals(access_unit)}
    return PARAMETER_SET_TYPES <= types and any(is_irap(t) for t in types)


class StreamHeaders:
    def __init__(self) -> None:
        self._parameter_sets: dict[int, bytes] = {}

    def clear(self) -> None:
        self._parameter_sets.clear()

    def receive(self, data: bytes) -> tuple[bytes, bool]:
        # Parameter sets can arrive separately from the random-access picture.
        # Preserve dependencies only inside this continuous stream and parameter-set generation.
        types = set()
        for nal in split_nals(data):
            kind = nal_type(nal)
            types.add(kind)
            if kind in (NAL_VPS, NAL_SPS, NAL_PPS):
                if kind in self._parameter_sets and self._parameter_sets[kind] != nal:
                    self._parameter_sets = {t: v for t, v in self._parameter_sets.items() if t < kind}
                self._parameter_sets[kind] = nal
        if not any(is_vcl(t) for t in types):
            return b"", False
        if not any(is_irap(t) for t in types) or len(self._parameter_sets) != 3:
            return data, False
        if not self._parameter_sets.keys() <= types:
            # Emit one ordered configuration before the first VCL NAL.
            payload = [n for n in split_nals(data) if nal_type(n) not in self._parameter_sets]
            nals = [self._parameter_sets[t] for t in sorted(self._parameter_sets)] + payload
            data = b"".join(b"\x00\x00\x00\x01" + n for n in nals)
        return data, True
