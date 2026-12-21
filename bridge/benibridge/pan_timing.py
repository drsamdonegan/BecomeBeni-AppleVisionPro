"""Timing of authenticated headset poses. Never retain pose values or keys."""
import statistics


def freshness(rows, now, limit):
    """Time while a received angle was too old, independent of actuator state."""
    # Each pose becomes available on receipt, but ages from challenge issue.
    # A reply already past the limit cannot interrupt an existing stale span.
    gaps = []
    longest = 0.
    since = rows[0][1]
    for (issued, received), end in zip(rows, [r[1] for r in rows[1:]]+[now]):
        stale = max(received, issued+limit)
        if end <= stale:
            continue
        longest = max(longest, stale-since)
        if gaps and gaps[-1][1] == stale:
            gaps[-1][1] = end
        else:
            gaps.append([stale, end])
        since = end
    return dict(gaps=len(gaps), stale_ms=round(1000*sum(b-a for a, b in gaps), 1),
                longest_fresh_ms=round(1000*max(longest, now-since), 1))


class PoseTiming:
    def __init__(self):
        self.asks = []
        self.replies = []
        self.expired = self.superseded = 0

    def report(self, now, limit, exclude_extra=False):
        # A reply is dated at challenge issue. A fast RTT alone does not
        # describe how old the previous pose was when its successor arrived.
        rows = [(t, received) for t, received, extra in self.replies
                if not (extra and exclude_extra)]
        asks = [t for t, extra in self.asks if not (extra and exclude_extra)]
        result = dict(requests_after_begin=len(asks), accepted_angles=len(rows),
                      max_request_gap_ms=round(1000*max(
                          (b-a for a,b in zip(asks, asks[1:]+[now])), default=0), 1))
        if not rows:
            return result
        ages = [b[1]-a[0] for a,b in zip(rows, rows[1:])] + [now-rows[-1][0]]
        rtt = [b-a for a,b in rows]
        result.update(max_angle_age_ms=round(1000*max(ages), 1),
                      final_angle_age_ms=round(1000*ages[-1], 1),
                      over_limit_intervals=sum(age > limit for age in ages),
                      freshness_75_ms=freshness(rows, now, .075),
                      freshness_110_ms=freshness(rows, now, .110),
                      median_rtt_ms=round(1000*statistics.median(rtt), 1),
                      max_rtt_ms=round(1000*max(rtt), 1))
        if not exclude_extra:
            result.update(extra_requests=sum(extra for _,extra in self.asks),
                          extra_replies=sum(extra for _,_,extra in self.replies),
                          expired_or_unknown=self.expired, superseded=self.superseded)
        return result
