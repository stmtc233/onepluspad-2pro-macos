# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Measure requested level changes and sampled residency on Erhai macOS."""
import csv
import plistlib
import struct
import subprocess
import sys
import time


def snapshot():
    raw = subprocess.check_output(["ioreg", "-a", "-r", "-c", "Sm8750Thermal", "-d1"])
    service, = plistlib.loads(raw)
    return time.monotonic(), service


writer = csv.writer(sys.stdout)
writer.writerow(["window", "seconds", "cluster", "start_c", "end_c", "limit_us",
                 "changes", "changes_per_s", "csw_updates", "min_pct", "levels_khz", "residency_ms"])
start, before = snapshot()
for window in range(1, 6):
    time.sleep(10)
    end, after = snapshot()
    for cluster in ("cpu0-", "cpu1-"):
        def field(key):
            return before[cluster + key], after[cluster + key]

        levels, current = field("levels-khz")
        limit, new_limit = field("rate-limit-us")
        if levels != current or new_limit != limit:
            raise ValueError("frequency table or rate limit changed")
        initial, final = field("temp-deci-c")
        first, last = field("level-changes")
        csw, next_csw = field("csw-updates")
        old, new = field("residency-ms")
        delta = [b - a for a, b in zip(old, new, strict=True)]
        frequencies = struct.unpack(f"<{len(delta)}I", levels)
        if next_csw < csw or last < first or min(delta) < 0 or not sum(delta):
            raise ValueError("counter reset or missing residency samples")
        lowest = frequencies.index(min(frequencies))
        writer.writerow([window, round(end - start, 6), cluster[:-1], initial / 10, final / 10,
                         limit, last - first, round((last - first) / (end - start), 2), next_csw - csw,
                         round(100 * delta[lowest] / sum(delta), 2),
                         " ".join(map(str, frequencies)), " ".join(map(str, delta))])
    start, before = end, after
