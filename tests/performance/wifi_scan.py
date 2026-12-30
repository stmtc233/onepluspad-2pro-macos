# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Summarize radio scan completions from the preceding two hours on Erhai macOS."""
import csv
import math
import re
import statistics
import subprocess
import sys

# radioScanEnds timestamps the last ask. A batch has no per-ask latency.
pattern = re.compile(
    r"Sm8750WifiLiveScanV1 ask \d+ ended -> (-?\d+) .*? after (\d+) ms: "
    r".*?; (\d+) scan end\(s\) posted"
)
log = subprocess.check_output([
    "/usr/bin/log", "show", "--last", "2h", "--style", "compact",
    "--predicate", 'eventMessage CONTAINS "Sm8750WifiLiveScanV1 ask"',
], text=True)
writer = csv.writer(sys.stdout)
writer.writerow(["result", "last_ask_ms", "completions"])
samples = []
for line in log.splitlines():
    if "Sm8750WifiLiveScanV1 ask " not in line or " ended -> " not in line:
        continue
    match = pattern.search(line)
    if not match:
        raise ValueError("unexpected scan completion format")
    result, elapsed, count = map(int, match.groups())
    writer.writerow([result, elapsed, count])
    if result == 0 and count == 1:
        samples.append(elapsed)

if len(samples) < 5:
    sys.exit("fewer than five single successful scan records")
samples.sort()
print(f"single successful scans: n={len(samples)} median={statistics.median(samples)} "
      f"p95={samples[math.ceil(len(samples) * .95) - 1]} "
      f"range={samples[0]}..{samples[-1]} ms", file=sys.stderr)
