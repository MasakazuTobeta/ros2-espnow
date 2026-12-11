# Service capacity measurement

Plot data size per request or response (bytes) horizontally and call frequency
(Hz) vertically. Keep size fixed during each frequency search. Draw two curves:
variable request with empty response, and empty request with variable response.
Data size counts bytes in the variable ASCII field, not bytes/s. Record ROS
serialized sizes separately; empty means zero variable data, not a zero-byte frame.

Use `rcl_interfaces/srv/ListParameters` as a standard variable-length carrier:
request `prefixes` or response `result.names` contains one ASCII string. The
opposite direction has no strings. Benchmark nodes provide their own isolated
`payload` Service; no parameter API is invoked. Up to 1,400 variable bytes fit
in one 1,470-byte radio frame with this carrier in either direction. No
fragmentation or production interface change is added.

Issue calls asynchronously on absolute deadlines. Sample both drivers' USB
queues at 10 Hz during load generation. A trial exceeds capacity when either
queue reaches the measurement guard (20 commands by default, capped at half
capacity), grows by at
least 1 command/s with a five-command rise, or any call lacks a valid response
within its deadline. The first of these constraints determines the boundary.
Stop issuing calls at the guard or first response expiry, then finish observing
outstanding calls. Invalid responses and duplicate backend executions also fail. Queue slopes
between 0.5 and 2 commands/s are rechecked with a doubled observation window
when responses are complete; retain the original trace as superseded.
A response arriving after its deadline is missing for this finite-timeout test.

Drain both queues and leave a quiet period for radio retries and duplicate-cache
expiry before the next trial. Reject disconnected devices, unavailable proxies,
insufficient queue observations, changes in `disconnect_count`, and inaccurate
offered frequencies as measurement
failures. Retain raw trials and failure causes. Repeat searches in alternating
size and direction order; previous endpoints are hints and are always measured
again. Show midpoint medians and observed ranges separately from search resolution.
Triangles indicate boundaries outside the tested frequency range.

Run in Docker with localhost-only ROS and `--network none`, using verified ports,
MACs and a recorded firmware profile. The normal 128-entry cache admits 103
records; the maximum-capability evaluation below uses a temporary 2,048-entry
profile. Select and record the intended profile before measuring. USB, radio retries, duplicate admission,
DDS and the server all contribute to the measured boundary. A plateau near the
rough two-second cache budget of 51.5 incoming reliable frames/s is possible and
must not be described as a USB-only bandwidth limit.

## Run and plot

Build the driver test image as described in [latency measurement](latency-measurement.md).
Replace the example ports and MACs with two verified, idle devices. The tool
checks MACs and runs a direct ROS control with 1,000-byte data at the maximum
frequency before measuring the bridge. Defaults are eleven sizes from zero to
1,400 bytes, five searches per direction and size, six-second trial windows,
2.5 Hz brackets, a 2.5-second response deadline and 2.2-second quiet periods.
These finite trials do not establish an indefinitely lossless operating limit.

```bash
mkdir -p .runtime/service-capacity
docker run --rm --network none \
  --device /dev/ttyACM3:/dev/source --device /dev/ttyACM4:/dev/destination \
  -v "$PWD/.runtime/service-capacity:/results" \
  -v "$PWD/bridge_driver/tools:/tools:ro" udp-now-proxy:jazzy \
  bash -c 'source /tmp/ws/install/setup.bash && exec python3 /tools/measure_service_capacity.py measure "$@"' _ \
  --ports /dev/source /dev/destination \
  --macs 10:bd:a3:b0:7c:88 10:bd:a3:b0:71:88 \
  --data-bytes 0 64 128 256 512 768 896 1024 1152 1280 1400 \
  --output /results/run-1
python3 bridge_driver/tools/measure_service_capacity.py plot \
  .runtime/service-capacity/run-1/capacity.json \
  --output .runtime/service-capacity/boundary.png
```

Plotting requires Matplotlib; measurement does not. CSVs contain individual
searches and summaries. Inspect `complete`, `direct-control.json`, environment,
identities, driver logs and `cleanup.json` before accepting results. Raw trials
retain send timestamps, completion latencies, execution counts, serialized sizes
and both queue traces under `.runtime/`. Change `--data-bytes`, `--duration`,
`--timeout`, `--queue-guard`, `--resolution-hz` and `--repetitions` for the site.
The guard stops damaging overload early; it does not change the production USB
queue capacity. Rebuild the driver image to obtain the reconnect counter. If repeated curves
have unexplained jagged sections, halve the size spacing and frequency resolution.

The legacy `--loads-kbytes-sec` option reproduces fixed-byte-rate searches.
Plotting those results converts each endpoint to size = byte rate / frequency;
size varies inside those brackets. Do not combine them with fixed-size searches
as if their experimental conditions were identical.

Large-data overload probes with a 100-command guard produced transport reconnects.
Those interrupted runs are excluded from published capacity results. The cause
remains a separate recovery investigation; the earlier guard limits backlog
while preserving detection of queue growth and response loss.

## Hardware evaluation (2026-12-11)

![Service data-size capacity thresholds](measurements/service-capacity-2026-12-11.png)

Two XIAO ESP32-C6 boards and the Jazzy C++ driver completed all 110 boundary
searches: eleven fixed data sizes, both request/response directions and N=5.
Every frequency bracket is at most 2.5 Hz wide. Six-second trials use a
20-command overload guard and a 2.5-second response deadline; marginal queue
growth is checked again for twelve seconds. Docker uses localhost-only ROS
and `--network none`. Both direct controls delivered all responses at 600 Hz.

**Measurement firmware uses a 2,048-entry history (1,639 admitted); production
remains 128 entries (103 admitted).** Reproduce the temporary profile by applying
the [benchmark patch](measurements/service-capacity-benchmark.patch) to a disposable
source copy of the measured revision `bd6444f` under `.runtime/` and building the
native Spinel/XIAO C6 profiles. The patch targets that pre-routing source layout.
The patch extends STATS for measurement telemetry; restore normal firmware before
running standard hardware tests. Two-second retention, duplicate suppression
and radio ACK/retries are preserved. Observed history occupancy stayed below
its limit, with no count-limit rejections, allocation failures, device resets
or transport reconnects. Both boards were restored to the normal firmware.

| Data bytes | Request median Hz (observed range) | Response median Hz (observed range) |
| ---: | ---: | ---: |
| 0 | 158.0 (136.7–164.9) | 152.1 (99.2–157.1) |
| 64 | 138.1 (135.6–144.3) | 140.3 (136.8–144.1) |
| 128 | 125.7 (114.2–129.5) | 120.3 (118.3–133.0) |
| 256 | 108.2 (103.2–115.6) | 104.4 (101.9–105.7) |
| 512 | 81.6 (80.3–82.8) | 80.0 (78.6–82.4) |
| 768 | 68.4 (67.2–69.7) | 65.6 (64.3–66.8) |
| 896 | 62.6 (58.8–63.8) | 60.6 (59.3–63.1) |
| 1,024 | 57.6 (55.1–60.1) | 54.7 (53.4–58.4) |
| 1,152 | 53.6 (49.8–56.0) | 52.2 (50.9–53.4) |
| 1,280 | 48.6 (47.3–51.1) | 47.2 (45.9–49.7) |
| 1,400 | 46.1 (44.8–48.6) | 45.6 (43.1–46.8) |

The 728 raw probes include deliberately overloaded trials and
141 superseded short observations.
All 162,720 calls in the 285 final stable probes
received valid responses with matching backend execution counts. Overload
trials may lose responses; they establish the upper side of a boundary.

Ranges describe observed midpoint variation on one board pair. Shading includes
search resolution; neither is a confidence interval or a guaranteed indefinitely
lossless rate. These curves include USB, radio, retries and the configured
queue/response deadlines. They describe the measurement profile, rather than
the production cache's sustainable rate.

Download the [search brackets](measurements/service-capacity-2026-12-11.csv),
[summary CSV](measurements/service-capacity-2026-12-11-summary.csv) or
[results and setup metadata](measurements/service-capacity-2026-12-11.json).
Regenerate this figure without ROS:

```bash
python3 bridge_driver/tools/measure_service_capacity.py plot \
  docs/measurements/service-capacity-2026-12-11.json \
  --output .runtime/service-capacity.png
```

## Grid refinement

Keep data size fixed while searching frequency in both Topic and Service trials.
Use eleven sizes: 0, 64, 128, 256, 512, 768, 896, 1,024, 1,152, 1,280 and
1,400 bytes, with five fresh boundary searches per size and direction. Remeasure all Service and Topic sizes in one verified image; historical fixed-byte-rate searches are not fixed-size measurements.
Keep historical evidence under `.runtime/` and replace the published figures and
CSV/JSON files only after the new measurements pass validation.

For a maximum-capability evaluation, use a temporary firmware build with a
nonbinding history limit, retaining two-second expiry, the 80% admission policy,
duplicate suppression and reliable ACK/retries. A 2,048-entry nominal limit admits
1,639 records, exceeding 1,200 arrivals in two seconds at the 600 Hz test ceiling
plus a margin for queued calls. Verify peak occupancy, zero count-limit rejection,
allocation-failure counts and free heap after measurement. Label this separately
from the production 128-entry configuration and restore normal firmware afterward.

A diagnostic overload run identified a 2,358 ms interval from receiving a USB
send request to radio completion, exceeding the driver's 2,000 ms USB deadline.
USB framing errors and control-queue drops were zero for that failure. Host radio
requests now have a 500 ms queue deadline; expired unsent work and its queued
retries are rejected with BUSY. Control replies follow the current partial frame
before notifications. The driver skips expired unsent commands immediately.
These recovery paths have regression tests; a 20-probe overload check passed
without disconnects, resets, history-limit rejection or allocation failure.
