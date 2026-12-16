# Topic latency optimization

Reduce application-observed Topic latency while retaining the wire format,
bounded queues, loop filtering and USB transaction ordering. Compare identical
64-byte String workloads on two XIAO ESP32-C6 boards using one Linux host clock,
localhost-only ROS discovery and Docker with networking disabled.

Evaluate the merged driver first, add temporary host timestamps at subscription,
serial writes and remote publication, then change one scheduling boundary at a
time. Compare 10 Hz latency and 50 Hz queue behavior. Remove instrumentation
before the final repeated evaluation. Retain raw events, image identities,
commands and firmware identities under the ignored `.runtime/topic-latency/`.

## Scheduling changes

The driver uses a Linux `poll` helper thread to observe serial readiness.
An rclcpp Waitable wakes the SingleThreadedExecutor, which performs all reads,
writes and bridge state changes. A persistent readiness flag preserves a
notification when another ROS callback is selected first. The observer sleeps
until the executor consumes the event, preventing repeated notifications for
the same unread bytes. It stops before closing or replacing the descriptor.

A Topic callback prepares and immediately attempts a nonblocking serial write.
Additional Spinel commands wait in the bounded queue until the preceding reply.
A partial write enables POLLOUT observation until the frame is complete.
The send queue warns at 205 of 256 queued commands, suppresses further warnings
until occupancy falls to 128, and rejects admission when full. Repeated drop/error logs are throttled to
one per five seconds per log site using a steady clock.

Timeout and reconnection checks retain a default 1 ms timer. ROS graph and RPC
maintenance retain a 10 ms cadence. The `maintenance_interval_us` ROS parameter
can change the timer at startup or while running. Only committed, valid positive
integer changes reset the timer. USB readiness does not depend on this timer.

The Spinel firmware profile uses a 1 kHz FreeRTOS tick for deadline resolution.
The intermediate firmware reduced its one-tick application delay from 10 ms
to 1 ms. The final firmware replaces that delay with event notifications, as
described below. Rebuild and flash
the Spinel firmware to obtain these changes. For an existing SDK configuration, explicitly set
`CONFIG_FREERTOS_HZ=1000` in that configuration or regenerate it from the
profile. Verify the generated `build/config/sdkconfig.h` before flashing.
The radio envelope and USB protocol are compatible
with the previous build.

For a site evaluation, run the [measurement tool](latency-measurement.md) with
`--topic-only`, a fixed payload size and rate, and repeat each configuration.
Check every run's direct baseline, missing/duplicate counts and cleanup results.

## CPU comparison

On an Intel Core Ultra 7 265 host, two driver processes forwarded 64-byte
Topics at 50 Hz.
CPU time was sampled over ten seconds of active forwarding. Percentages use
one logical CPU as 100%. The measurement client and server are excluded.

| Host scheduling | TX driver | RX driver | Combined | Bridge median |
| --- | ---: | ---: | ---: | ---: |
| All processing at 1 ms | 2.0% | 1.5% | 3.5% | 5.37 ms |
| All processing at 0.1 ms | 9.8% | 6.9% | 16.7% | 4.29 ms |
| USB at 0.1 ms, management at 10 ms | 6.0% | 6.0% | 12.0% | 4.77 ms |
| Event-driven I/O, 1 ms maintenance | 2.4% | 2.3% | 4.7% | 4.07 ms |

These are individual 1,000-sample runs with 1 ms firmware, without diagnostic
logging. All samples arrived once. CPU figures depend on the host and executor
load. These polling candidates motivated the event-driven implementation above.

## Hardware evaluation (2026-12-10)

Two USB-connected XIAO ESP32-C6 boards ran the same native Spinel firmware on
one Linux host. Jazzy used Fast DDS, localhost discovery and Docker
`--network none`. A separate Python Topic receiver recorded monotonic callback
timestamps. Each condition had three runs with 20 excluded warm-ups per run,
64-byte String messages and a five-second trailing observation window. The
baseline used the driver at `2567816` and the previously validated 100 Hz
firmware. The intermediate improved runs below used host event-driven I/O
and periodic 1 kHz firmware. The final firmware comparison is recorded separately.

| Workload | Version | Retained samples | Median | p95 | Maximum |
| --- | --- | ---: | ---: | ---: | ---: |
| 10 Hz | Baseline | 300 | 37.37 ms | 46.69 ms | 63.88 ms |
| 10 Hz | Improved | 300 | 4.59 ms | 12.10 ms | 24.37 ms |
| 50 Hz | Baseline | 900 | 1,924.22 ms | 3,405.29 ms | 3,650.68 ms |
| 50 Hz | Improved | 900 | 4.49 ms | 12.11 ms | 33.49 ms |

A final 1,000-sample confirmation at 50 Hz after adding the queue warning
measured 4.07 ms median, 11.79 ms p95 and 23.84 ms maximum, with 4.7% combined
driver CPU usage.

Every retained sample arrived exactly once. All direct-baseline quality gates
and device cleanup checks passed. At 10 Hz, subtracting the pooled direct ROS
median gives 37.09 ms baseline overhead and 4.37 ms improved overhead, an 88.2%
reduction. The 50 Hz baseline accumulated a queue, so its result includes
saturation delay. Improved 50 Hz overhead was 4.30 ms.

Temporary subscription/write/publication timestamps identified a median
16.59 ms between the sender subscription and its next serial write. Host-only
1 ms polling plus same-tick writing reduced a diagnostic 10 Hz run to
12.21 ms median. Increasing the firmware tick removed another scheduling
boundary. All temporary timestamps were removed before the table above.

These results describe small-payload, single-hop operation at this site.
USB, radio contention/retries, DDS and Linux scheduling remain in the measured
path. The p95 and maximum show the remaining variability. They do not establish
a deterministic worst-case latency or a maximum sustainable message rate.
Raw trials, commands, firmware hashes, image IDs, CPU samples and intermediate
candidates are retained under `.runtime/topic-latency/`.


Queue growth depends on both bytes per second and frames per second. USB
command/reply sequencing and radio framing/completion impose fixed work per
frame; contention and retries add variability. The host queue counts commands,
excluding the single active command. The native ESP32 reports USB send status
after radio completion, so slow radio transmission also backs up host commands.
The tested 50 Hz workload does not establish a general byte-rate limit.

## Capacity boundary

Keep the data size per Topic message fixed and increase publish frequency.
The default grid is 0, 64, 128, 256, 512, 768, 896, 1,024, 1,152, 1,280 and
1,400 data bytes per message.
The tool uses absolute publish deadlines and rejects offered-rate errors above
2% and ROS ingress/delivery mismatches. Historical results below used fixed
byte rates with varying message lengths; `--loads-kbytes-sec` retains that
method for reproduction. A queue snapshot is requested over ROS every 100 ms, without USB
traffic. The source's host queue excludes its active USB transaction.

For each fixed data size, bracket a stable frequency and a growing frequency, then
bisect to the requested frequency resolution. Fit the last 75% of each queue
time series. Growth requires at least one queued command per second and a
five-command net rise. Stop a strongly overloaded trial at 100 queued commands
and drain before the next trial. Marginal slopes are repeated with twice the
observation duration. These are finite-window operating thresholds.

Run in the same isolated device-mapped container as the latency tool:

```bash
python3 /src/bridge_driver/tools/measure_topic_capacity.py measure \
  --ports /dev/bridge-source /dev/bridge-destination \
  --macs "$SOURCE_MAC" "$DESTINATION_MAC" \
  --data-bytes 0 64 128 256 512 768 896 1024 1152 1280 1400 \
  --repetitions 5 --resolution-hz 2.5 \
  --output /evidence/capacity
```

Plot saved results on a host with Matplotlib installed. Multiple result files
can combine coarse and finer data-size levels:

```bash
python3 bridge_driver/tools/measure_topic_capacity.py plot \
  .runtime/site-capacity/capacity.json \
  --output .runtime/site-capacity/boundary.png
```

The PNG plots data size per message horizontally and frequency thresholds
vertically. Bars show the observed range of repeated bracket midpoints; the
line connects their medians. Individual searches and the outer stable/growing
search envelope are also shown. The CSV retains each raw bracket and repetition;
a `-summary.csv` file adds N, median, range and sample standard deviation.
Combine result files only when hardware, firmware and methods match.
Data sizes count String UTF-8 bytes, excluding serialization,
USB/radio framing, ACKs and retries. New trials also record serialized ROS sizes.
For historical fixed-byte-rate results, each endpoint is redrawn at
`data size = byte rate / endpoint frequency`; the size varies within a search
bracket, so these are not fixed-size searches. Raw queue histories and publisher/delivery
counts are retained in `trials.json`.

### Observed queue-growth boundary

With periodic 1 ms firmware, the same two-board setup was measured at five
fixed payload rates, then the
load spacing was halved from 8 to 4 kB/s. Additional frequencies were bisected
to 2.5 Hz brackets. Each trial ran for eight seconds, with marginal cases
repeated for sixteen seconds. All 84 trials conserved the offered byte rate
within the 2% quality gate and delivered every admitted test message after
draining. Payloads were ASCII String data with alternating integer lengths.

| Fixed payload | Stable endpoint | Growing endpoint |
| --- | ---: | ---: |
| 8 kB/s | 265 Hz | 270 Hz |
| 12 kB/s | 245 Hz | 247.5 Hz |
| 16 kB/s | 200 Hz | 205 Hz |
| 20 kB/s | 202.5 Hz | 205 Hz |
| 24 kB/s | 200 Hz | 205 Hz |
| 28 kB/s | 197.5 Hz | 200 Hz |
| 32 kB/s | 170 Hz | 175 Hz |
| 36 kB/s | 125 Hz | 127.5 Hz |
| 40 kB/s | 120 Hz | 125 Hz |

The brackets overlap around 16–24 kB/s, so the small differences there are
within the observed frequency resolution. These are finite-window thresholds
for this host, firmware, payload and radio environment. The graph connects the
measured brackets without fitting a capacity model.

## Event-driven firmware

The ESP application waits on task notifications from serial RX, serial TX space
and ESP-NOW callbacks instead of sleeping after every iteration. Each iteration
reads at most 4 KiB in 1,024-byte chunks and handles at most eight radio receives
before checking timers. Pending input triggers another iteration immediately.
Only the application task mutates protocol state; callbacks enqueue and wake it.
Native radio reception copies each frame into a reusable buffer and queues its
index. The application returns the buffer after processing the frame. The queue
holds up to 16 waiting frames with one extra buffer for a frame in processing.
The next advertisement, reliable-transfer retry, duplicate expiry, radio watchdog
or 500 ms LED heartbeat determines the wait deadline. Refresh the protocol clock
before accepting input so idle time cannot shorten a new request's lifetime.
USB reads remain independent of radio packet boundaries and preserve HDLC framing.
Validate timer deadlines and fragmented frames in unit tests, build native USB
and UART profiles, then compare real Topic latency and queue-growth boundaries.


### Event-driven firmware results

With the same host driver and workload, three runs at each rate produced the
following pooled results. Firmware used 1,024-byte USB reads and event-driven
serial/radio handling. All 1,200 retained bridge samples arrived once, direct
baseline quality checks passed and both devices were cleaned up after each run.

| Workload | Samples | Median | p95 | Maximum | Median overhead over direct ROS |
| --- | ---: | ---: | ---: | ---: | ---: |
| 10 Hz | 300 | 3.64 ms | 11.06 ms | 14.52 ms | 3.41 ms |
| 50 Hz | 900 | 3.62 ms | 10.92 ms | 21.91 ms | 3.43 ms |

At 10 Hz, median overhead fell from 4.37 ms with periodic 1 ms firmware to
3.41 ms with event-driven firmware (22.1% less), or 90.8% below the original
37.09 ms overhead. The 50 Hz bridge median fell from 4.49 ms to 3.62 ms.
The remaining tail includes USB, radio and host scheduling variability.

Separate basic checks delivered twenty maximum-length 1,470-byte radio frames
whose escaped USB representation exceeded 2 KiB, preserving the payloads.
Four advertisements had intervals of 1.000, 1.007 and 0.995 seconds. Service
and Action requests, responses, feedback, results and cancellation also passed.
Native USB firmware built for C3, S3 and C6; the ESP32 UART profile compiled,
but its event-driven behavior still needs a Core2 hardware run.


The event-driven firmware's five-load boundary evaluation completed 53 trials
with 90,869 delivered messages. Every trial passed the byte-rate, ROS ingress
and end-to-end count checks; both boards passed cleanup. Compared with the
periodic 1 ms firmware:

| Fixed payload | Periodic firmware bracket | Event-driven firmware bracket |
| --- | ---: | ---: |
| 8 kB/s | 265–270 Hz | 390–394.375 Hz |
| 16 kB/s | 200–205 Hz | 328.75–333.125 Hz |
| 24 kB/s | 200–205 Hz | 305–310 Hz |
| 32 kB/s | 170–175 Hz | 255–260 Hz |
| 40 kB/s | 120–125 Hz | 200–205 Hz |

This initial coarse load grid was monotonic without the previous plateau.
The repeated evaluation below uses a finer grid to measure variability. Frequency brackets are at most
5 Hz wide. These measurements use separate time windows and remain dependent
on the radio environment. They locate queue-growth onset rather than certify
an indefinitely lossless throughput limit.

The root `pytest` suite can repeat the basic two-board checks automatically;
see the [hardware test notice and discovery rules](../TEST.md#automatic-hardware-tests-and-consent).

## Historical repeated capacity measurements

The recorded evaluation halved the byte-rate grid to 4 kB/s (8 through
40 kB/s), used 2.5 Hz frequency brackets and repeated each boundary search
five times per load. Full runs can take tens of minutes; use `--repetitions 1` for a quick
check without a variability estimate. Alternate ascending and descending load
order between rounds. Each
search tests its endpoints again; a previous bracket is only an initial hint.
Drain the queue between trials and keep the existing byte-rate, ingress and
delivery checks. Keep eight-second windows and sixteen-second marginal repeats.
Checkpoint every completed search, including its raw-trial index range.

Plot individual bracket midpoints, their median and observed minimum/maximum.
Show the outer stable/growing search envelope separately: it also includes
finite search resolution. These are observations on one board pair, not a
confidence interval or a population-level reliability estimate. Export raw
brackets and a summary CSV with N, median, sample standard deviation and range.
Unbounded searches remain in the raw output and in the attempted-search count.


### Repeated evaluation (2026-12-11)

![Repeated Topic capacity thresholds with observed variation](measurements/topic-capacity-2026-12-11.png)

Download the [search brackets](measurements/topic-capacity-2026-12-11.csv),
[summary statistics](measurements/topic-capacity-2026-12-11-summary.csv) or
[results and setup metadata](measurements/topic-capacity-2026-12-11.json).
Regenerate the committed figure with Matplotlib installed:

```bash
python3 bridge_driver/tools/measure_topic_capacity.py plot \
  docs/measurements/topic-capacity-2026-12-11.json \
  --output .runtime/topic-capacity.png
```

Each search now fixes the data size per Topic message and varies frequency.
The eleven sizes cover 0–1,400 bytes with five searches each; the published
figure replaces the previous fixed-byte-rate experiment. ASCII data sizes
exclude the nine-byte CDR String overhead and transport framing.

The two XIAO C6 boards completed all 55 bounded searches and 413 trials, with
474,140 matching published/received messages. The frequency brackets are at
most 2.5 Hz wide. Trials last eight seconds; marginal growth is checked again
for sixteen seconds. ROS ingress, fixed-size accounting and cleanup passed.

| Data bytes per message | Median threshold | Observed midpoint range | Sample SD |
| --- | ---: | ---: | ---: |
| 0 | 385.6 Hz | 332.1–392.5 Hz | 25.3 Hz |
| 64 | 287.1 Hz | 285.8–293.3 Hz | 3.2 Hz |
| 128 | 234.0 Hz | 213.9–242.0 Hz | 13.0 Hz |
| 256 | 169.1 Hz | 164.0–175.3 Hz | 4.1 Hz |
| 512 | 109.6 Hz | 102.1–114.6 Hz | 5.1 Hz |
| 768 | 82.6 Hz | 77.6–86.4 Hz | 3.2 Hz |
| 896 | 74.7 Hz | 70.0–77.2 Hz | 2.8 Hz |
| 1024 | 65.3 Hz | 60.3–69.1 Hz | 3.4 Hz |
| 1152 | 59.3 Hz | 56.8–60.7 Hz | 1.7 Hz |
| 1280 | 58.0 Hz | 56.8–59.3 Hz | 1.0 Hz |
| 1400 | 51.5 Hz | 51.5–52.8 Hz | 0.7 Hz |

N=5 represents repeated searches on one board pair. The range and shaded search
envelope describe observed variation and finite search resolution, rather than
confidence intervals or guaranteed operating limits. Small-message results
show substantial variation; the curve does not imply a universal fixed ceiling.

These Topic measurements used the production 128-entry history firmware before
Task-WDT panic/reset was enabled. The Service capacity benchmark uses a separate
measurement firmware with a larger history; its profile is recorded separately.
