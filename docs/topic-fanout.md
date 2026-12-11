# Topic fan-out evaluation

Measure one publishing bridge with one through five subscribing bridges on the
same Linux host. This is an application-observed latency experiment, using
`time.monotonic_ns()` immediately before Publish and at each subscription callback.
The result includes DDS, scheduling, drivers, USB and radio. ESP clocks are unused
for this ROS-level measurement. A separate [sender timing investigation](topic-fanout-timing.md)
examines the remaining per-recipient cost using ESP-local timestamps.

Use six idle, dedicated native-radio boards with the same verified firmware.
Run the measurement in one Docker container with `--network none` and localhost-only
ROS discovery. Each driver has a separate namespace; YAML uses the same relative
Topic name, with TX only on the source and RX only on receivers. A unique protocol
namespace isolates the experiment. No Topic is reflected back into the bridge.
Inactive radios have advertising disabled and peers purged.

Compare direct ROS delivery to the same number of subscriptions with bridged
delivery. Keep data size and offered frequency fixed while varying receiver count.
Repeat three times, alternate count and route order, and rotate the selected
receiver boards between repetitions. Exclude warm-up samples, retain missing and
duplicate deliveries, and report each receiver separately as well as the time
until all receivers have delivered. The latter excludes incomplete samples from
latency statistics and reports their count explicitly. Pooled receiver observations
are correlated and are not independent repetitions.

Record raw timestamps, device identities, firmware/image/source hashes, driver
logs, queue depths and disconnect counters under `.runtime/`. Check ROS ingress
counts and offered timing; do not describe a backlog or missing deliveries as
healthy latency. Disable advertisements and purge peers after every topology.
This evaluates short-range behavior on the recorded hardware and workload, not
range, maximum capacity, or a population confidence interval.

## Reuse

Use the image, device mapping and isolation procedure in the
[latency runner](latency-measurement.md#run), mapping all participating USB
devices into the same container. Within that container, after sourcing the
installed workspace, run:

```bash
python3 /src/bridge_driver/tools/measure_topic_fanout.py \
  --ports "$SOURCE_PORT" "${RECEIVER_PORTS[@]}" \
  --macs "$SOURCE_MAC" "${RECEIVER_MACS[@]}" \
  --counts 1 2 3 4 5 --repetitions 3 \
  --profiles 64:20:160 1024:5:40 --output /evidence/fanout-001
```

The port and MAC arrays must correspond, with the source first. Profile syntax
is `DATA_BYTES:FREQUENCY_HZ:RETAINED_SAMPLES`; the defaults above use eight
seconds per retained batch plus five excluded warm-up publishes. The tool
replaces active registrations, does not flash firmware, and does not restore
previous registrations. Check each topology's `cleanup.json` afterward.
The current driver requires ESP-owned routing (routed encoding 2) and always
submits a Topic once. Connection-state records include `routed_sends_supported`.
The ESP selects recipients; no per-MAC fallback exists in the current driver.
Preflight verifies every supplied MAC and disables unused radios before testing.
`status.json` stays incomplete until every topology finishes. Exit status 2
reports missing/duplicate deliveries, unhealthy trials or direct ROS p95 above
10 ms. Interrupted runs retain partial evidence; inspect cleanup before reuse.

With optional Matplotlib installed, render saved trials without ROS or hardware:

```bash
python3 bridge_driver/tools/topic_fanout.py \
  .runtime/fanout-001/summary.json .runtime/fanout-001/fanout.png
```

The renderer also writes CSV and JSON summaries. Each point is the median of
run medians; shading spans the observed run medians. The p95 line is the median
of per-run p95 values. Neither shading nor individual receiver counts represent
independent statistical confidence intervals.

## Measured on 2026-12-11

This historical baseline predates ESP-owned routing and used STREAM for each
destination. Its recorded firmware does not support routed encoding 2.

Six XIAO ESP32-C6 boards ran identical, hash-verified production Spinel firmware
with the Jazzy C++ driver. The source was `10:bd:a3:b0:7c:88`; five other radios
supplied the rotating receiver sets. Each receiver count had three batches:
480 retained publishes at 64 data bytes / 20 Hz and 120 at 1024 data bytes / 5 Hz,
on both the direct and bridge routes. These are String data bytes, excluding CDR
and transport headers. All measurements used the same host clock.

![Topic fan-out latency](measurements/topic-fanout-2026-12-11.png)

The table shows Publish-to-**all-receivers** latency in milliseconds. Values are
medians across three run medians or three run p95 values, respectively.

| Subscribing bridges | 64 B median | 64 B p95 | 1024 B median | 1024 B p95 |
| --- | ---: | ---: | ---: | ---: |
| 1 | 3.61 | 9.45 | 17.84 | 23.72 |
| 2 | 6.52 | 14.47 | 32.66 | 40.49 |
| 3 | 9.75 | 17.62 | 49.02 | 54.94 |
| 4 | 12.88 | 21.85 | 62.61 | 69.14 |
| 5 | 16.58 | 25.90 | 78.33 | 87.22 |

The first-receiver median stayed near 3.6–3.9 ms for 64 B and 17.8–18.1 ms for
1024 B. All-receiver medians increased approximately linearly, by 3.23 ms and
15.09 ms per added receiver in a descriptive fit to these five counts. The
driver sends a distinct unicast to each destination and processes USB commands
serially, which is consistent with the widening first-to-last arrival interval.
This does not separately identify USB and radio costs.

There were 9,000 retained bridge deliveries, with no missing or duplicate
deliveries, transport reconnects or ingress-count mismatches. Direct ROS p95
never exceeded 0.525 ms. Sampled source queue depth peaked at four commands and
returned to zero after each trial. At five receivers, the three 64 B run medians
spanned 16.04–20.03 ms; that variation remains visible in the shaded band.

See the [aggregate CSV](measurements/topic-fanout-2026-12-11.csv),
[per-run CSV](measurements/topic-fanout-2026-12-11-trials.csv),
[aggregate JSON](measurements/topic-fanout-2026-12-11.json), and
[measurement profile](measurements/topic-fanout-2026-12-11-profile.json).
The profile records source, image, driver, firmware and tool hashes. Raw
timestamps, exact acquisition snapshots, logs and device paths remain under
the ignored `.runtime/topic-fanout/` directory. All fifteen topology cleanups
disabled advertising and purged peers. This is a short single-host evaluation
at the stated offered loads; it does not establish a loss-rate bound or capacity.

## ESP-owned routing comparison

The same six boards, publisher, rotating receiver sets, data sizes, frequencies
and retained sample counts were measured again after moving routing into the
shared ESP/UDP core. Linux submits each Topic once with handle zero. The ESP
learns subscription advertisements, owns route leases and SDK peer registration,
selects recipients and reuses one immutable datagram across unicasts. The
comparison contains no intermediate driver-supplied MAC-list experiment.

![Before/after Topic routing](measurements/topic-fanout-routing-comparison-2026-12-11.png)

Publish-to-all-receivers medians in milliseconds, with three batches per point:

| Subs | 64 B before → after | Reduction | 1024 B before → after | Reduction |
| --- | ---: | ---: | ---: | ---: |
| 1 | 3.61 → 3.70 | -2.4% | 17.84 → 17.93 | -0.5% |
| 2 | 6.52 → 5.69 | 12.7% | 32.66 → 27.97 | 14.4% |
| 3 | 9.75 → 7.61 | 21.9% | 49.02 → 39.19 | 20.0% |
| 4 | 12.88 → 9.93 | 22.9% | 62.61 → 51.32 | 18.0% |
| 5 | 16.58 → 11.92 | 28.1% | 78.33 → 61.37 | 21.6% |

One receiver shows no improvement beyond the observed variation. At five
receivers, the new run medians span 11.60–12.04 ms / 60.77–64.02 ms; median run
p95 is 22.73 ms / 66.77 ms. First-receiver medians remain near 3.6–3.8 ms /
17.9–18.2 ms across receiver counts. The benefit appears in the interval until
later recipients receive the same sample.

All 9,000 retained bridge deliveries arrived once. There were no reconnects,
unhealthy trials or ingress-count mismatches; sampled Linux TX queue depth
remained zero and every trial drained. Direct ROS p95 stayed below 0.487 ms.
All fifteen topology cleanups succeeded. This is a sequential before/after
comparison of the recorded driver and firmware revisions. It measures the full
ROS bridge, without separating USB time from wireless time or proving a general
loss probability. The shaded bands are observed run-median ranges, not confidence
intervals. Both revisions and the fixed workloads are retained in the evidence.

See the [comparison CSV](measurements/topic-fanout-routing-comparison-2026-12-11.csv),
[routed per-run CSV](measurements/topic-fanout-routed-2026-12-11-trials.csv),
[routed aggregate JSON](measurements/topic-fanout-routed-2026-12-11.json), and
[routed measurement profile](measurements/topic-fanout-routed-2026-12-11-profile.json).
Raw acquisition evidence is under `.runtime/topic-fanout/routed-evaluation/`.

The reusable comparison rejects missing/duplicate deliveries, unhealthy direct
baselines, mismatched physical devices/conditions and duplicated trial batches:

```bash
python3 bridge_driver/tools/compare_topic_fanout.py \
  .runtime/topic-fanout/formal/summary.json \
  .runtime/topic-fanout/routed-evaluation/formal/summary.json \
  .runtime/topic-fanout/comparison.png
```
