# Action latency

This evaluation measures executor readiness for Action RPCs and reduced
USB queueing for Goal acceptance. See the [driver reference](driver.md#timing-and-reconnection)
for current behavior.

## Measurement setup

Use two XIAO ESP32-C6 boards at 1 Mbps with the same installed firmware for both
driver versions. The first baseline is the merge of PR #9 (`cfb735b`). Run the Jazzy
measurement container on one Linux host with `--network none` and
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Follow the linked latency tool
instructions with these additional arguments.

```text
--domain 76 --warmup 8 --topic-samples 60 --service-samples 40 --action-samples 60
```

Run each driver three times with distinct output directories. Each version
contributes 180 normal and 180 canceled goals per path after warming up. Pool
the retained samples by metric and calculate the median and nearest-rank p95.

## Event-driven Action RPCs

All six runs passed the direct ROS p95 quality gate. The retained workload
reported no missing or duplicate deliveries and no failed trials.

| Metric | Baseline median / p95 (ms) | Updated median / p95 (ms) |
| --- | ---: | ---: |
| Goal acceptance (normal) | 40.85 / 71.26 | 31.22 / 46.16 |
| Goal acceptance (cancel trial) | 35.99 / 59.89 | 26.39 / 40.51 |
| Feedback delivery | 23.46 / 55.27 | 24.40 / 54.79 |
| Result delivery | 46.04 / 78.87 | 48.63 / 75.43 |
| Cancel response | 57.79 / 68.14 | 29.57 / 53.90 |
| Cancel to terminal result | 60.63 / 71.62 | 58.39 / 72.57 |
| Normal goal end to end | 76.52 / 105.00 | 73.34 / 100.10 |
| Canceled goal end to end | 99.81 / 125.47 | 92.90 / 118.71 |
| Topic delivery (control) | 3.42 / 6.23 | 3.29 / 5.62 |
| Service round trip (control) | 6.43 / 12.57 | 6.52 / 10.55 |

Median Goal acceptance fell by 24% for normal goals, and median Cancel response
fell by 49%. End-to-end medians fell by 4% for normal goals and 7% for canceled
goals. Feedback and Result medians rose slightly, while their p95 fell. The
measurements include shared Topic and Action stream framing.

PTY regressions set the maintenance interval to five seconds and require
Action requests and replies within 400 ms. The client-side regression also
injects Feedback from two peers and expects delivery only from the Goal owner.
Raw samples, driver and firmware identities, and the comparison CSV are retained
locally under `.runtime/action-latency/`.

## Goal acceptance and Service comparison

A host-side trace of the event-driven baseline recorded 4,182 Status
submissions across 136 Goal trials, including warm-up. The median wait from
queuing a response to starting its USB transaction was 18 ms for SendGoal
and 0 ms for Service. The median time from local DDS request to local DDS
response was below the 1 ms trace resolution for both. The USB/radio path
from the start of either request to the receiving driver took 3 ms at the
median. The trace was collected separately from the final comparison.

For a paced comparison, use `--action-interval 0.05` in addition to the
arguments above. Both Service and Action have a 50 ms idle interval outside
the timed trials. The baseline includes event-driven Action RPCs and shared
stream framing. The final driver shares the reliable RPC send path and
[reduces Status traffic](discovery.md#goal-updates-and-results).

Three runs per version on the same Jazzy host and XIAO ESP32-C6 pair produced
the pooled bridge timings below. All runs met the direct ROS quality gate,
with no missing or duplicate deliveries or failed trials.

| Metric | Before median / p95 (ms) | Final median / p95 (ms) |
| --- | ---: | ---: |
| Service round trip | 6.31 / 14.47 | 6.37 / 13.92 |
| Goal acceptance (normal) | 24.87 / 32.46 | 6.91 / 15.04 |
| Goal acceptance (cancel trial) | 22.48 / 33.10 | 6.63 / 12.53 |
| Feedback delivery | 14.91 / 34.27 | 2.77 / 6.56 |
| Result delivery | 26.95 / 49.48 | 5.07 / 12.39 |
| Cancel response | 23.63 / 34.54 | 8.62 / 16.62 |

The median gap between normal Goal acceptance and Service fell from 18.56 ms
to 0.53 ms, calculated from unrounded samples. ROS Status forwarding remained
best effort. The PTY ownership test checks the acceptance-before-Status order,
suppression of repeated states and delivery to the original requester.
The trace, raw measurements and comparison are in `.runtime/goal-latency/`.

In a separate run with zero Action idle time, normal Goal acceptance measured
6.46 ms median and 15.48 ms p95, against 6.20 ms and 14.54 ms for the paced
Service control. Goal acceptance in the cancellation workload had a 106.95 ms
p95, and Cancel response had a 108.76 ms p95. This run also completed without
loss or duplicate delivery. It represents a burst of multiple RPCs per goal.

## UDP-NOW burst test

Two isolated Jazzy containers on separate Wi-Fi hosts ran a single-threaded
Fibonacci client and server. Alternate immediate success with one Feedback
and cancellation by UUID. Request the result after acceptance or cancellation.
Run 100 goals with 50 ms idle, wait 2.25 seconds, then run 140 without idle.
Use the client clock and exclude the first ten goals of each phase from timings.

With the original per-ID history (`2a172dc`), both runs timed out waiting
four seconds for Cancel on burst goal 42. This is RPC 104, the first beyond
the admission limit. With [bitmap receipts](discovery.md), both runs completed
all 240 goals with one server execution each. The retry interval stayed at
100 ms. Before Feedback ACKs, the two burst runs delivered 138 of 140 expected Feedback callbacks.

| Burst metric (ms) | Direct ROS median / p95 | UDP-NOW median / p95 |
| --- | ---: | ---: |
| SendGoal | 4.44 / 6.58 | 4.56 / 7.61 |
| SendGoal start to first Feedback | 6.78 / 9.89 | 8.00 / 10.92 |
| CancelGoal | 6.03 / 9.00 | 7.17 / 9.90 |
| GetResult | 4.23 / 8.19 | 4.72 / 7.24 |

Direct ROS used one run. UDP-NOW pooled two runs. Feedback timing includes
only observed callbacks and includes the outbound Goal path. These are
two-host measurements with Wi-Fi jitter. The repeatable improvement was
burst completion.

## Acknowledged Feedback on ESP-NOW

On 2026-12-12, two XIAO ESP32-C6 boards at 1 Mbps ran routed encoding 4
with Jazzy and localhost-only Fast DDS. Run `measure_latency.py` with
`--domain 76 --warmup 5 --topic-samples 30 --topic-interval 0.02
--service-samples 20 --action-samples 60 --action-interval 0`.

Matching server publish events to client callbacks by Goal UUID across 60
normal and 60 canceled goals gave 120 unique Feedback deliveries, zero missing
and zero duplicates. Median / p95 delivery was 3.21 / 7.01 ms over ESP-NOW
and 0.18 / 0.45 ms over direct ROS. In a separate radio test, replaying a
sample delivered it to Linux once. Suppressing ACKs by changing the receiver
scope produced three sends and one retry exhaustion.
