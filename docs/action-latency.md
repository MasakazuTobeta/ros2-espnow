# Action latency

Reuse the native Service wait set for SendGoal, CancelGoal and GetResult.
Keep discovery and proxy visibility on the maintenance timer. Requests still
check current availability on arrival, and Goal UUIDs retain their existing
routing, ownership and result retention rules.

Share serialized stream framing with Topic forwarding. Topic data uses the
discovered subscribers, while each Feedback sample uses the peer associated
with its Goal UUID. On transmit, deserialize the ROS callback buffer to read
the UUID without an intermediate copy. On receive, use the same serialized
message for validation and republishing. Both paths use the existing function
codes, queue priority and firmware.

Compare the merged and updated drivers on the same two radios using
[the latency tool](latency-measurement.md). Compare Goal acceptance, Feedback,
Result and Cancel timings separately. Use the direct ROS measurements to
monitor the measurement environment and Topic and Service as controls.

## Measurement setup

Use two XIAO ESP32-C6 boards at 1 Mbps with the same installed firmware for both
driver versions. The baseline is the merge of PR #9 (`cfb735b`). Run the Jazzy
measurement container on one Linux host with `--network none` and
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Follow the linked latency tool
instructions with these additional arguments.

```text
--domain 76 --warmup 8 --topic-samples 60 --service-samples 40 --action-samples 60
```

Run each driver three times with distinct output directories. Each version
contributes 180 normal and 180 canceled goals per path after warming up. Pool
the retained samples by metric and calculate the median and nearest-rank p95.

## Results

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
measurements report the combined effect under a sequential Action workload.

PTY regressions set the maintenance interval to five seconds and require
Action requests and replies within 400 ms. The client-side regression also
injects Feedback from two peers and expects delivery only from the Goal owner.
Raw samples, driver and firmware identities, and the comparison CSV are retained
locally under `.runtime/action-latency/`.

## Goal acceptance and Service comparison

Measure driver stages on a shared host clock to localize the gap between
SendGoal and an ordinary Service round trip. Both exchanges share native ROS
readiness, request IDs, USB framing, ESP routing and reliable radio delivery.
Goal ownership remains part of the Action lifecycle.

ROS Action Status messages are snapshots of all retained goals. Forward
changes to each goal's owner and skip repeated snapshots of the same state.
Hold the latest Status for a pending goal until its acceptance response enters
the shared send queue. Reserve the existing best-effort path for changed Status and Feedback. Measure
the same sequential workload again and verify that the client receives valid
transitions, Goal acceptance, cancellation and the final Result.

A host-side trace of the event-driven baseline recorded 4,182 Status
submissions across 136 Goal trials, including warm-up. The median wait from
queuing a response to starting its USB transaction was 18 ms for SendGoal
and 0 ms for Service. The median time from local DDS request to local DDS
response was below the 1 ms trace resolution for both. The USB/radio path
from the start of either request to the receiving driver took 3 ms at the
median. The trace was collected separately from the final comparison.

For the final comparison, use `--action-interval 0.05` in addition to the
arguments above. Both Service and Action have a 50 ms idle interval outside
the timed trials. The baseline already has event-driven RPC readiness and
stream framing shared with Topic. The final driver shares one radio submission
path for Service, Action and stream traffic, and one response path for all
reliable RPCs. It suppresses repeated Status frames and queues a pending
goal's latest Status after its acceptance response.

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
