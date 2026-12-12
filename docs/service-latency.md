# Service latency optimization

Compare direct ROS and bridged sequential AddTwoInts calls on two XIAO ESP32-C6
boards connected to one Linux host. Use the merged event-driven USB/firmware
baseline, Docker with networking disabled and localhost-only ROS discovery.
Keep native wire frames, ACK/retry behavior, concurrency limits and deadlines.

Measure five baseline runs, add temporary timestamps around native request and
response takes and USB/radio forwarding, then identify avoidable waiting. Make
the smallest scheduling change supported by that evidence. Remove diagnostic
timestamps before five final runs. Require one matching remote execution for
every retained response and retain raw evidence under `.runtime/service-latency/`.
Check concurrent calls, server visibility changes, disappearance and reconnection
with hardware-free regressions on all supported ROS distributions. Recheck Topic
and Action behavior after changes to shared driver scheduling.


## Load isolation

The initial unpaced 500-call runs exposed a separate capacity limit: the native
firmware retains received reliable IDs for two seconds and stops admitting new
IDs above 80 cached entries. One healthy fast run timed out at retained indices
61, 143, 225, 307, 389 and 471 (after 20 warm-ups), matching the 81-entry boundary.
Those runs are rejected by the quality gate and excluded from latency results.

Use the same 50 ms idle interval after every call on direct and bridged routes,
outside the RTT timestamps, to measure latency below cache pressure. Also compare
short zero-idle bursts of 50 retained calls plus ten warm-ups, staying below the
cache boundary. Keep cache admission, retention and retries unchanged in this
host-scheduling change; their sustained-throughput limit is recorded separately.


## Scheduling change

This section describes the Service evaluation. The later
[Action evaluation](action-latency.md) extends executor readiness to Action RPCs.

Add native Service client/server handles to the existing SingleThreadedExecutor
through a Waitable. Reserve one wait-set slot for every configured Service role,
including hidden proxies, because executor wait-set capacity is cached.
Read and dispatch ready requests/responses on that executor;
run server-visibility maintenance at 10 ms.
No worker thread accesses RPC messages. Before dispatch, expire pending outcomes.

Invalidate a wait-set snapshot whenever an exposed Service is withdrawn or
recreated. A callback selected before a topology change must not access the old
handle. Each dispatch is bounded to one take per ready endpoint; queued DDS work
remains ready for the next executor iteration. Reconnection, BOOT transitions,
server conflict/expiry and concurrent calls must continue to work.


## Diagnostic evidence

Separate 100-call instrumented runs measured these phase medians on the same
host before and after the scheduling change:

| Phase | Before | After |
| --- | ---: | ---: |
| Client request to driver take (DDS and driver scheduling) | 6.25 ms | 0.09 ms |
| Request USB/radio forwarding to backend call | 2.90 ms | 2.93 ms |
| Backend DDS delivery | 0.29 ms | 0.33 ms |
| Backend response to driver take (processing, DDS and scheduling) | 5.38 ms | 0.05 ms |
| Response USB/radio forwarding | 2.57 ms | 2.65 ms |
| Client response delivery | 0.47 ms | 0.38 ms |

The two native RCL take paths account for the main avoidable waits. These
instrumented phase medians are diagnostic values and must not be summed as an
estimate of the median total. Final comparisons use builds without tracing.


## Final hardware evaluation (2026-12-11)

Five clean runs per condition used Jazzy/Fast DDS, unchanged event-driven native
firmware and two USB-connected XIAO C6 boards. Paced runs retained 200 calls per
route after 20 warm-ups, with 50 ms idle outside RTT. Short bursts retained 50
calls after ten warm-ups without idle. Each direct/bridge route had one matching
server execution per retained response; all 20 runs passed quality and cleanup.
These results used the pre-capacity-change firmware with 81 admitted duplicate
records. No temporary timestamps are present in the evaluated driver or firmware.

| Workload | Driver | Calls | Bridge median | p95 | Maximum | Added median over direct ROS |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 50 ms idle | Baseline | 1000 | 19.91 ms | 30.36 ms | 47.53 ms | 19.12 ms |
| 50 ms idle | Event driven | 1000 | 7.18 ms | 21.16 ms | 58.92 ms | 6.31 ms |
| Short burst | Baseline | 250 | 19.86 ms | 27.84 ms | 33.24 ms | 19.45 ms |
| Short burst | Event driven | 250 | 6.98 ms | 19.77 ms | 26.44 ms | 6.62 ms |

Paced direct ROS medians were 0.78 ms before and 0.87 ms after. Added median
latency fell by 67.0%; short-burst added latency fell by 66.0%. These subtract
pooled medians, not paired per-call timings. Rare tail delays remain: the paced
maximum increased from 47.53 to 58.92 ms. These samples do not establish a
worst-case latency bound or remove the evaluated firmware's sustained cache limit.
The 50 ms interval is a measurement-tool setting, not a driver call-rate limiter.

A separate 300-sample Topic check at 50 Hz measured 3.60 ms median and 9.75 ms
p95 with no missing/duplicate samples. The automatic three-case two-board
hardware suite passed maximum/oversized-frame, advertisement and Topic/Service/
Action checks, including cancellation.

## Validation and compatibility

Humble, Iron, Jazzy, Kilted and Lyrical each passed transport and proxy suites,
including the new native C++ readiness test and two PTY regressions. Those two
regressions fail on the merged baseline: with a five-second maintenance timer,
request and response reads must still finish within 400 ms. The C++ test covers
ten queued requests, responses, withdrawal/recreation and stale ready snapshots.
A shared-core test independently reproduces cache admission, duplicate ACK and
expiry behavior. Complexity checks remain at or below ten per function.

Native wire frames remain compatible with the merged baseline. The host
scheduling change was verified with the installed firmware. The measured
firmware admitted roughly 40 new incoming frames/s across Service and Action.
The follow-up below records the later cache size.

Raw runs, rejected overload samples, diagnostic traces, image/source identities
and the local comparison figure remain under `.runtime/service-latency/`.


## Duplicate-cache capacity follow-up

The 128-record version admitted 103 individual IDs over two seconds, or
roughly 51.5 incoming reliable frames/s. The [shared receiver](discovery.md)
now stores up to 64 IDs per block. The historical timings above predate both
changes.

For fixed data-size request-only and response-only capacity curves, see
[Service capacity measurement](service-capacity.md).

## UDP-NOW loopback evaluation (2026-12-12)

Use two [UDP-NOW instances](../udp_now/README.md#start-an-emulator) on loopback
and pass their PTYs and MACs to `measure_latency.py`. In Jazzy with Fast DDS,
run both instances in one Docker container with `--network none` and ROS
localhost discovery. Measure `AddTwoInts` with `--service-only --service-samples 200
--warmup 15 --service-interval 0.05`. For the optimized runs, pass
`-DCMAKE_BUILD_TYPE=Release` to CMake for UDP-NOW and through
`colcon build --cmake-args` for the driver. Select the driver with `--driver`.

The continuity test holds a remote response while adding and removing an
unrelated UDP-NOW endpoint. The held call and a follow-up call each execute
once, and the source driver keeps the same PTY without reconnecting.

| Build | Median RTT across two runs (ms) | p95 across two runs (ms) |
| --- | ---: | ---: |
| Default driver and UDP-NOW | 1.83–1.90 | 2.52–2.54 |
| Release driver only | 1.52–1.55 | 2.04–2.08 |
| Release UDP-NOW only | 1.25–1.57 | 1.89–2.06 |
| Release driver and UDP-NOW | 1.16–1.19 | 1.78–2.14 |

Direct ROS medians ranged from 0.63 to 0.97 ms. All 1,600 retained
bridged calls completed with one server execution each. Using Release for
both binaries gave the lowest median in both trials. The single-component
trials show gains on both sides and leave their relative contributions
uncertain. These results describe localhost latency at low load.
