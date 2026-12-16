# ROS bridge latency measurement

Use [`measure_latency.py`](../bridge_driver/tools/measure_latency.py) to compare
localhost ROS communication with the complete USB/ESP-NOW bridge. It runs
separate Python client and server processes and two C++ drivers. Both ends must
use the **same Linux host clock**: connect both radio devices to that host.
Place the radios as required for the site, within the available USB connection
length. Measurements across separate Linux hosts require clock synchronization
and are outside this tool's scope. The driver and firmware remain unchanged.

## Run

Use two idle, dedicated devices with compatible native Spinel/ESP-NOW firmware.
Confirm their serial paths and MACs first. The tool replaces their active bridge
configuration; it does not flash firmware or preserve previous registrations.
Stop other drivers using those ports. Keep all other radio participants isolated
from the experiment. A unique protocol namespace prevents matching normal peers.

Build the repository's test image for the desired supported ROS distribution:

```bash
docker build --build-arg ROS_DISTRO=jazzy \
  -f bridge_driver/test/Dockerfile -t ros2-espnow-latency:jazzy .
mkdir -p .runtime/latency
```

Set `SOURCE_PORT`, `DESTINATION_PORT`, `SOURCE_MAC` and `DESTINATION_MAC` from your
verified device inventory. Prefer `/dev/serial/by-id/` paths. Run from the
repository root, choosing a new output directory for each run:

```bash
docker run --rm --network none \
  --device "$SOURCE_PORT:/dev/bridge-source" \
  --device "$DESTINATION_PORT:/dev/bridge-destination" \
  -v "$PWD/.runtime/latency:/evidence" \
  ros2-espnow-latency:jazzy bash -c \
  'source /tmp/ws/install/setup.bash && python3 /src/bridge_driver/tools/measure_latency.py "$@"' _ \
  --ports /dev/bridge-source /dev/bridge-destination \
  --macs "$SOURCE_MAC" "$DESTINATION_MAC" \
  --output /evidence/run-001
```

The entrypoint and tool select localhost-only discovery for the ROS distribution
and clear static peers. `--network none` prevents external IP traffic; radio
traffic still occurs. The tool verifies reported MACs before taking samples.
It stops its processes, disables advertising and purges peers on normal exit
or a handled failure. Check `cleanup.json`; after a forced termination or device
removal, stop remaining processes and reset/reconfigure the devices yourself.
No previous on-device configuration is restored.

For an existing sourced ROS workspace, invoke the script directly with Python 3.
Install `example_interfaces`, `std_msgs`, `std_srvs`, `rclpy` and
`ament_index_python`, and build/install `bridge_driver`. `--driver` can select
another built executable. This Python measurement utility is separate from the
C++ runtime driver.

## Local C++ Topic hand-off

The opt-in [`topic_handoff` test package](../bridge_driver/test/topic_handoff)
uses a fixed 1,024-byte payload to compare serialized generic DDS, typed DDS,
and typed intra-process delivery. All three use the same C++ executor and run
two nodes in one process. The intra-process trial checks that the subscriber
takes ownership of the original message allocation. The measurements exclude
USB, UDP-NOW and ESP-NOW. The test package is separate from the production driver.

Build the test image shown above and run from the repository root:

```bash
mkdir -p .runtime/topic-handoff
docker run --rm --network none \
  -v "$PWD/bridge_driver/test/topic_handoff:/probe:ro" \
  -v "$PWD/.runtime/topic-handoff:/evidence" \
  ros2-espnow-latency:jazzy bash -ec '
    mkdir /tmp/handoff && cd /tmp/handoff
    colcon build --base-paths /probe --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash
    ros2 run topic_handoff probe > /evidence/samples.csv
  '
```

The CSV records each retained delivery from immediately before the publish call
to the receive callback. The generic trial prepares the serialized message before
the timer to match the driver's use of an already serialized payload. A timeout
or failed ownership check exits with an error.

## Workload and metrics

Defaults are 200 Topic samples at 10 Hz, 100 sequential Service calls, 30 normal
Action goals and 30 canceled goals, with five excluded warm-up trials per group.
Topic uses `std_msgs/String` with 64 UTF-8 bytes. Service uses `AddTwoInts` with
an immediate response and a default 50 ms idle interval after each trial, outside
the RTT timestamps, to avoid saturating the bounded reliable-ID cache. Action uses `Fibonacci` as a small test envelope: a normal
goal publishes one feedback after 10 ms and completes after another 10 ms. A
cancel trial waits for feedback before requesting cancellation. Test server
result retention defaults to **one second**, on both direct and bridge paths,
to bound accumulated Status history; driver parameters retain their defaults.
This is a controlled workload, not a measurement of application computation.

Before attaching hardware, run the same command with `--direct-only` and omit
`--device`, `--ports` and `--macs`. This checks the local measurement baseline
without opening serial ports or starting drivers. By default the tool rejects a
run if any direct overhead metric has p95 above **10 ms** (exit status 2).
`action_total` is excluded because it includes intentional application waits.
Use `--max-direct-p95-ms` to set an explicit site-specific quality limit; a
rejected run retains raw evidence but should not be reported as bridge overhead.

Use `--topic-only` for Topic delivery or `--service-only` for Service RTT.
These selectors are mutually exclusive; the default still measures all groups.
Options include `--topic-samples`, `--service-samples`, `--action-samples`,
`--warmup`, `--service-interval` and `--action-interval` (finite, nonnegative).
A zero interval enables short bursts. Action trials default to zero idle time.
For a paced comparison with Service use `--action-interval 0.05`. Both intervals
are applied outside the timed trials. Other options include
`--topic-interval`, `--topic-bytes` (32..1000), `--timeout`, `--domain`
and `--action-result-retention`. Use `--help` for all options. Topic payloads are
kept within one radio frame. Only one call or goal is active at a time. Direct
samples precede bridge samples, so repeat runs to assess host-load and RF changes.

| Metric | Timestamp boundaries |
| --- | --- |
| `topic` | Immediately before Publish → server subscription callback |
| `service_rtt` | Immediately before request → response future callback |
| `goal_accept_normal/cancel` | SendGoal → acceptance future callback |
| `feedback_delivery` | Server feedback publish → client feedback callback |
| `result_delivery` | Server callback finishing → client GetResult future callback |
| `action_total_normal/cancel` | SendGoal → terminal GetResult response, including test workload |
| `cancel_ack` | Cancel request → Cancel response |
| `cancel_terminal` | Cancel request → canceled GetResult response |

Results include Python/executor scheduling, DDS, both drivers, USB, firmware,
and radio. The result-delivery metric also includes any GetResult request still
in flight. These are application-observed timings; 1 ns timestamp units do not
imply nanosecond measurement accuracy. No ESP clock synchronization is used.

## Evidence

`summary.json` contains counts, missing/duplicate samples, median, nearest-rank
p95 and maximum in milliseconds. `comparison.json` subtracts direct medians
from bridge medians; this is an aggregate comparison, not a paired per-packet
subtraction. Raw client/server events, errors, device identities, arguments,
ROS/RMW/discovery details and driver logs are retained alongside the summary.
The Topic receiver uses a dedicated single-thread executor. The RPC server and
client use four-worker executors, allowing a running Action to be canceled.
All use a 1 ms maximum wait per spin iteration. Multi-thread loops also call
`time.sleep(0)` to let workers run on affected released Fast DDS RMW versions;
this temporary workaround applies only to the measurement utility. It does not
patch the dependencies of other application nodes.
Topic reception is independent of RPC worker scheduling.
Warm-up records remain in raw files but are excluded from summaries. Service
requests use distinct IDs across direct/bridge routes and warm-up trials.
Each retained response must have one matching server execution record. Missing
records increase the missing count; extra executions increase the duplicate
count. Either rejects the run. RTT still uses the client response timestamp.
No received sample means no latency value; never interpret a missing sample as
zero latency.
Record the source commit, firmware build and container image ID with each run.
An exit status of 2 reports missing/duplicate retained samples, failed
retained trials or excessive direct-baseline latency; inspect `status.json`
and raw errors. Setup failures retain partial evidence when available. The hardware measurement
is opt-in. Hardware-free aggregation/timestamp/framing checks run in pytest.

Jazzy Fast DDS releases without the QoS event wakeup fix can starve Python
executor workers. Use a verified RMW build with the fix for all Python ROS 2
measurements. Follow the [RMW verification procedure](../TEST.md#python-ros-2-experiments).
The p95 gate checks the direct baseline before accepting results.

See the [Topic latency evaluation](topic-latency.md) for scheduling changes and
measured latency/CPU tradeoffs on two XIAO ESP32-C6 boards.

For one publishing bridge and one through five receiving bridges, see the
[Topic fan-out evaluation](topic-fanout.md). Its opt-in tool compares direct and
bridged delivery, keeping data size and publish frequency fixed.

See the [Service latency evaluation](service-latency.md) for the Service investigation.
See the [Action latency evaluation](action-latency.md) for Goal acceptance,
Feedback, Result and cancellation.

For repeated request-only and response-only throughput boundaries, see
[Service capacity measurement](service-capacity.md).

## Compare saved Topic runs

Compare two sets of `summary.json` files offline. Keep the payload, publish
rate and device placement fixed. Runs may contain different sample counts.

```bash
python3 bridge_driver/tools/compare_topic_runs.py \
  --before .runtime/before/*/summary.json --after .runtime/after/*/summary.json
```

The report uses the median of the per-run `bridge/topic` p95 values. A positive
change in milliseconds means the new runs were slower. Runs with no deliveries
contribute only to the delivery statistics. Delivery percentage counts each
published sample once across the entire set, regardless of duplicate arrivals.
