# Topic fan-out timing investigation

The remaining receiver-count-dependent delay is predominantly inside the
ESP-NOW send path at the default 1 Mbps rate. It is not an immutable hardware
limit: a short-range 6 Mbps experiment substantially reduced it. Production
firmware and its rate remain unchanged by this investigation.
Runtime rate configuration was added afterward; see the
[driver reference](driver.md#phy-rate).

## Method

On 2026-12-11, six XIAO ESP32-C6 boards used ESP-owned discovery and routed
Topic transmission. Only the publisher received temporary instrumentation.
Record `esp_timer_get_time()` at send API entry/return, send callback entry and
completion dequeue. Read bounded trace buffers after each trial, with no trace
logging during transmission. All subtraction uses the publisher's own clock.

Use raw Spinel commands in Docker with `--network none`, without ROS processes.
Each tagged payload has the same serialized String and radio-frame layout as
the [ROS fan-out measurement](topic-fanout.md): 64/1024 String data bytes become
95/1055 radio bytes. Retain 30 publishes per trial at 20/5 Hz, respectively;
normal 1 Hz advertisements continue. Check every receiver for exactly one copy.

Compare one outstanding send with a bounded five-request prototype across
1–5 receivers, three repetitions with rotating receiver sets and count order.
Separately alternate windows 1/5 within one firmware on five receivers for five
paired repetitions. Match callbacks by destination MAC. A third experiment
keeps one outstanding send and changes only unicast rate to 802.11g 6 Mbps using
`esp_now_set_peer_rate_config`; repeat counts 1/5 three times. Broadcast rate and
receiver firmware stay unchanged.

## Where the time goes

Default-rate measurements with five receivers, in microseconds. Values are
medians across the three per-run medians.

| Interval per recipient | 64 B data | 1024 B data |
| --- | ---: | ---: |
| Send API entry → callback entry | 1760 | 9698 |
| Synchronous send API call, included above | 125 | 156 |
| Callback entry → completion dequeue | 42 | 42 |
| Callback entry → next Topic send API, including dequeue | 58 | 59 |

The final interval accounts for about 2.38% / 0.46% of the five-recipient sender
span. Occasionally a due advertisement intervenes; do not remove that priority
to improve a benchmark. API execution can also overlap the preceding radio
operation when requests are submitted ahead.

The additional 960 data bytes and four additional seven-byte vendor elements
predict 7.904 ms of additional MAC-frame serialization at 1 Mbps. The observed
API-to-callback increase is 7.938 ms. This strongly supports serialization as
the main size-dependent component. Frame layout, default rate and per-peer rate
configuration are documented by [Espressif](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32c6/api-reference/network/esp_now.html).

API-to-callback time also includes SDK scheduling, channel access, MAC ACK and
possible retries. These were not separately observed, so it must not be called
pure airtime. No over-the-air capture or ACK/retry counter was collected.

## Controls and limits

Time from the first send API entry to the last completion callback, in ms:

| Five-receiver experiment | 64 B median (run range) | 1024 B median (run range) |
| --- | ---: | ---: |
| Default, one outstanding, three runs | 9.91 (9.74–11.31) | 51.60 (51.09–53.20) |
| Default, five ahead, three runs | 8.77 (8.52–9.30) | 52.99 (50.93–53.31) |
| Paired control, one outstanding, five runs | 9.41 (9.18–15.65) | 54.94 (51.22–57.13) |
| Paired control, five ahead, five runs | 8.62 (8.45–9.53) | 48.96 (48.56–55.36) |
| 6 Mbps, one outstanding, three runs | 2.46 (2.45–2.50) | 9.77 (9.34–9.84) |

Submitting ahead occurred before the first callback in all 90 multi-recipient
batches at each count in the three-run prototype. In the paired five-recipient
control it occurred in 149/150 small-data batches and all 150 large-data batches.
It can overlap application/SDK submission work, but the benefit varied between
experiments, including no large-data improvement in the three-run comparison.
Do not promise a fixed improvement or attribute the whole paired difference to
the measured 58–59 µs gap. Ambient RF and SDK retries remain uncontrolled.

The rate experiment shows that much of the slope is a configurable transmission
cost. Higher-rate coverage, interference tolerance, other board types and ROS
end-to-end performance were not evaluated. These sender-local times are not
replacement values for the ROS Publish-to-receive graphs. Multiple submissions
also need separate reliability, priority and recovery validation before adoption;
Espressif recommends waiting for each send callback to avoid callback disorder.

All 92 trials verified 9,480 deliveries with no missing or duplicate frames and
no failed Topic send callbacks. Ranges above are observed run medians, not confidence
intervals. [CSV](measurements/topic-fanout-timing-2026-12-11.csv) and
[JSON](measurements/topic-fanout-timing-2026-12-11.json) include counts, timing
summaries and provenance. Exact diagnostic sources, raw traces and flash logs
remain under ignored `.runtime/fanout-timing/`. Restore production firmware
after diagnostics, then verify all identities, advertisements disabled and
unicast peers purged. No production routing or protocol change is introduced.
