# Topic retry policy

ESP-NOW and UDP-NOW use **policy B** for Topics and Action Feedback.
If an ACK is missing, resend the current sample up to twice. A new sample
on the same stream cancels outstanding retries. Mobile robots share a
network whose available bandwidth changes as they move. Both transports
prioritize fresh data when that bandwidth is scarce.

## Evidence from 2026-12-17

A allowed one last send on replacement within the two-retry budget.
B, C and D stopped on replacement with budgets of two, one and zero retries.
All four kept ACKs and duplicate suppression. The ordinary interval was 10 ms.

Two XIAO ESP32-C6 boards carried one 512-byte stream. Each cell shows
unique deliveries per second across two 2-second trials in reverse order.
Fixed-rate USB input bypassed the ROS driver queue. BUSY submissions count
against delivery. Injected loss discarded data independently on each attempt
after MAC reception and before the bridge ACK.

| Radio | Input Hz | Injected loss | A | B | C | D |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 Mbps | 25 | 20% | 24.75 | 24.75 | 24.25 | 21.25 |
| 1 Mbps | 125 | 20% | 79 | 91 | 84 | 89.5 |
| 1 Mbps | 400 | 0% | 86.5 | 120 | 121 | 122.25 |
| LR 250 kbps | 200 | 0% | 18.25 | 36 | 34.75 | 36.25 |
| LR 250 kbps | 200 | 20% | 18.75 | 29 | 29.75 | 30.5 |

At 25 Hz, A and B recovered 14 of 15 initial losses, C recovered 12 and
D recovered none. At 125 Hz with 20% loss, A recovered 63 samples but
rejected 171 of 500 inputs as BUSY. B recovered only one but rejected
just 36, delivering 364 samples versus A's 316. At 200 Hz on LR without
injected loss, B reduced mean age from 85.4 to 42.6 ms. Age measures
time since generation of the newest received sample, including gaps.

UDP-NOW used a loopback relay with 2.5 ms delay each way, no bandwidth
cap and three 2-second trials per condition. At 125 Hz and 20% injected
loss, A delivered 96.3% versus B's 79.5%. New samples arrived before the
10 ms timer. At 250 Hz without loss, both delivered all 1,500 samples.
A sent 2,994 data frames and B sent 1,500. These short trials illustrate
the trade-off between delivery and bandwidth use. The crossover depends
on the workload and link conditions.

See the [protocol](discovery.md#topic-data) and the
[shared core tests](../udp_now/test/fanout.cpp) for timing and cancellation.
