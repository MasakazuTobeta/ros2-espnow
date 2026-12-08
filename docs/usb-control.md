# USB control command draft

Status: Modbus command format, function families, and functions `0x41` through `0x43` agreed. RTU framing and command payload details remain provisional, pending implementation.

## Roles and framing

The Linux driver is the client and the ESP32 is the server. Use server address `0x01` on the point-to-point USB connection. The driver issues one request at a time and the ESP32 replies after applying it. Use the following RTU frame.

```text
[Server address: 1B][Function: 1B][Command data][CRC-16/MODBUS: 2B]
```

Multi-byte command values use big-endian order. The CRC covers address, function, and command data, and is sent low byte first. CRC-16/MODBUS uses polynomial `0x8005`, initial value `0xFFFF`, reflected input/output, and final XOR zero. Its check value for ASCII `123456789` is `0x4B37`.

RTU limits an entire frame to 256 bytes. Respect RTU frame separation and receive timeouts. USB reads can split or combine frames, so implement buffered parsing using the expected command length and CRC and validate timing through the actual USB transport.

See the [Modbus application specification](https://www.modbus.org/docs/Modbus_Application_Protocol_V1_1b3.pdf) and [serial line guide](https://www.modbus.org/docs/Modbus_over_serial_line_V1.pdf).

## Function allocation

Use the Modbus user-defined ranges as follows. Individual data functions remain to be assigned.

| Range | Purpose |
| --- | --- |
| `0x41` through `0x48` | Configuration and peer management |
| `0x64` through `0x6E` | Data transfer |

## Configuration commands

| Function | Command | Request data | Successful response data |
| --- | --- | --- | --- |
| `0x41` | Register unicast peer | MAC (6B) | Echo MAC (6B) |
| `0x42` | Delete unicast peer | MAC (6B) | Echo MAC (6B) |
| `0x43` | Purge unicast peers | Empty | Empty |

Use the same configured radio channel and interface as the ESP32's broadcast peer. Registering an existing peer and deleting an absent peer succeed. Purge succeeds when the table is already empty and preserves the broadcast peer. Report success only after the operation completes. Partial purge failure returns an exception, and retry removes any remaining peers.

Modbus exception replies carry `function | 0x80` and a one-byte exception code. Use `0x01` for unsupported functions, `0x03` for invalid command data, and `0x04` for execution failure, including peer capacity exhaustion. Frames with bad CRC are discarded. The driver reports a timeout if a valid reply does not arrive.

The driver clears its learned discovery and route state when requesting purge. On failure, keep routes disabled until the ESP32 state is reconciled. Reconcile state after an uncertain response or USB reconnect before resuming data transmission. Retry limits, timeouts, and reconciliation commands remain to be specified.

## Transport integration and verification

The existing delimiter-based USB payload transport requires integration with the new control channel. Define how data transfer and control requests share USB before implementation. An ESP-NOW packet up to 1,470 bytes exceeds the RTU frame limit, so data transfer needs chunking or a separately framed transport. Reception from the radio also needs an explicit polling or event mechanism.

Follow [TEST.md](../TEST.md). Verify byte-exact CRC vectors and command frames, split and combined USB reads, malformed lengths, bad CRC, exceptions, timeouts, repeated commands, full peer tables, partial purge failure, and reconnect reconciliation. Verify that purge preserves broadcast discovery.
