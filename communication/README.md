# Communication Driver Node

![ROS Communication Topics](../_site/on-board-ros.svg)

## Overview
The `CommunicationDriver` node is responsible for handling serial communication between a ROS 2 system and an external device. It reads messages from the serial port, processes them, and publishes them to a ROS topic. It also listens to a ROS topic for messages to send to the serial port.

## Features
- Reads messages from a serial port and publishes them to the `/communication/message` topic.
- Listens to the `/communication/broadcast` topic and sends received messages to the serial port.
- Handles message framing with start and end delimiters and escape characters.

## Parameters
The `port` parameter selects the transmit device and defaults to `/dev/ttyACM0`. On normal startup the driver opens the receive device at `/dev/ttyACM0` even when `port` is overridden. An override can therefore send and receive through different boards, or startup can fail if the default device is absent.

## Planned port discovery

The fixed `/dev/ttyACM0` setup remains suitable for a known board. For setups where device names can change, the proposed driver would enumerate visible USB serial ports and match the device description and USB vendor/product IDs. A configured USB serial number or explicit port could distinguish identical boards.

Skip locked ports. If exactly one available device matches, acquire an exclusive lock and keep the same open port for both receive and transmit. If the lock is lost to another process during selection, or several candidates remain, report the result without transmitting. Test selection with simulated port metadata and lock contention before trying it on hardware.

## Topics
### Published Topics
- `/communication/message` (`common_interface/msg/ByteArray`): Publishes messages received from the serial port.

### Subscribed Topics
- `/communication/broadcast` (`common_interface/msg/ByteArray`): Listens for messages to send to the serial port.

## Usage
1. For a hardware test, confirm that the intended board is visible to the process at `/dev/ttyACM0` and follow the [test isolation rules](../TEST.md#network-isolation-and-forwarding-loops).
2. Launch the node:
    ```sh
    ros2 run communication driver
    ```

## Code Structure
- `CommunicationDriver`: Main class handling the serial communication.
- `add_escape_to_message(data)`: Static method to add escape characters to the message.
- `remove_escape_from_message(data)`: Static method to remove escape characters from the message.
- `serial_read_callback()`: Callback method for reading from the serial port.
- `send_message_callback(msg)`: Callback method for sending messages to the serial port.
- `send_message_to_serial(port, data)`: Method to send a message to the serial port.
- `receive_message_from_serial()`: Method to receive a message from the serial port.
