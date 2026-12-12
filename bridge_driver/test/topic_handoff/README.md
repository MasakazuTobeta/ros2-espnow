# Topic hand-off test interfaces

This package is for package-level tests only. External ROS nodes must not
include its generated headers, import its interfaces, or declare a dependency
on this package. Its interfaces are test fixtures and may change with the tests.

Keep test-only message definitions in `msg/`. Place any future test-only service
or action definitions alongside it in `srv/` or `action/`.

See the [local C++ Topic hand-off procedure](../../../docs/latency-measurement.md#local-c-topic-hand-off)
to build and run the probe.
