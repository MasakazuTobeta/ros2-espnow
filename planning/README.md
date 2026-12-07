# Planning demo

This package contains the inherited multi-agent planning demo. The planner uses the bridge to exchange coordination data. For ordinary bridge experiments, start with the [isolated Docker setup](../README.md#getting-started).

## Hardware demo

The [Compose file](../docker-compose.yml) describes three planner/driver pairs with host USB devices mapped into their containers. Its bridge networks allow external connectivity and the services do not set localhost-only discovery. Before running this demo, confirm each device mapping and restrict any cross-container discovery to an isolated test network as described in the [testing guide](../TEST.md#network-isolation-and-forwarding-loops).

The planner reads `agent_id`, `n_agents`, and `capacity` from the per-agent files in [config](../config/). Check each service's parameter-file mount against its intended agent. The [planning Dockerfile](Dockerfile) lists the demo's dependencies.

See the [project license status](../README.md#origins-and-license) for the inherited code.
