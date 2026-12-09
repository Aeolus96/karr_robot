# karr_safety

ROS side of the safety layer. One node, `karr_safety`, decides whether the drive may move, so there is one place to
look when the robot won't drive:

```bash
ros2 topic echo /diagnostics          # "karr_safety: drive": state + every active reason (or rqt_robot_monitor)
ros2 service call /karr_safety/reset std_srvs/srv/Trigger    # re-arm after a stop
```

```
karr-safety-core (ESP32, Ethernet) ─UDP 8888─► micro_ros_agent ─► /relay_board/estop, /relay_board/heartbeat
                                                                         │
                                                                    karr_safety ─► /karr_safety/drive_enable (20 Hz)
                                                                                          │
                                                   cmd_vel ─► karr_drive (require_drive_enable) ─► controllers ─► motors
```

| Stop reason | Clears when |
|---|---|
| `/relay_board/estop` true (RC ch6 e-stop, RC signal loss, failsafe) | board reports false |
| No `/relay_board/heartbeat` for 2.5 s (board off, cable, agent down) | heartbeats return |
| No `/relay_board/estop` for 2.5 s | messages return |

Starts **stopped**. Any reason latches the stop; after the reasons clear, re-arm with the reset service
(`rearm: manual`, default) or automatically (`rearm: auto`). While stopped, karr_drive commands zero wheel speed
(ODrives brake) and holds the steering; it also stops on its own if `drive_enable` goes stale for 0.5 s.

Limits of this layer: the relay board publishes at 1 Hz, best effort, so a stop can take up to ~1 s to reach the
motors through ROS. It sits on top of the hardware layers (relay board outputs, ODrive and RobStride watchdogs), it
doesn't replace them. Cutting motor power on e-stop belongs in the relay board firmware/wiring.

Parameters: [config/safety.yaml](config/safety.yaml). `require_relay_board: false` (launch `relay_board:=false`)
for bench work without the board: the drive is then always enabled.

## Lifecycle and composition

`karr_safety` is a managed (lifecycle) node and a component. On the robot it runs in the `karr_core` container
together with `karr_drive` (one process, intra-process messages); `autostart: true` configures and activates it.

| State | What it does |
|---|---|
| unconfigured | parameters declared, nothing else |
| inactive (after `configure`) | parameters read and checked (bad `rearm` fails configure), topics/service created, publishes nothing |
| active (after `activate`) | starts stopped, publishes `drive_enable` at 20 Hz |
| `deactivate` | publishes one final `false`, then goes quiet |

Only an active supervisor can enable the drive. In any other state karr_drive's enable timeout stops the robot.

```bash
ros2 component list                          # what runs in karr_core
ros2 lifecycle get /karr_safety              # active [3]
ros2 lifecycle set /karr_safety deactivate   # drive stops; `activate` brings it back (stopped, needs reset)
ros2 run karr_safety safety_supervisor --ros-args -p autostart:=true -p require_relay_board:=false   # standalone
```

Tests (`colcon test --packages-select karr_safety`) load the component through its factory, like the container
does, step it through its transitions, and feed fake relay-board messages from a second node in the same process.
