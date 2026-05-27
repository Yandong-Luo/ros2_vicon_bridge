# vicon_bridge

ROS 2 bridge that connects to a Vicon Tracker server and republishes configured
subjects as `geometry_msgs/TransformStamped` (and optionally `tf2` broadcasts +
`geometry_msgs/TwistStamped`). Inspired by
[ethz-asl/vicon_bridge](https://github.com/ethz-asl/vicon_bridge) (ROS 1).

## Published topics

For each subject `<name>` listed under `robot_subjects`:

- `/vicon/<name>` — `geometry_msgs/TransformStamped` (pose in `world_frame`)
- `/vicon/<name>/twist` — `geometry_msgs/TwistStamped` (only if `publish_twist: true`)
- `/tf` — broadcast of the same transform (only if `publish_tf: true`)

## Configuration

Edit [config/vicon_bridge.yaml](config/vicon_bridge.yaml) before launching.

### ⚠️ Things you MUST check

1. **`host`** — must point to your Vicon Tracker / mocap workstation.
   Double-check that the IP (and port) in the YAML matches the machine
   actually running Vicon Tracker on your network. If it doesn't, the node
   will log `Failed to connect to Vicon at ...` and no topics will be published.

   ```yaml
   host: "169.254.170.240:801"   # ← change to YOUR mocap workstation's IP
   ```

2. **`robot_subjects`** — the subject names listed here must EXACTLY match
   the subject names defined in the Vicon Tracker software on the mocap
   workstation. If they don't match, the node will connect but produce no
   pose data for that subject.

   ```yaml
   robot_subjects:
     - "go2_body"                # ← must match the subject name in Vicon Tracker
   ```

### Other parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `host` | `127.0.0.1:801` | Vicon Tracker server `ip:port`. |
| `world_frame` | `vicon_world` | Parent frame id used in published transforms. |
| `publish_tf` | `true` | Also broadcast the transform on `/tf`. |
| `publish_twist` | `true` | Publish `TwistStamped` per subject. |
| `vel_frame` | `body` | Twist frame: `body` (default) or `world`. |
| `vel_filter_tau_s` | `0.05` | EMA time constant (seconds) for velocity smoothing. |
| `update_rate_hz` | `200.0` | Polling rate of the Vicon client. Match or exceed Tracker's streaming rate. |
| `robot_subjects` | `[]` | List of full 6-DoF subjects to publish. |
| `point_subjects` | `[]` | List of translation-only subjects (declared in code, not YAML on Humble). |

## Velocity (twist) computation

Vicon Tracker streams only pose, so **this package computes velocity itself**:

- **Linear velocity** — finite difference of position between consecutive
  frames (`(p_t − p_{t−1}) / dt`).
- **Angular velocity** — quaternion-log of the relative rotation
  (`Δq = q_{t−1}⁻¹ ⊗ q_t`), converted to axis–angle and divided by `dt`,
  with hemisphere/shortest-arc handling to avoid sign flips.
- **Smoothing** — both linear and angular velocities are passed through an
  **exponential moving average (EMA)** with time constant `vel_filter_tau_s`
  (`alpha = dt / (tau + dt)`). Larger `tau` → smoother but more lag; set
  `vel_filter_tau_s: 0.0` to use a fixed `alpha = 0.3`.
- **Frame** — `vel_frame: body` returns linear velocity rotated into the
  subject's body frame and angular velocity in body axes (typical for
  robot control). `vel_frame: world` returns both in `world_frame`.

Because velocity is derived from differentiated pose plus an EMA, it will
inherently lag the true velocity by roughly `tau` seconds and is sensitive
to Vicon dropouts. Tune `vel_filter_tau_s` and `update_rate_hz` for your
use case.

## Build

From the workspace root (e.g. `~/merge_go2_sdk2ros2/unitree_ros2/example`):

```bash
colcon build --packages-select vicon_bridge
source install/setup.bash
```

## Launch

```bash
ros2 launch vicon_bridge vicon_bridge.launch.py
```

To use a custom parameter file:

```bash
ros2 launch vicon_bridge vicon_bridge.launch.py params:=/path/to/my_params.yaml
```

## Verify it's working

```bash
ros2 topic list | grep vicon
ros2 topic echo /vicon/go2_body
ros2 topic echo /vicon/go2_body/twist
ros2 run tf2_tools view_frames     # should show vicon_world -> go2_body
```

If `/vicon/<name>` is silent:

- Check the node log — `Failed to connect to Vicon at ...` means the `host`
  IP/port is wrong or the mocap workstation isn't reachable.
- Connected but no messages — the `robot_subjects` names don't match what
  Vicon Tracker is streaming (check spelling, case, and that the subject
  is enabled/not occluded in Tracker).
