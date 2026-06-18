# ros-line-follower-drone — Autopilot-agnostic line-following drone (ROS 2 + PX4/Gazebo SITL)

> Self-contained design + implementation spec for a Claude Code agent (or the author) to build this
> blog demo end-to-end. Fourth-and-a-half sibling in the demo-blog portfolio alongside
> `agentic-trading-lab`, `private-perception-node`, `fingerspell-chat`, and `zybo-bnn-lab`.
> First robotics/control demo in the set. Edge / honest-labeling DNA. **No hardware, no budget — pure SITL.**

---

## 1. Mission

Write a **generic ROS 2 node set** that flies a **simulated drone following a line** — a white ground
plane with a red marker stripe acting as a "road" — using a downward camera, classic computer vision, and
offboard velocity control. The headline claim: the **same perception+control code is portable across
PX4/ArduPilot drones** (within stated limits), demonstrated by swapping the simulated autopilot without
touching the control logic.

Blog narrative: *"I wrote drone-following software I don't have a drone for — and flew it anyway, in sim,
in a way that would port to a real PX4/ArduPilot vehicle."* Told honestly (sim ≠ real; "generic" is scoped).

**Primary deliverable:** a running Gazebo SITL demo where the drone tracks the red line, plus a short
eval (tracking error, % of path completed) and a recording/screenshots for the post.

---

## 2. Environment (no vehicle hardware — everything is simulated)

- **Dev machine:** Linux (Ubuntu 22.04 recommended for ROS 2 Humble). On Windows, run via **WSL2 Ubuntu**
  or a Docker container — Gazebo + PX4 SITL are happiest on native Linux. (The author's PC is Windows 11;
  default to WSL2 Ubuntu 22.04 unless they prefer a dedicated Linux box.)
- **No drone, no camera, no flight controller.** The autopilot runs as a SITL process; the camera is a
  simulated Gazebo sensor. Zero cost.

---

## 3. Hard constraints & honest-labeling rules (do not relitigate)

1. **"Generic" is scoped, and the post must say so.** Portable across **PX4/ArduPilot vehicles that expose
   the ROS 2 offboard interface and carry a downward camera** — NOT literally any drone (closed stacks like
   DJI are out). The genericity is the abstraction layer (§7), not magic.
2. **Sim ≠ real — disclose the gap.** The hard part of sim-to-real is **localization**, not control:
   line-following indoors without GPS needs **optical-flow / VIO** on real hardware. Gazebo gives pose for
   free. The post must name this gap rather than imply trivial sim-to-real.
3. **Perception is classic CV, not an LLM.** OpenCV does the line detection. Any LLM layer (Phase 2) is
   high-level command only ("follow the line to the junction") — it must never do raw perception.
4. **Real measurements only.** Tracking-error / completion metrics come from actual sim runs, not invented.
5. **Reproducibility.** Pin versions (§5); record exact launch commands; one-command bring-up if possible.

---

## 4. Architecture overview

```
┌─────────────────────────── Gazebo (Harmonic) ───────────────────────────┐
│  World: white ground plane + red line texture                            │
│  Model: quadrotor (x500) + DOWNWARD camera sensor                        │
└───────────────┬──────────────────────────────────────────┬──────────────┘
                │ image (ros_gz_image bridge)               │ physics
                ▼                                           ▼
        ┌───────────────┐    line error (lateral+heading)  ┌──────────────┐
        │ perception     │ ───────────────────────────────►│ control      │
        │ (OpenCV: HSV   │                                  │ (PID → vel   │
        │  red threshold,│                                  │  setpoint)   │
        │  line fit)     │                                  └──────┬───────┘
        └───────────────┘                                          │ generic VelocityCommand
                                                                   ▼
                                                    ┌──────────────────────────┐
                                                    │ autopilot adapter         │
                                                    │  PX4  → px4_msgs (DDS)     │
                                                    │  ArduPilot → MAVROS        │
                                                    └──────────┬────────────────┘
                                                               ▼
                                              ┌────────────────────────────────┐
                                              │ Autopilot SITL (PX4 / ArduPilot)│
                                              └────────────────────────────────┘
                          ▲ uXRCE-DDS agent (PX4)  /  MAVROS (ArduPilot)
```

Three custom nodes + one adapter. The adapter is what makes the upper nodes autopilot-agnostic.

---

## 5. Toolchain & pinned versions

| Component        | Choice / version                              | Role                                  |
|------------------|-----------------------------------------------|---------------------------------------|
| ROS 2            | **Humble**                                    | our nodes                             |
| Autopilot (MVP)  | **PX4** (v1.16+ / main)                        | SITL flight stack                     |
| Bridge           | **uXRCE-DDS** (Micro XRCE-DDS Agent + Client)  | PX4 uORB ↔ ROS 2 topics               |
| Messages         | **px4_msgs**                                   | PX4 ROS 2 message defs                |
| Simulator        | **Gazebo Harmonic**                            | physics + camera + world              |
| Image bridge     | **ros_gz_image**                               | Gazebo camera → `sensor_msgs/Image`   |
| CV               | **OpenCV** + **cv_bridge**                      | red-line detection                    |
| Alt. autopilot   | **ArduPilot SITL** + **MAVROS** (Phase 2)      | proves the genericity claim           |
| GCS (optional)   | **QGroundControl**                             | visual sanity / manual override       |

> PX4 requires `OffboardControlMode` streamed **≥ 2 Hz** before it will arm/enter offboard, and it drops
> out of offboard if the rate falls below ~2 Hz. The control node must publish steadily.

---

## 6. The simulation world (the "paper with a red stripe")

- A **ground plane** with a texture that is **white with a red line** (straight first; then a gentle curve;
  then a corner for a harder run). Model it as an SDF world or a textured plane model.
- A **quadrotor with a downward-facing camera.** Start from a PX4 Gazebo model that has a camera
  (e.g. `x500_mono_cam`) and orient/add a **downward** camera if the stock one faces forward.
- Keep the first world dead-simple (straight red line on white) so the CV threshold is unambiguous; add
  difficulty (curves, lighting variation, gaps in the line) as later milestones.

---

## 7. Genericity strategy (the crux of the demo)

Upper nodes (perception, control) are **autopilot-agnostic**: they emit/consume neutral ROS 2 types
(image in, a generic `VelocityCommand` out). A thin **adapter** translates `VelocityCommand` to the
concrete autopilot interface:

- **PX4 path:** publish `px4_msgs/OffboardControlMode` + `px4_msgs/TrajectorySetpoint` (velocity fields set,
  position NaN) over uXRCE-DDS; arm + set offboard via `px4_msgs/VehicleCommand`.
- **ArduPilot path:** publish `geometry_msgs/Twist` to MAVROS `setpoint_velocity/cmd_vel`, set GUIDED mode.

Swapping autopilots = swapping the adapter, not the control logic. Optionally adopt an existing
autopilot-agnostic layer (`autopilot_interface` / *aerial-autonomy-stack*) instead of hand-rolling the
adapter — evaluate during build. **This swap, demonstrated on camera, IS the blog's proof of "generic."**

---

## 8. Node design (target packages)

```
ros-line-follower-drone/
└── ros2_ws/src/
    ├── lf_perception/      # OpenCV node: image → LineError{lateral_offset, heading_error, line_found}
    ├── lf_control/         # PID node: LineError → generic VelocityCommand{vx, vy, yaw_rate, vz}
    ├── lf_autopilot_px4/   # adapter: VelocityCommand → px4_msgs (DDS) + arm/offboard manager
    ├── lf_autopilot_ardupilot/  # adapter: VelocityCommand → MAVROS (Phase 2)
    ├── lf_msgs/            # LineError, VelocityCommand message defs
    └── lf_bringup/         # launch files + world + params (one-command bring-up)
```

- **lf_perception:** subscribe camera image → HSV → red mask → fit a line (e.g. `cv2.fitLine` on the mask
  or moments/centroid per image row) → publish `LineError` (lateral offset of line from image center,
  heading/angle of the line, and a `line_found` flag for the lost-line case).
- **lf_control:** PID on lateral offset → `vy` (or yaw_rate); constant forward `vx`; altitude hold via `vz`
  or a fixed-Z setpoint. Define behavior when `line_found == false` (hover / slow search — DON'T fly blind).
- **lf_autopilot_px4:** owns the offboard handshake (stream OffboardControlMode ≥2 Hz, arm, switch to
  offboard, then relay velocity setpoints). Handles NED frame conversion from body-relative commands.

---

## 9. Control & offboard details

- **Setpoint type:** velocity. For PX4, `TrajectorySetpoint` velocity is in **NED local frame** — convert
  the body-relative "forward + lateral correction" into NED using current yaw (`vehicle_local_position` /
  `vehicle_attitude`). Keep altitude via a fixed Z position or `vz=0` hold.
- **Offboard lifecycle:** pre-stream OffboardControlMode → arm → set offboard → fly. Never let the publish
  rate drop below ~2 Hz (PX4 will bail out of offboard).
- **Safety/robustness:** geofence the sim run; on `line_found == false` for N frames, hover and stop forward
  motion; cap velocities. These also become honest talking points in the post.

---

## 10. Setup & run (MVP, PX4 path)

High-level (pin exact commands during build):
1. Install **ROS 2 Humble**, **Gazebo Harmonic**, **px4_msgs**, **ros_gz** bridges, **OpenCV/cv_bridge**.
2. Clone + build **PX4-Autopilot**; build the **Micro XRCE-DDS Agent**.
3. Launch order: `MicroXRCEAgent udp4 -p 8888` → PX4 SITL with the chosen Gazebo world/model →
   `ros2 launch lf_bringup demo.launch.py` (image bridge + perception + control + px4 adapter).
4. Watch the drone arm, take off to a hold altitude, and track the red line. Inspect the camera +
   line-overlay in `rqt_image_view`.

> Document the one-command bring-up in `lf_bringup` so a reader can reproduce it.

---

## 11. Evals / metrics (AI-200 study tie-in)

Capture per run, over the same world:
- **Cross-track error** (mean / max lateral distance from the line), in pixels and/or meters.
- **Path completion %** (how far along the line before losing it / drifting out).
- **Time-to-complete** and **% of frames with `line_found`**.
Export to CSV + a plot for the post. This is the "honest measurement" centerpiece, mirroring the eval
discipline in the other demos.

---

## 12. Blog post structure

1. **Hook** — "I wrote line-following software for a drone I don't own, and flew it anyway."
2. **Primer** — ROS 2, SITL, offboard control, and what "autopilot-agnostic" means.
3. **The honest asterisks** — sim ≠ real (localization gap), "generic" is scoped (§3).
4. **The world** — the white-plane-with-red-stripe and the downward camera.
5. **The pipeline** — perception (OpenCV) → control (PID) → adapter → autopilot.
6. **The genericity proof** — swap PX4 ↔ ArduPilot adapter, same control code, still flies.
7. **Results** — cross-track error + completion metrics, with the overlay video.
8. **What's next** — sim-to-real path (VIO/optical-flow) + optional LLM high-level commands.

---

## 13. Phase 2 (stretch)

- **ArduPilot adapter** via MAVROS — actually run the swap to substantiate the "generic" claim on camera.
- **LLM high-level layer** — natural-language goals ("follow the line until the junction, then stop")
  mapped to behavior states. LLM commands behaviors; it does NOT touch perception (§3).
- **Sim-to-real notes** — write up what real hardware would need (downward camera, optical-flow/VIO,
  GPS-denied position hold, safety) WITHOUT claiming it was done.

---

## 14. Risks / validation checklist (resolve early)

- [ ] **Gazebo on Windows:** confirm WSL2 (or Docker) runs Gazebo Harmonic + PX4 SITL acceptably; else use
      a native Linux box. Decide the dev environment before writing nodes.
- [ ] **Downward camera:** verify the chosen PX4 Gazebo model exposes a downward camera (or add one) and
      that `ros_gz_image` bridges it to a ROS 2 topic.
- [ ] **NED frame conversion:** body-relative commands → NED for PX4 is the easiest place to get the drone
      flying sideways; test on a straight line first.
- [ ] **Offboard rate:** ensure ≥2 Hz OffboardControlMode streaming or PX4 silently refuses offboard.
- [ ] **Red threshold robustness:** validate the HSV mask against the world's lighting before adding curves.

---

## 15. References

- PX4 ROS 2 User Guide (uXRCE-DDS): https://docs.px4.io/main/en/ros2/user_guide
- PX4 ROS 2 Offboard Control Example: https://docs.px4.io/main/en/ros2/offboard_control
- PX4 Simulation (Gazebo SITL): https://docs.px4.io/main/en/simulation/
- uXRCE-DDS (PX4-ROS 2 bridge): https://docs.px4.io/main/en/middleware/uxrce_dds
- MAVROS vs DDS/ROS bridge (ArduPilot): https://discuss.ardupilot.org/t/mavros-vs-dds-ros-bridge-updates/110878
- aerial-autonomy-stack — autopilot-agnostic ROS 2 framework (arXiv): https://arxiv.org/html/2602.07264v1
