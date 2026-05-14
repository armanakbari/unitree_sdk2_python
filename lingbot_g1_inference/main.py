"""Main inference loop: cloud LingBot-VA policy → G1 arms + grippers.

Pipeline:
  1. DDS setup, switch motion mode to 'ai' if needed.
  2. Start arm + gripper controller threads.
  3. Start camera client.
  4. Connect to cloud WebSocket server.
  5. Send reset({prompt}).
  6. Loop:
       a. Capture obs, send infer({obs, prompt}) → action [16, 2, 16].
       b. Pipelining: kick off the *next* infer in a background thread as
          soon as we have keyframes ready (after the first half of execution).
       c. Iterate frames × sub_steps, dispatch targets to controllers at 30 Hz.
       d. Every 4 sub-steps snap a keyframe (8 per chunk).
       e. Send compute_kv_cache to update server's KV cache with reality.
       f. Wait for the next-chunk inference, repeat.

Usage:
    python -m lingbot_g1_inference.main \\
        --iface enp0s31f6 \\
        --server-host 1.2.3.4 \\
        --server-port 29056 \\
        --prompt "pick up the pink object and place it on the blue cross mark"
"""

import argparse
import logging
import sys
import threading
import time
from queue import Queue, Empty

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize

from .arm_controller import ArmController, INIT_POSE_READY
from .gripper_controller import GripperController, GRIPPER_MIN, GRIPPER_MAX
from .camera_client import CameraClient
from .policy_client import PolicyClient


logging.basicConfig(level=logging.INFO,
                    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
log = logging.getLogger("lingbot_g1.main")


# Cadence:
#   frame_chunk_size = 2 latent frames per chunk
#   action_per_frame = 16 sub-steps per latent frame  → 32 sub-steps per chunk
#   sub-step rate    = ~30 Hz (33.3 ms each)
#   capture cadence  = every 4 sub-steps → 8 keyframes per chunk
CAPTURE_EVERY = 4
FRAME_CHUNK = 2
SUBSTEPS_PER_FRAME = 16


def log_chunk_summary(chunk_id, action):
    """One-line summary of the per-joint range for a chunk so we can see what
    the model is asking for before it streams to the robot."""
    arm = action[:14]   # 14 arm joints
    grip = action[14:]  # 2 grippers
    arm_min = arm.min(axis=(1, 2))
    arm_max = arm.max(axis=(1, 2))
    log.info(f"[chunk {chunk_id}] arm joint ranges (rad):")
    joint_names = [
        "L_pitch", "L_roll ", "L_yaw  ", "L_elbow", "L_wrR  ", "L_wrP  ", "L_wrY  ",
        "R_pitch", "R_roll ", "R_yaw  ", "R_elbow", "R_wrR  ", "R_wrP  ", "R_wrY  ",
    ]
    for i, name in enumerate(joint_names):
        log.info(f"   {name}  min={arm_min[i]:+.3f}  max={arm_max[i]:+.3f}")
    log.info(f"[chunk {chunk_id}] gripper L: [{grip[0].min():.2f}, {grip[0].max():.2f}] "
             f"R: [{grip[1].min():.2f}, {grip[1].max():.2f}]")


def execute_chunk(action, arm_ctrl, grip_ctrl, cam_client, prompt, is_first_chunk,
                  substep_dt=1.0 / 30.0, verbose_substeps=True):
    """Dispatch one [16, 2, 16] action chunk to arms+grippers at 30 Hz.

    Returns list of 8 keyframe observations (camera-only payload, no prompt)
    plus the action tensor that was actually executed (for compute_kv_cache).

    For the first chunk only, skip frame 0's sub-steps (the model treats
    them as 'observe the start position').
    """
    assert action.shape == (16, FRAME_CHUNK, SUBSTEPS_PER_FRAME), \
        f"Unexpected action shape {action.shape}"

    keyframes = []
    start_frame = 1 if is_first_chunk else 0

    for t in range(start_frame, FRAME_CHUNK):
        for f in range(SUBSTEPS_PER_FRAME):
            tic = time.time()

            cmd = action[:, t, f]
            arm_q = cmd[:14].astype(np.float64)
            l_grip = float(np.clip(cmd[14], GRIPPER_MIN, GRIPPER_MAX))
            r_grip = float(np.clip(cmd[15], GRIPPER_MIN, GRIPPER_MAX))

            if verbose_substeps:
                # Pretty-print the target the controller will see this tick.
                # Format: L_arm(7 floats) | R_arm(7 floats) | L_grip R_grip
                l_arm_str = " ".join(f"{x:+.3f}" for x in arm_q[:7])
                r_arm_str = " ".join(f"{x:+.3f}" for x in arm_q[7:])
                log.info(f"  t={t} f={f:2d} | L=[{l_arm_str}] R=[{r_arm_str}] "
                         f"| g=({l_grip:.2f},{r_grip:.2f})")

            arm_ctrl.set_arm_target(arm_q)
            grip_ctrl.set_targets(l_grip, r_grip)

            # Snap a keyframe every CAPTURE_EVERY sub-steps (offset by 3 so the
            # capture happens late in the window after motion settles a bit).
            if (f + 1) % CAPTURE_EVERY == 0:
                try:
                    kf = cam_client.get_obs(prompt)
                    # KV-cache update wants just the images; drop the prompt key.
                    keyframes.append({k: v for k, v in kf.items() if k != "task"})
                except Exception as e:
                    log.warning(f"Camera capture failed at frame={t} sub={f}: {e}")

            elapsed = time.time() - tic
            sleep = substep_dt - elapsed
            if sleep > 0:
                time.sleep(sleep)

    return keyframes


def _async_infer(policy: PolicyClient, payload: dict, out_queue: Queue):
    """Run infer() in a background thread and push the result to a queue."""
    try:
        result = policy.infer(payload)
        out_queue.put(("ok", result))
    except Exception as e:
        out_queue.put(("err", e))


def run(args):
    log.info(f"Initializing DDS on {args.iface}")
    ChannelFactoryInitialize(0, args.iface)

    log.info("Starting ArmController")
    # Use a low velocity limit for the init move; we raise it once we're
    # at the ready pose and about to start streaming model actions.
    arm = ArmController(publish_hz=50.0, velocity_limit=args.init_velocity_limit)
    arm.start()

    log.info("Starting GripperController")
    grip = GripperController(publish_hz=200.0)
    grip.start()

    log.info("Starting CameraClient")
    cam = CameraClient(host=args.image_server)

    # -------- Initialization: slowly move to the ready pose --------
    if not args.skip_init:
        log.info(f"Moving arms to ready pose over {args.init_duration:.1f}s "
                 f"(velocity_limit={args.init_velocity_limit} rad/s)")
        arm.move_to_pose(INIT_POSE_READY,
                         duration=args.init_duration,
                         velocity_limit=args.init_velocity_limit)
        log.info(f"Opening grippers over {args.init_duration:.1f}s")
        grip.move_to_targets(args.init_gripper_left,
                             args.init_gripper_right,
                             duration=args.init_duration)
        log.info("Init complete.")

        # Raise the velocity limit NOW (before standby) so the arm can fully
        # settle at INIT_POSE_READY. Otherwise it stays clamped at
        # init_velocity_limit through the standby pause, and when Enter is
        # pressed the suddenly-raised clamp lets it lurch to the target.
        log.info(f"Raising velocity limit to {args.velocity_limit} rad/s "
                 f"so the arm can settle before standby")
        arm.set_velocity_limit(args.velocity_limit)
        # Give the arm a moment to finish settling at the target pose
        time.sleep(args.settle_duration)
        log.info("Arms settled at ready pose.")

    # -------- Standby: hold the ready pose until the user starts the policy --------
    # Arm + gripper publish threads keep streaming the current target, so the
    # robot stays locked in place while we wait. The policy server isn't
    # contacted until Enter is pressed — that way the operator can position
    # the workspace and confirm everything is safe before motion starts.
    if not args.auto_start:
        log.info("===============================================================")
        log.info("STANDBY: arms locked at ready pose.")
        log.info("Set up the scene (place pink object, blue cross mark, etc.)")
        log.info("Press [Enter] to connect to the policy server and start.")
        log.info("Press [Ctrl+C] at any time to abort safely.")
        log.info("===============================================================")
        try:
            input("")
        except EOFError:
            log.info("EOF on stdin — proceeding without prompt")

    log.info(f"Connecting to policy server ws://{args.server_host}:{args.server_port}")
    policy = PolicyClient(host=args.server_host, port=args.server_port)
    log.info(f"Server metadata: {policy.get_server_metadata()}")

    try:
        log.info(f"Reset with prompt: {args.prompt!r}")
        policy.reset(args.prompt)

        chunk_id = 0
        # Synchronous first call (no pipelining for the first chunk; we need
        # the model output before we can execute anything)
        obs = cam.get_obs(args.prompt)
        log.info(f"[chunk {chunk_id}] sending initial obs")
        result = policy.infer({
            "obs": obs,
            "prompt": args.prompt,
            "video_guidance_scale": args.video_guidance,
            "action_guidance_scale": args.action_guidance,
        })
        action = result["action"]
        log.info(f"[chunk {chunk_id}] got action {action.shape}")
        log_chunk_summary(chunk_id, action)

        while chunk_id < args.max_chunks:
            # Kick off the KV-cache update for THIS chunk in a thread so the
            # next inference can start immediately after.
            keyframes = execute_chunk(action, arm, grip, cam, args.prompt,
                                      is_first_chunk=(chunk_id == 0),
                                      substep_dt=1.0 / args.substep_hz,
                                      verbose_substeps=not args.quiet_substeps)

            # Hand the just-executed action and keyframes back to the server
            # so it can replace its predictions with reality.
            kv_q = Queue()
            kv_payload = {
                "obs": keyframes,
                "compute_kv_cache": True,
                "state": action,
            }
            kv_thread = threading.Thread(target=_async_infer,
                                         args=(policy, kv_payload, kv_q),
                                         daemon=True)
            kv_thread.start()
            kv_status, kv_result = kv_q.get()  # synchronous for now
            if kv_status == "err":
                raise kv_result

            chunk_id += 1
            if chunk_id >= args.max_chunks:
                break

            # Request next chunk. Note: after the first chunk, the model
            # uses its KV cache as context — the obs field isn't strictly
            # needed for autoregression but we send a fresh capture in case
            # the server uses it for sanity logging.
            log.info(f"[chunk {chunk_id}] requesting next action")
            obs = cam.get_obs(args.prompt)
            result = policy.infer({
                "obs": obs,
                "prompt": args.prompt,
                "video_guidance_scale": args.video_guidance,
                "action_guidance_scale": args.action_guidance,
            })
            action = result["action"]
            log.info(f"[chunk {chunk_id}] got action {action.shape}")
            log_chunk_summary(chunk_id, action)

    finally:
        log.info("Shutting down — releasing arm_sdk")
        try:
            arm.disable_arm_sdk()
        except Exception as e:
            log.warning(f"disable_arm_sdk failed: {e}")
        arm.stop()
        grip.stop()
        cam.close()
        policy.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--iface", required=True, help="Network interface to robot, e.g. enp0s31f6")
    p.add_argument("--server-host", required=True, help="Cloud GPU server hostname or IP")
    p.add_argument("--server-port", type=int, default=29056, help="Cloud server WebSocket port")
    p.add_argument("--image-server", default="192.168.123.164",
                   help="G1 PC2 image-server host (default 192.168.123.164)")
    p.add_argument("--prompt", default="pick up the pink object and place it on the blue cross mark")
    p.add_argument("--max-chunks", type=int, default=20,
                   help="How many action chunks to execute before stopping")
    p.add_argument("--video-guidance", type=float, default=5.0)
    p.add_argument("--action-guidance", type=float, default=1.0)

    # ---- Safety / motion limits ----
    p.add_argument("--init-velocity-limit", type=float, default=2.0,
                   help="rad/s velocity cap during slow init move (default 2.0)")
    p.add_argument("--velocity-limit", type=float, default=8.0,
                   help="rad/s velocity cap during model-driven motion (default 8.0; "
                        "lower = safer/slower; was 20.0 in earlier versions)")
    p.add_argument("--init-duration", type=float, default=5.0,
                   help="Seconds to take moving from current pose to ready pose")
    p.add_argument("--settle-duration", type=float, default=2.0,
                   help="Seconds to wait after init move so the arm settles at "
                        "the target pose before entering standby (default 2.0)")
    p.add_argument("--init-gripper-left", type=float, default=5.0,
                   help="Starting gripper position 0..5.4 (default 5.0 ≈ open)")
    p.add_argument("--init-gripper-right", type=float, default=5.0,
                   help="Starting gripper position 0..5.4 (default 5.0 ≈ open)")
    p.add_argument("--skip-init", action="store_true",
                   help="Skip the slow move-to-ready-pose step (not recommended)")
    p.add_argument("--substep-hz", type=float, default=30.0,
                   help="Action sub-step dispatch rate (default 30 Hz). Lower this "
                        "to slow down the whole chunk if motion still looks too fast.")
    p.add_argument("--quiet-substeps", action="store_true",
                   help="Suppress per-substep target printing (only chunk summaries).")
    p.add_argument("--auto-start", action="store_true",
                   help="Skip the post-init Enter prompt and start inference immediately.")
    args = p.parse_args()

    run(args)


if __name__ == "__main__":
    main()
