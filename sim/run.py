"""Run the native LQR simulation with an mjviser browser viewer."""
from __future__ import annotations

import argparse
import math
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import RLock
import time

import mujoco
import viser
from mjviser import ViserMujocoScene

from .input import HeldKeyboard
from .native import ROOT, STATES, Simulation
from .web import WebServer


def parse_args() -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--robot", type=Path, default=ROOT / "assets/robot/v1/mjmodel.xml")
  terrain = parser.add_mutually_exclusive_group()
  terrain.add_argument("--arena", type=Path, default=ROOT / "assets/arena/rmuc2027_battlefield_mjcf/model.xml")
  terrain.add_argument("--flat", action="store_true")
  parser.add_argument("--spawn", nargs=3, type=float, metavar=("X", "Y", "Z"))
  parser.add_argument("--library", type=Path)
  parser.add_argument("--host", default="127.0.0.1")
  parser.add_argument("--port", type=int, default=8080)
  parser.add_argument("--frame-rate-hz", type=float, default=30)
  parser.add_argument("--speed", type=float, default=1.0, help="Target simulation speed multiplier relative to real time")
  parser.add_argument("--steps", type=int, help="Stop after this many physics steps")
  parser.add_argument("--pitch", type=float, default=0, help="Initial pitch disturbance in radians")
  parser.add_argument("--spin-rate", type=float, help="Spin target in rad/s (default: 8; negative is clockwise)")
  parser.add_argument("--firmware-start", action="store_true", help="Run original RELAX/recovery startup instead of starting balanced")
  args = parser.parse_args()
  if not 1 <= args.port <= 65535 or not math.isfinite(args.frame_rate_hz) or not 0 < args.frame_rate_hz <= 1000:
    parser.error("Invalid port or frame rate")
  if args.steps is not None and args.steps <= 0:
    parser.error("--steps must be positive")
  if args.spawn is not None and not all(math.isfinite(x) for x in args.spawn):
    parser.error("Spawn coordinates must be finite")
  if args.spin_rate is not None and not math.isfinite(args.spin_rate):
    parser.error("--spin-rate must be finite")
  if not math.isfinite(args.speed) or args.speed <= 0:
    parser.error("--speed must be positive")
  return args


def main() -> None:
  args = parse_args()
  server = web = None
  with Simulation(args.robot, None if args.flat else args.arena, args.spawn, args.library) as sim:
    try:
      initial_spin_rate = sim.info.spin_rate_default if args.spin_rate is None else args.spin_rate
      if abs(initial_spin_rate) > sim.info.spin_rate_limit:
        raise SystemExit(f"--spin-rate must be within +/-{sim.info.spin_rate_limit:g} rad/s")
      sim.reset(args.pitch, start_balanced=not args.firmware_start)
      sim.sync()

      server = viser.ViserServer(host="127.0.0.1", port=0, label="WBR LQR", verbose=False)
      lock = RLock()
      events, keys = SimpleQueue(), SimpleQueue()
      held = HeldKeyboard()
      previous: frozenset[str] = frozenset()
      scene = ViserMujocoScene(server, sim.model, num_envs=1)
      scene.camera_tracking_enabled = True

      with server.gui.add_folder("LQR controls"):
        paused = server.gui.add_checkbox("Paused", initial_value=False)
        enabled = server.gui.add_checkbox("Motors enabled", initial_value=True)
        forward = server.gui.add_slider("Forward (m/s)", min=-1.0, max=1.0, step=0.05, initial_value=0.0)
        yaw = server.gui.add_slider("Yaw (rad/s)", min=-1.5, max=1.5, step=0.05, initial_value=0.0)
        length = server.gui.add_slider("Leg length (m)", min=sim.info.min_length, max=sim.info.max_length,
                                       step=0.001, initial_value=sim.info.home_length)
        spin = server.gui.add_checkbox("Spin mode", initial_value=False)
        spin_rate = server.gui.add_slider("Spin rate (rad/s)", min=-sim.info.spin_rate_limit,
                                          max=sim.info.spin_rate_limit, step=0.5, initial_value=initial_spin_rate)
        for label, name in (("Jump", "jump"), ("Stair mode", "stair"), ("Fly mode", "fly"),
                            ("Reset robot", "reset"), ("Stop motion", "stop")):
          server.gui.add_button(label).on_click(lambda _, ev=name: events.put(ev))
        server.gui.add_markdown(
          "W/S: forward/back; A/D: turn; Q/E/F: height; V: toggle spin; Space: jump; C: stair; "
          "X: stop; P: pause; R: reset; Enter: motors. Spin stays on until toggled off or stopped."
        )
        status = server.gui.add_markdown("Starting simulation")
      scene.create_visualization_gui(camera_distance=2.5, camera_azimuth=90, camera_elevation=15)
      # Spatial tendons are internal linkage helpers; keeping them hidden by default
      # avoids running mjv_updateScene across the entire arena on every frame.
      scene.show_tendons = False
      tendon_cb = scene._simple_flag_checkboxes.get(int(mujoco.mjtVisFlag.mjVIS_TENDON))
      if tendon_cb is not None:
        tendon_cb.value = False

      def refresh() -> None:
        with lock, server.atomic():
          mujoco.mj_forward(sim.model, sim.data)
          scene.update_from_mjdata(sim.data)

      scene.set_refresh_handler(refresh)
      refresh()
      web = WebServer(args.host, args.port, server.get_port(), keys, held.timeout_s)
      print(f"Browser viewer: http://{args.host}:{args.port}", flush=True)

      def apply_keys(current: frozenset[str]) -> None:
        nonlocal previous
        pressed = current - previous
        forward.value = 0.5 * (int("W" in current) - int("S" in current))
        yaw.value = 0.8 * (int("A" in current) - int("D" in current))
        if "Q" in current: length.value = sim.info.min_length
        if "E" in current: length.value = sim.info.home_length
        if "F" in current: length.value = sim.info.max_length
        if "P" in pressed: paused.value = not paused.value
        if "ENTER" in pressed: enabled.value = not enabled.value
        if "V" in pressed: spin.value = not spin.value
        for key, name in (("X", "stop"), ("R", "reset"), ("SPACE", "jump"), ("C", "stair")):
          if key in pressed:
            events.put(name)
        previous = current

      frame_interval = 1.0 / args.frame_rate_hz
      next_frame = time.monotonic()
      last_step_time = next_frame
      fractional_steps = 0.0
      last_status = ""
      t = sim.telemetry()

      while args.steps is None or t.steps < args.steps:
        now = time.monotonic()
        if held.expire(now):
          apply_keys(held.keys)
        while True:
          try:
            if held.receive(keys.get_nowait(), now):
              apply_keys(held.keys)
          except Empty:
            break

        requests: set[str] = set()
        scene_dirty = False
        while True:
          try:
            event = events.get_nowait()
          except Empty:
            break
          if event in ("reset", "stop"):
            held.release(block=True)
            previous = frozenset()
            forward.value = yaw.value = 0.0
            spin.value = False
            requests.clear()
          if event == "reset":
            sim.reset(args.pitch, start_balanced=not args.firmware_start)
            length.value = sim.info.home_length
            enabled.value = True
            last_step_time = now
            fractional_steps = 0.0
            t = sim.telemetry()
            scene_dirty = True
          elif event == "stop":
            sim.cancel_jump()
          elif event in ("jump", "stair", "fly"):
            requests.add(event)

        sim.set_modes(spin.value, "jump" in requests, "stair" in requests, "fly" in requests)
        if paused.value:
          last_step_time = now
        else:
          dt = min(max(0.0, now - last_step_time), 0.05) * args.speed
          last_step_time = now
          fractional_steps += dt / sim.info.timestep
          steps = int(fractional_steps)
          fractional_steps -= steps
          if args.steps is not None:
            steps = min(steps, args.steps - t.steps)
          if steps:
            sim.step(steps, 0.0 if spin.value else forward.value,
                     spin_rate.value if spin.value else yaw.value, length.value, enabled.value)
            t = sim.telemetry()
            scene_dirty = True

        if scene_dirty:
          needs_full = scene._any_decor_visible() or (
            scene.perturbation is not None and bool(scene.perturbation.pert.active)
          )
          with lock:
            sim.sync(full=needs_full)
            with server.atomic():
              scene.update_from_mjdata(sim.data)

        state = "PREPARE" if sim.jump_preparing() else (STATES[t.state] if 0 <= t.state < len(STATES) else str(t.state))
        contacts = sim.wheel_contacts()
        wheels = ("L" if contacts & 1 else "-") + ("R" if contacts & 2 else "-")
        status_text = (
          f"t={t.time:.2f}s | {state} | yaw={t.yaw:+.2f} rad | pitch={t.pitch:+.3f} rad | speed={t.speed:+.2f} m/s  \n"
          f"leg L/R={t.left_length:.3f}/{t.right_length:.3f} m | wheels={wheels} | non-wheel contacts={t.nonwheel_contact_steps}"
        )
        if status_text != last_status:
          status.content = status_text
          last_status = status_text

        next_frame += frame_interval
        now = time.monotonic()
        if next_frame < now - frame_interval:
          next_frame = now
        time.sleep(max(0, next_frame - now))
    except KeyboardInterrupt:
      pass
    finally:
      if web: web.close()
      if server: server.stop()


if __name__ == "__main__":
  main()
