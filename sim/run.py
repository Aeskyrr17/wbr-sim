"""Run the native LQR simulation with an mjviser browser viewer."""
from __future__ import annotations

import argparse
import math
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import RLock
import time

import viser
from mjviser import ViserMujocoScene

from .input import HeldKeyboard
from .native import ROOT, Simulation
from .web import WebServer


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--robot", type=Path, default=ROOT / "assets/robot/v1/mjmodel.xml")
  terrain = parser.add_mutually_exclusive_group()
  terrain.add_argument("--arena", type=Path, default=ROOT / "assets/arena/rmuc2027_battlefield_mjcf/model.xml")
  terrain.add_argument("--flat", action="store_true")
  parser.add_argument("--spawn", nargs=3, type=float, metavar=("X", "Y", "Z"))
  parser.add_argument("--library", type=Path)
  parser.add_argument("--host", default="127.0.0.1")
  parser.add_argument("--port", type=int, default=8080)
  parser.add_argument("--frame-rate-hz", type=float, default=60)
  parser.add_argument("--steps", type=int, help="Stop after this many physics steps")
  parser.add_argument("--pitch", type=float, default=0, help="Initial pitch disturbance in radians")
  parser.add_argument("--firmware-start", action="store_true", help="Run original RELAX/recovery startup instead of starting balanced")
  args = parser.parse_args()
  if not 1 <= args.port <= 65535 or not math.isfinite(args.frame_rate_hz) or not 0 < args.frame_rate_hz <= 1000:
    parser.error("Invalid port or frame rate")
  if args.steps is not None and args.steps <= 0:
    parser.error("--steps must be positive")
  if args.spawn is not None and not all(math.isfinite(x) for x in args.spawn):
    parser.error("Spawn coordinates must be finite")

  sim = Simulation(args.robot, None if args.flat else args.arena, args.spawn, args.library)
  server = web = None
  try:
    sim.reset(args.pitch, start_balanced=not args.firmware_start)
    sim.sync()
    server = viser.ViserServer(host="127.0.0.1", port=0, label="WBR LQR", verbose=False)
    lock = RLock()
    events, keys = SimpleQueue(), SimpleQueue()
    held = HeldKeyboard()
    previous = frozenset()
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
      jump = server.gui.add_button("Jump")
      stair = server.gui.add_button("Stair mode")
      fly = server.gui.add_button("Fly mode")
      jump.on_click(lambda _: events.put("jump"))
      stair.on_click(lambda _: events.put("stair"))
      fly.on_click(lambda _: events.put("fly"))
      reset = server.gui.add_button("Reset robot")
      stop = server.gui.add_button("Stop motion")
      reset.on_click(lambda _: events.put("reset"))
      stop.on_click(lambda _: events.put("stop"))
      server.gui.add_markdown("W/S: forward/back; A/D: turn; Q/E/F: height; V: spin; Space: jump; C: stair; X: stop; P: pause; R: reset; Enter: motors. Release keys to stop.")
      status = server.gui.add_markdown("Starting simulation")
    scene.create_visualization_gui(camera_distance=2.5, camera_azimuth=90, camera_elevation=15)

    def refresh():
      with lock, server.atomic():
        scene.update_from_mjdata(sim.data)
    scene.set_refresh_handler(refresh)
    refresh()
    web = WebServer(args.host, args.port, server.get_port(), keys, held.timeout_s)
    print(f"Browser viewer: http://{args.host}:{args.port}", flush=True)

    def apply_keys(current):
      nonlocal previous
      pressed = current - previous
      forward.value = 0.5 * (int("W" in current) - int("S" in current))
      yaw.value = 0.8 * (int("A" in current) - int("D" in current))
      if "Q" in current: length.value = sim.info.min_length
      if "E" in current: length.value = sim.info.home_length
      if "F" in current: length.value = sim.info.max_length
      if "X" in pressed: forward.value = yaw.value = 0.0
      if "P" in pressed: paused.value = not paused.value
      if "ENTER" in pressed: enabled.value = not enabled.value
      if "R" in pressed: events.put("reset")
      if "V" in pressed: spin.value = not spin.value
      if "SPACE" in pressed: events.put("jump")
      if "C" in pressed: events.put("stair")
      previous = current

    frame_interval = 1.0 / args.frame_rate_hz
    next_frame = time.monotonic()
    fractional_steps = 0.0
    while args.steps is None or sim.telemetry().steps < args.steps:
      now = time.monotonic()
      if held.expire(now):
        apply_keys(held.keys)
      while True:
        try:
          if held.receive(keys.get_nowait(), now):
            apply_keys(held.keys)
        except Empty:
          break
      requests = set()
      while True:
        try: event = events.get_nowait()
        except Empty: break
        if event in ("reset", "stop"):
          held.release(block=True)
          previous = frozenset()
          forward.value = yaw.value = 0.0
        if event == "reset":
          sim.reset(args.pitch, start_balanced=not args.firmware_start)
          length.value = sim.info.home_length
          enabled.value = True
          spin.value = False
          requests.clear()
        elif event in ("jump", "stair", "fly"):
          requests.add(event)
      sim.set_modes(spin.value, "jump" in requests, "stair" in requests, "fly" in requests)
      if not paused.value:
        fractional_steps += frame_interval / sim.info.timestep
        steps = int(fractional_steps)
        fractional_steps -= steps
        if args.steps is not None: steps = min(steps, args.steps - sim.telemetry().steps)
        if steps: sim.step(steps, forward.value, yaw.value, length.value, enabled.value)
      t = sim.telemetry()
      with lock:
        sim.sync()
        with server.atomic(): scene.update_from_mjdata(sim.data)
      states = ("RELAX", "RECOVER", "FLATTEN", "NEUTRAL", "NORMAL", "OFFGROUND", "SPIN", "GOSTAIR", "JUMP")
      state = states[t.state] if 0 <= t.state < len(states) else str(t.state)
      status.content = (f"t={t.time:.2f}s | {state} | pitch={t.pitch:+.3f} rad | speed={t.speed:+.2f} m/s  \n"
                        f"leg L/R={t.left_length:.3f}/{t.right_length:.3f} m | non-wheel contacts={t.nonwheel_contact_steps}")
      next_frame += frame_interval
      now = time.monotonic()
      if next_frame < now - 0.1: next_frame = now
      time.sleep(max(0, next_frame - now))
  except KeyboardInterrupt:
    pass
  finally:
    if web: web.close()
    if server: server.stop()
    sim.close()


if __name__ == "__main__":
  main()
