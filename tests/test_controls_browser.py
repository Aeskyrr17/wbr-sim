"""End-to-end keyboard and GUI motion checks against the local Viser server.

Run with the same Python environment as `python -m sim.run`. Viser's wire
format is pinned by requirements.txt; C++-only builds do not require Python.
"""
import asyncio
import json
from pathlib import Path
import re
import socket
import subprocess
import sys
import time
import urllib.request

import msgspec
import viser
from websockets.asyncio.client import connect
import zstandard


ROOT = Path(__file__).resolve().parents[1]
STATUS = re.compile(r"t=([\d.]+)s \| (\w+) \| yaw=([+-]?[\d.]+) rad.*?wheels=([L-][R-])", re.S)


async def check_viewer(port):
  url = f"ws://127.0.0.1:{port}"
  async with connect(url + "/viewer", subprotocols=["viser-v" + viser.__version__],
                     proxy=None, max_size=None) as view, connect(url + "/keyboard", proxy=None) as keys:
    await keys.recv()  # keyboard handshake
    # Viser activates GUI callbacks after the viewer's first camera message.
    await view.send(msgspec.msgpack.encode({
      "type": "ViewerCameraMessage", "wxyz": [1.0, 0.0, 0.0, 0.0],
      "position": [0.0, 0.0, 2.0], "fov": 1.0, "near": 0.01, "far": 1000.0,
      "image_height": 720, "image_width": 1280,
      "look_at": [0.0, 0.0, 0.0], "up_direction": [0.0, 0.0, 1.0],
    }))
    controls = {}
    decompressor = zstandard.ZstdDecompressor()

    async def observe(predicate):
      seen = {}
      async def receive():
        while True:
          frame = await view.recv()
          size = int.from_bytes(frame[:8], "little")
          compressed_size = int.from_bytes(frame[8:16], "little")
          payload = decompressor.decompress(frame[16:16 + compressed_size], max_output_size=size)
          for message in msgspec.msgpack.decode(payload)["messages"]:
            if message.get("type") in ("GuiButtonMessage", "GuiCheckboxMessage", "GuiSliderMessage"):
              controls[message["props"]["label"]] = message["uuid"]
            if message.get("type") == "GuiUpdateMessage":
              match = STATUS.search(message.get("updates", {}).get("_markdown", ""))
              if match:
                state = (float(match[1]), match[2], float(match[3]), match[4])
                seen[state[1]] = (state[0], state[3])
                if predicate(state):
                  return state
      try:
        return await asyncio.wait_for(receive(), timeout=15)
      except TimeoutError as exc:
        raise AssertionError(f"Timed out waiting for viewer state; last seen: {seen}") from exc

    async def tap(key):
      for held in ([key], []):
        await keys.send(json.dumps({"keys": held}))
        await keys.recv()

    async def update(label, value):
      await view.send(msgspec.msgpack.encode({"type": "GuiUpdateMessage", "uuid": controls[label],
                                              "updates": {"value": value}}))

    await observe(lambda s: s[1] == "NORMAL" and s[0] >= 1)
    await tap("SPACE")
    airborne = await observe(lambda s: s[1] == "JUMP" and s[3] == "--")
    landed = await observe(lambda s: s[1] == "NORMAL" and s[3] == "LR" and s[0] > airborne[0])
    print(f"Space jumped and landed: airborne at t={airborne[0]:.2f}s")
    await observe(lambda s: s[1] == "NORMAL" and s[0] >= landed[0] + 1.5)
    await update("Jump", True)
    airborne = await observe(lambda s: s[1] == "JUMP" and s[3] == "--")
    landed = await observe(lambda s: s[1] == "NORMAL" and s[3] == "LR" and s[0] > airborne[0])
    print(f"Jump button lifted both wheels: t={airborne[0]:.2f}s")
    await observe(lambda s: s[1] == "NORMAL" and s[0] >= landed[0] + 1.5)

    # Releasing V must leave spin latched with a nonzero default rate.
    await tap("V")
    running = await observe(lambda s: s[1] == "SPIN" and s[2] > 5)
    assert "Spin mode" in controls and "Spin rate (rad/s)" in controls
    print(f"V started spin: yaw={running[2]:.2f} rad")

    await tap("X")
    stopping = await observe(lambda s: s[1] == "NORMAL" and s[0] > running[0])
    settled = await observe(lambda s: s[1] == "NORMAL" and s[0] >= stopping[0] + 3)
    later = await observe(lambda s: s[1] == "NORMAL" and s[0] >= settled[0] + 1)
    assert abs(later[2] - settled[2]) < 0.3, "X did not stop spin"
    print(f"X stopped spin: yaw drift={later[2] - settled[2]:.2f} rad")

    # The checkbox and signed slider must drive the same controller path.
    await update("Spin rate (rad/s)", -8.0)
    await update("Spin mode", True)
    reverse = await observe(lambda s: s[1] == "SPIN" and s[2] < later[2] - 5)
    print(f"Checkbox started reverse spin: yaw={reverse[2]:.2f} rad")
    await update("Spin mode", False)
    await observe(lambda s: s[1] == "NORMAL" and s[0] > reverse[0])
    print("Checkbox exited spin")


def main():
  with socket.socket() as sock:
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
  process = subprocess.Popen([sys.executable, "-m", "sim.run", "--flat", "--port", str(port)],
                             cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
  try:
    deadline = time.monotonic() + 20
    while True:
      try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/keyboard-config", timeout=1):
          break
      except OSError:
        if process.poll() is not None or time.monotonic() > deadline:
          raise RuntimeError("Viewer failed to start")
        time.sleep(0.1)
    asyncio.run(check_viewer(port))
  finally:
    process.terminate()
    process.wait(timeout=10)


if __name__ == "__main__":
  main()
