"""One public HTTP/WebSocket listener for the unmodified Viser client and keyboard."""

from __future__ import annotations

import asyncio
from functools import lru_cache
import gzip
from itertools import count
import json
import math
from pathlib import Path
from queue import SimpleQueue
from threading import Thread
import time
from urllib.parse import urlsplit

import viser
from websockets.asyncio.client import connect
from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Response

from .input import HEARTBEATS_PER_TIMEOUT, KEY_CODES, KeyEvent
BARREL_CAMERA_FOVY_DEG = 60.0


class WebServer:
  def __init__(
    self, host: str, port: int, viser_port: int, events: SimpleQueue[KeyEvent], timeout_s: float,
  ) -> None:
    self._viser_url = f"ws://127.0.0.1:{viser_port}"
    self._events = events
    self.first_person = False
    self._clients = count()
    self._config = json.dumps({
      "keys": KEY_CODES, "heartbeat_ms": timeout_s * 1000 / HEARTBEATS_PER_TIMEOUT,
      "mouse_fovy_rad": math.radians(BARREL_CAMERA_FOVY_DEG),
    }).encode()
    self._server = None
    self._loop = asyncio.new_event_loop()
    self._thread = Thread(target=self._loop.run_forever, name="wbr-browser", daemon=True)
    self._thread.start()
    startup = asyncio.run_coroutine_threadsafe(self._start(host, port), self._loop)
    try:
      startup.result(timeout=10)
    except Exception:
      startup.cancel()
      self.close()
      raise

  async def _start(self, host: str, port: int) -> None:
    try:
      self._server = await serve(
        self._connection, host, port, process_request=self._http,
        select_subprotocol=lambda _, offered: next((p for p in offered if p.startswith("viser-v")), None),
        compression=None, max_size=50 * 1024 * 1024, close_timeout=1,
      )
    except OSError as exc:
      raise OSError(f"Port {port} is unavailable; choose another --port to forward") from exc

  @lru_cache(maxsize=8)
  def _content(self, path: str, compressed: bool) -> tuple[bytes, str]:
    frontend = Path(__file__).with_name("web")
    if path == "/":
      body, content_type = (frontend / "index.html").read_bytes(), "text/html"
    elif path == "/keyboard.js":
      body, content_type = (frontend / "keyboard.js").read_bytes(), "text/javascript"
    elif path == "/keyboard-config":
      body, content_type = self._config, "application/json"
    else:
      # The installed Viser distribution bundles its complete client in this
      # file. Serve its original bytes rather than patching generated assets.
      body = (Path(viser.__file__).parent / "client/build/index.html").read_bytes()
      content_type = "text/html"
    return (gzip.compress(body) if compressed else body), content_type

  def _http(self, connection, request) -> Response | None:
    if request.headers.get("Upgrade", "").lower() == "websocket":
      return None
    path = urlsplit(request.path).path.rstrip("/") or "/"
    if path not in ("/", "/viewer", "/keyboard.js", "/keyboard-config"):
      return connection.respond(404, "Not found\n")
    compressed = "gzip" in request.headers.get("Accept-Encoding", "")
    body, content_type = self._content(path, compressed)
    headers = Headers({
      "Content-Type": content_type, "Content-Length": str(len(body)), "Cache-Control": "no-store",
    })
    if compressed:
      headers["Content-Encoding"] = "gzip"
    return Response(200, "OK", headers, body)

  async def _connection(self, socket) -> None:
    path = urlsplit(socket.request.path).path.rstrip("/")
    try:
      if path == "/keyboard":
        await self._keyboard(socket)
      elif path == "/viewer":
        await self._viewer(socket)
      else:
        await socket.close(1008, "Unknown WebSocket endpoint")
    except ConnectionClosed:
      pass

  async def _keyboard(self, socket) -> None:
    client = next(self._clients)
    try:
      await socket.send(json.dumps({"connected": True, "first_person": self.first_person}))
      async for payload in socket:
        try:
          if not isinstance(payload, str) or len(payload) > 1024:
            raise ValueError("Expected a small JSON key-state message")
          message = json.loads(payload)
          keys = message["keys"]
          aim = message.get("aim_delta", [0.0, 0.0])
          if not isinstance(aim, list) or len(aim) != 2 or any(
            not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > math.pi for v in aim
          ):
            raise ValueError("Invalid mouse displacement")
          if not isinstance(keys, list) or len(keys) > len(KEY_CODES):
            raise ValueError("Invalid key list")
          if any(not isinstance(key, str) or key not in KEY_CODES.values() for key in keys):
            raise ValueError("Unknown keyboard key")
        except (KeyError, TypeError, ValueError):
          await socket.close(1008, "Invalid keyboard state")
          return
        self._events.put(KeyEvent(client, frozenset(keys), time.monotonic(), tuple(aim)))
        await socket.send(json.dumps({"first_person": self.first_person}))
    finally:
      self._events.put(KeyEvent(client, None, time.monotonic()))

  async def _viewer(self, socket) -> None:
    protocols = [socket.subprotocol] if socket.subprotocol else None
    async with connect(
      self._viser_url, subprotocols=protocols, proxy=None,
      # Large maps can exceed 50 MiB; the upstream is our local Viser server.
      # Keep the browser input limit, but allow complete scene messages.
      compression=None, max_size=None, close_timeout=1,
    ) as upstream:
      async def relay(source, target):
        async for payload in source:
          await target.send(payload)

      tasks = [asyncio.create_task(relay(socket, upstream)), asyncio.create_task(relay(upstream, socket))]
      try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
          task.result()
      finally:
        for task in tasks:
          task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)

  def close(self) -> None:
    if self._loop.is_closed():
      return

    async def shutdown():
      if self._server is not None:
        self._server.close()
        await self._server.wait_closed()

    try:
      asyncio.run_coroutine_threadsafe(shutdown(), self._loop).result(timeout=10)
    finally:
      self._loop.call_soon_threadsafe(self._loop.stop)
      self._thread.join(timeout=10)
      self._loop.close()
      self._content.cache_clear()
