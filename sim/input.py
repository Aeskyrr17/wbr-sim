"""Browser key ownership, based on wbr_rl_sim/sim/input.py."""
from dataclasses import dataclass, field
import math

KEY_CODES = {
  "KeyW": "W", "KeyS": "S", "KeyA": "A", "KeyD": "D",
  "KeyQ": "Q", "KeyE": "E", "KeyF": "F", "KeyX": "X", "KeyC": "C", "KeyV": "V", "Space": "SPACE",
  "Enter": "ENTER", "KeyR": "R", "KeyP": "P",
}
HEARTBEATS_PER_TIMEOUT = 4


@dataclass(frozen=True)
class KeyEvent:
  client: int
  keys: frozenset[str] | None
  received_s: float
  aim_delta: tuple[float, float] = (0.0, 0.0)


@dataclass
class HeldKeyboard:
  timeout_s: float = 0.5
  owner: int | None = None
  keys: frozenset[str] = frozenset()
  deadline_s: float = 0.0
  blocked: set[int] = field(default_factory=set)

  def __post_init__(self):
    if not math.isfinite(self.timeout_s) or self.timeout_s < 0.1:
      raise ValueError("Key timeout must be finite and at least 0.1 seconds")

  def release(self, block=False):
    if self.owner is None:
      return False
    if block:
      self.blocked.add(self.owner)
    self.owner, self.keys = None, frozenset()
    return True

  def expire(self, now):
    return self.owner is not None and now >= self.deadline_s and self.release(block=True)

  def receive(self, event, now):
    if not event.keys:
      self.blocked.discard(event.client)
      return self.owner == event.client and self.release()
    if event.received_s + self.timeout_s <= now:
      self.blocked.add(event.client)
      return False
    if event.client in self.blocked:
      return False
    if self.owner is not None and self.owner != event.client:
      self.blocked.add(event.client)
      return False
    self.owner, self.keys = event.client, event.keys
    self.deadline_s = event.received_s + self.timeout_s
    return True
