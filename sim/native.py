"""Small ctypes boundary; simulation and control stay in the native library."""
from __future__ import annotations

import ctypes as C
import os
from pathlib import Path
import sys
import tempfile

import mujoco

ROOT = Path(__file__).resolve().parents[1]
STATES = ("RELAX", "RECOVER", "FLATTEN", "NEUTRAL", "NORMAL", "OFFGROUND", "SPIN", "GOSTAIR", "JUMP")


class Telemetry(C.Structure):
  _fields_ = [(name, C.c_double) for name in (
    "time", "x", "y", "z", "roll", "pitch", "yaw", "speed", "left_length", "right_length",
    "left_alpha", "right_alpha", "left_wheel_torque", "right_wheel_torque", "max_tilt",
  )] + [("steps", C.c_int), ("nonwheel_contact_steps", C.c_int), ("state", C.c_int)]


class ModelInfo(C.Structure):
  _fields_ = [(name, C.c_double) for name in (
    "timestep", "gravity", "supported_mass", "min_length", "home_length", "max_length",
  )] + [(name, C.c_double * 2) for name in ("link1", "link2", "wheel_radius", "wheel_mass")] + [
    ("motor_lower", C.c_double * 6), ("motor_upper", C.c_double * 6),
    ("solver_tolerance", C.c_double), ("integrator", C.c_int), ("solver", C.c_int), ("iterations", C.c_int),
    ("spin_rate_default", C.c_double), ("spin_rate_limit", C.c_double),
  ]


def default_library() -> Path:
  filename = "wbr_sim.dll" if sys.platform == "win32" else ("libwbr_sim.dylib" if sys.platform == "darwin" else "libwbr_sim.so")
  for path in (ROOT / "build/cmake" / filename, ROOT / "build/cmake" / ("lib" + filename), ROOT / "build/cmake/Release" / filename):
    if path.is_file():
      return path
  raise FileNotFoundError("C++ simulator not built; see README.md for CMake commands")


class Simulation:
  def __init__(self, robot: Path, arena: Path | None, spawn, library: Path | None = None):
    library = (library or default_library()).resolve()
    # On Windows the simulator and Python must load the same MuJoCo version.
    self._dll_directory = os.add_dll_directory(str(library.parent)) if sys.platform == "win32" else None
    self.lib = C.CDLL(str(library))
    ptr, charp, doublep = C.c_void_p, C.c_char_p, C.POINTER(C.c_double)
    for name, (result, args) in {
      "wbr_create": (ptr, [charp, charp, doublep, charp, C.c_int]),
      "wbr_destroy": (None, [ptr]),
      "wbr_reset": (C.c_int, [ptr, C.c_double, charp, C.c_int]),
      "wbr_reset_mode": (C.c_int, [ptr, C.c_double, C.c_int, charp, C.c_int]),
      "wbr_set_modes": (None, [ptr, C.c_int, C.c_int, C.c_int, C.c_int]),
      "wbr_cancel_jump": (None, [ptr]),
      "wbr_jump_preparing": (C.c_int, [ptr]),
      "wbr_wheel_contact_mask": (C.c_int, [ptr]),
      "wbr_step": (C.c_int, [ptr, C.c_int, C.c_double, C.c_double, C.c_double, C.c_int, charp, C.c_int]),
      "wbr_telemetry": (None, [ptr, C.POINTER(Telemetry)]),
      "wbr_model_info": (None, [ptr, C.POINTER(ModelInfo)]),
      "wbr_nq": (C.c_int, [ptr]),
      "wbr_nv": (C.c_int, [ptr]),
      "wbr_copy_state": (None, [ptr, doublep, doublep]),
      "wbr_copy_poses": (None, [ptr, doublep, doublep, doublep, doublep]),
      "wbr_save_model": (None, [ptr, charp]),
    }.items():
      func = getattr(self.lib, name)
      func.restype, func.argtypes = result, args

    self._error = C.create_string_buffer(2048)
    position = (C.c_double * 3)(*spawn) if spawn is not None else None
    self.ptr = self.lib.wbr_create(os.fsencode(robot.resolve()), os.fsencode(arena.resolve()) if arena else None,
                                   position, self._error, len(self._error))
    if not self.ptr:
      raise RuntimeError(self._error.value.decode(errors="replace"))
    try:
      self.info = ModelInfo()
      self.lib.wbr_model_info(self.ptr, C.byref(self.info))
      # Both copies originate from the exact native model; only C++ steps physics.
      with tempfile.TemporaryDirectory(prefix="wbr-model-") as directory:
        path = Path(directory) / "scene.mjb"
        self.lib.wbr_save_model(self.ptr, os.fsencode(path))
        self.model = mujoco.MjModel.from_binary_path(str(path))
      self.data = mujoco.MjData(self.model)
      self._qpos_ptr = self.data.qpos.ctypes.data_as(C.POINTER(C.c_double))
      self._qvel_ptr = self.data.qvel.ctypes.data_as(C.POINTER(C.c_double))
      self._xpos_ptr = self.data.xpos.ctypes.data_as(C.POINTER(C.c_double))
      self._xmat_ptr = self.data.xmat.ctypes.data_as(C.POINTER(C.c_double))
      self.sync()
    except Exception:
      self.close()
      raise

  def __enter__(self) -> Simulation:
    return self

  def __exit__(self, *_) -> None:
    self.close()

  def sync(self, full: bool = True) -> None:
    self.data.time = self.telemetry().time
    if full:
      self.lib.wbr_copy_state(self.ptr, self._qpos_ptr, self._qvel_ptr)
      mujoco.mj_forward(self.model, self.data)
      return
    self.lib.wbr_copy_poses(self.ptr, self._qpos_ptr, self._qvel_ptr, self._xpos_ptr, self._xmat_ptr)

  def telemetry(self) -> Telemetry:
    result = Telemetry()
    self.lib.wbr_telemetry(self.ptr, C.byref(result))
    return result

  def reset(self, pitch: float = 0.0, start_balanced: bool = True) -> None:
    if self.lib.wbr_reset_mode(self.ptr, pitch, start_balanced, self._error, len(self._error)):
      raise RuntimeError(self._error.value.decode(errors="replace"))

  def set_modes(self, spin: bool = False, jump: bool = False, stair: bool = False, fly: bool = False) -> None:
    self.lib.wbr_set_modes(self.ptr, spin, jump, stair, fly)

  def cancel_jump(self) -> None:
    self.lib.wbr_cancel_jump(self.ptr)

  def jump_preparing(self) -> bool:
    return bool(self.lib.wbr_jump_preparing(self.ptr))

  def wheel_contacts(self) -> int:
    return self.lib.wbr_wheel_contact_mask(self.ptr)

  def step(self, steps: int, velocity: float, yaw: float, length: float, enabled: bool = True) -> None:
    if self.lib.wbr_step(self.ptr, steps, velocity, yaw, length, enabled, self._error, len(self._error)):
      raise RuntimeError(self._error.value.decode(errors="replace"))

  def close(self) -> None:
    if getattr(self, "ptr", None):
      self.lib.wbr_destroy(self.ptr)
      self.ptr = None
    if self._dll_directory:
      self._dll_directory.close()
      self._dll_directory = None
