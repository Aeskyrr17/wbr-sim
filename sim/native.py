"""Small ctypes boundary; simulation and control stay in the native library."""
from __future__ import annotations

import ctypes as C
import os
from pathlib import Path
import sys
import tempfile

import mujoco

ROOT = Path(__file__).resolve().parents[1]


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
  ]


def default_library() -> Path:
  filename = "wbr_sim.dll" if sys.platform == "win32" else ("libwbr_sim.dylib" if sys.platform == "darwin" else "libwbr_sim.so")
  candidates = [ROOT / "build/cmake" / filename, ROOT / "build/cmake" / ("lib" + filename),
                ROOT / "build/cmake/Release" / filename]
  for path in candidates:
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
    signatures = {
      "wbr_create": (ptr, [charp, charp, doublep, charp, C.c_int]),
      "wbr_destroy": (None, [ptr]), "wbr_reset": (C.c_int, [ptr, C.c_double, charp, C.c_int]),
      "wbr_reset_mode": (C.c_int, [ptr, C.c_double, C.c_int, charp, C.c_int]),
      "wbr_set_modes": (None, [ptr, C.c_int, C.c_int, C.c_int, C.c_int]),
      "wbr_step": (C.c_int, [ptr, C.c_int, C.c_double, C.c_double, C.c_double, C.c_int, charp, C.c_int]),
      "wbr_telemetry": (None, [ptr, C.POINTER(Telemetry)]),
      "wbr_model_info": (None, [ptr, C.POINTER(ModelInfo)]),
      "wbr_nq": (C.c_int, [ptr]), "wbr_nv": (C.c_int, [ptr]),
      "wbr_copy_state": (None, [ptr, doublep, doublep]), "wbr_save_model": (None, [ptr, charp]),
    }
    for name, (result, args) in signatures.items():
      func = getattr(self.lib, name)
      func.restype, func.argtypes = result, args
    error = C.create_string_buffer(2048)
    position = (C.c_double * 3)(*spawn) if spawn is not None else None
    self.ptr = self.lib.wbr_create(os.fsencode(robot.resolve()), os.fsencode(arena.resolve()) if arena else None,
                                   position, error, len(error))
    if not self.ptr:
      raise RuntimeError(error.value.decode(errors="replace"))
    try:
      self.info = ModelInfo()
      self.lib.wbr_model_info(self.ptr, C.byref(self.info))
      # Both copies originate from the exact native model; only C++ steps physics.
      with tempfile.TemporaryDirectory(prefix="wbr-model-") as directory:
        path = Path(directory) / "scene.mjb"
        self.lib.wbr_save_model(self.ptr, os.fsencode(path))
        self.model = mujoco.MjModel.from_binary_path(str(path))
      if (self.model.nq, self.model.nv) != (self.lib.wbr_nq(self.ptr), self.lib.wbr_nv(self.ptr)):
        raise RuntimeError("Native and browser models have different dimensions")
      self.data = mujoco.MjData(self.model)
      self.sync()
    except Exception:
      self.close()
      raise

  def sync(self):
    self.lib.wbr_copy_state(self.ptr, self.data.qpos.ctypes.data_as(C.POINTER(C.c_double)),
                            self.data.qvel.ctypes.data_as(C.POINTER(C.c_double)))
    self.data.time = self.telemetry().time
    mujoco.mj_forward(self.model, self.data)

  def telemetry(self):
    result = Telemetry()
    self.lib.wbr_telemetry(self.ptr, C.byref(result))
    return result

  def reset(self, pitch=0.0, start_balanced=True):
    error = C.create_string_buffer(2048)
    if self.lib.wbr_reset_mode(self.ptr, pitch, start_balanced, error, len(error)):
      raise RuntimeError(error.value.decode(errors="replace"))

  def set_modes(self, spin=False, jump=False, stair=False, fly=False):
    self.lib.wbr_set_modes(self.ptr, spin, jump, stair, fly)

  def step(self, steps, velocity, yaw, length, enabled=True):
    error = C.create_string_buffer(2048)
    if self.lib.wbr_step(self.ptr, steps, velocity, yaw, length, enabled, error, len(error)):
      raise RuntimeError(error.value.decode(errors="replace"))

  def close(self):
    if getattr(self, "ptr", None):
      self.lib.wbr_destroy(self.ptr)
      self.ptr = None
    if self._dll_directory:
      self._dll_directory.close()
      self._dll_directory = None
