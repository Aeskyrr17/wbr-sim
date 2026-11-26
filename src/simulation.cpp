#include "simulation.h"

#include <mujoco/mujoco.h>
#include "control_thread.hpp"
#include "mjcf_parameters.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr const char* kFlat = R"(<mujoco model="flat_acceptance_arena">
  <visual><headlight ambient="0.45 0.45 0.45" diffuse="0.65 0.65 0.65" specular="0.05 0.05 0.05"/></visual>
  <asset><texture name="grid" type="2d" builtin="checker" width="512" height="512"
    rgb1="0.2 0.3 0.4" rgb2="0.1 0.15 0.2" mark="cross" markrgb="0.8 0.8 0.8"/>
    <material name="floor_material" texture="grid" texrepeat="1 1" texuniform="true"/></asset>
  <worldbody><light pos="0 0 4" dir="0 0 -1" directional="true" castshadow="false"/>
    <geom name="flat_ground" type="plane" size="30 30 0.05" friction="0.8 0.01 0.001"
      solref="0.01 1" solimp="0.95 0.99 0.001" contype="1" conaffinity="2" material="floor_material"/>
  </worldbody></mujoco>)";

void report(char* error, int size, const std::string& message) {
  if (error && size > 0) std::snprintf(error, static_cast<size_t>(size), "%s", message.c_str());
}
int id(const mjModel* model, mjtObj type, const char* name) {
  int result = mj_name2id(model, type, name);
  if (result < 0) throw std::runtime_error(std::string("Missing model element: ") + name);
  return result;
}
double wrap(double x) { return std::remainder(x, 2 * kPi); }
double clamp(double x, double a, double b) { return std::clamp(x, a, b); }
using Spec = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

}

struct WbrSim {
  Model model{nullptr, mj_deleteModel};
  Data data{nullptr, mj_deleteData};
  std::array<int, 6> q{}, v{}, motor{};
  std::array<int, 2> gq{}, gv{}, gm{}, wheel_body{};
  int root = -1, root_q = -1, root_v = -1, home = -1, imu_accel = -1, imu_gyro = -1, imu_quat = -1;
  bool has_spawn = false;
  std::array<double, 3> spawn{};
  std::unique_ptr<chassis::ControlThread> controller;
  MjcfParameters parameters;
  double yaw_unwrapped = 0, previous_yaw = 0;
  bool spin=false, jump_pending=false, stair_pending=false, fly_pending=false;
  WbrTelemetry telemetry{};

  WbrSim(const char* robot_path, const char* arena_path, const double* position) {
    char error[2048]{};
    Spec robot(mj_parseXML(robot_path, nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!robot) throw std::runtime_error(std::string("Robot XML: ") + error);
    Spec arena(arena_path && *arena_path ? mj_parseXML(arena_path, nullptr, error, sizeof(error))
                                         : mj_parseXMLString(kFlat, nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!arena) throw std::runtime_error(std::string("Arena XML: ") + error);
    if (!arena_path || !*arena_path) arena->option = robot->option;
    // Size declarations belong to the composed scene; inherit the robot's
    // reservation only when the arena did not specify its own value.
    if (arena->njmax == -1) arena->njmax = robot->njmax;
    if (arena->nconmax == -1) arena->nconmax = robot->nconmax;
    if (arena->nkey == 0) arena->nkey = robot->nkey;
    mjsBody* world = mjs_findBody(arena.get(), "world");
    mjsBody* robot_base = mjs_findBody(robot.get(), "base_link");
    if (!world || !robot_base) throw std::runtime_error("Cannot find scene world or robot base body");
    mjsFrame* frame = mjs_addFrame(world, nullptr);
    if (!mjs_attach(frame->element, robot_base->element, "robot/", ""))
      throw std::runtime_error(std::string("Attach robot: ") + mjs_getError(arena.get()));
    model.reset(mj_compile(arena.get(), nullptr));
    if (!model) throw std::runtime_error(std::string("Compile scene: ") + mjs_getError(arena.get()));
    data.reset(mj_makeData(model.get()));
    if (!data) throw std::runtime_error("Cannot allocate MuJoCo data");
    const char* names[] = {"ljoint1", "ljoint4", "lwheel", "rjoint1", "rjoint4", "rwheel"};
    for (int i=0; i<6; ++i) {
      std::string name = std::string("robot/") + names[i];
      int joint = id(model.get(), mjOBJ_JOINT, name.c_str());
      q[i] = model->jnt_qposadr[joint]; v[i] = model->jnt_dofadr[joint];
      motor[i] = id(model.get(), mjOBJ_ACTUATOR, (name + "_actuator").c_str());
    }
    const char* gimbals[] = {"robot/yaw_hinge", "robot/pitch_hinge"};
    for (int i=0; i<2; ++i) {
      int joint = id(model.get(), mjOBJ_JOINT, gimbals[i]);
      gq[i] = model->jnt_qposadr[joint]; gv[i] = model->jnt_dofadr[joint];
      gm[i] = id(model.get(), mjOBJ_ACTUATOR, (std::string(gimbals[i])+"_actuator").c_str());
    }
    wheel_body = {id(model.get(), mjOBJ_BODY, "robot/lwlink"), id(model.get(), mjOBJ_BODY, "robot/rwlink")};
    root = id(model.get(), mjOBJ_BODY, "robot/base_link");
    int joint = id(model.get(), mjOBJ_JOINT, "robot/joint_0");
    root_q = model->jnt_qposadr[joint]; root_v = model->jnt_dofadr[joint];
    home = id(model.get(), mjOBJ_KEY, "robot/home");
    int sensor=id(model.get(), mjOBJ_SENSOR, "robot/imu_accel");
    if (model->sensor_dim[sensor]!=3) throw std::runtime_error("Invalid IMU accelerometer");
    imu_accel=model->sensor_adr[sensor];
    sensor=id(model.get(), mjOBJ_SENSOR, "robot/imu_gyro");
    if (model->sensor_dim[sensor]!=3) throw std::runtime_error("Invalid IMU gyroscope");
    imu_gyro=model->sensor_adr[sensor];
    sensor=id(model.get(), mjOBJ_SENSOR, "robot/imu_quat");
    if (model->sensor_dim[sensor]!=4) throw std::runtime_error("Invalid IMU quaternion");
    imu_quat=model->sensor_adr[sensor];
    parameters=read_mjcf_parameters(model.get(),data.get());
    if (position) {
      for (int i=0; i<3; ++i) if (!std::isfinite(position[i])) throw std::runtime_error("Spawn coordinates must be finite");
      has_spawn = true; std::copy(position, position+3, spawn.begin());
    }
    reset(0);
  }

  void reset(double pitch, bool start_balanced=true) {
    if (!std::isfinite(pitch) || std::abs(pitch) > 1.0) throw std::runtime_error("Initial pitch must be within +/-1 rad");
    mj_resetDataKeyframe(model.get(), data.get(), home);
    if (has_spawn) std::copy(spawn.begin(), spawn.end(), data->qpos + root_q);
    data->qpos[root_q+3] = std::cos(pitch/2); data->qpos[root_q+4] = 0;
    data->qpos[root_q+5] = std::sin(pitch/2); data->qpos[root_q+6] = 0;
    mj_forward(model.get(), data.get());
    controller = std::make_unique<chassis::ControlThread>(start_balanced,parameters.controller);
    yaw_unwrapped = previous_yaw = 0;
    spin=jump_pending=stair_pending=fly_pending=false;
    telemetry = {};
  }

  void step(double velocity, double yaw_rate, double requested_length, bool enabled) {
    if (!std::isfinite(velocity) || !std::isfinite(yaw_rate) || !std::isfinite(requested_length) ||
        std::abs(velocity)>2 || std::abs(yaw_rate)>4 || requested_length<parameters.controller.min_length-1e-6 ||
        requested_length>parameters.controller.max_length+1e-6)
      throw std::runtime_error("Command outside valid range: velocity +/-2 m/s, yaw +/-4 rad/s, leg length outside MJCF keyframes");
    const mjtNum* quat = data->sensordata + imu_quat;
    double w=quat[0], x=quat[1], y=quat[2], z=quat[3];
    double roll = std::atan2(2*(w*x+y*z), 1-2*(x*x+y*y));
    double pitch = std::asin(clamp(2*(w*y-z*x), -1, 1));
    double yaw = std::atan2(2*(w*z+x*y), 1-2*(y*y+z*z));
    yaw_unwrapped += wrap(yaw-previous_yaw); previous_yaw = yaw;
    chassis::Feedback feedback;
    for (int i=0; i<6; ++i) {
      const double sign=parameters.motor_sign[i];
      feedback.motors[i] = {static_cast<float>(sign*data->qpos[q[i]]+parameters.motor_offset[i]),
                            static_cast<float>(sign*data->qvel[v[i]]),
                            static_cast<float>(sign*data->actuator_force[motor[i]]*parameters.torque_per_force[i])};
    }
    for (int i=0; i<4; ++i) feedback.quaternion[i]=static_cast<float>(quat[i]);
    for (int i=0; i<3; ++i) feedback.accel[i]=static_cast<float>(data->sensordata[imu_accel+i]);
    feedback.roll=static_cast<float>(roll); feedback.pitch=static_cast<float>(pitch);
    feedback.yaw=static_cast<float>(yaw_unwrapped);
    feedback.gyro_r=static_cast<float>(data->sensordata[imu_gyro]);
    feedback.gyro_p=static_cast<float>(data->sensordata[imu_gyro+1]);
    feedback.gyro_y=static_cast<float>(data->sensordata[imu_gyro+2]);
    chassis::Command command;
    command.velocity=static_cast<float>(velocity); command.yaw_rate=static_cast<float>(yaw_rate);
    command.length=static_cast<float>(requested_length); command.move=enabled;
    command.spin=spin; command.jump=jump_pending; command.stair=stair_pending; command.fly=fly_pending;
    jump_pending=stair_pending=fly_pending=false;
    const chassis::Output output=controller->Update(feedback,command);
    std::fill(data->ctrl, data->ctrl+model->nu, 0);
    double motor_torque[6]{};
    for (int i=0; i<6; ++i) {
      motor_torque[i]=clamp(parameters.motor_sign[i]*output.torque[i],parameters.torque_lower[i],parameters.torque_upper[i]);
      data->ctrl[motor[i]]=motor_torque[i]/parameters.torque_per_ctrl[i];
    }
    if (enabled) {
      data->ctrl[gm[0]]=-3*(data->qpos[gq[0]]-model->qpos0[gq[0]])-0.3*data->qvel[gv[0]];
      data->ctrl[gm[1]]=-20*(data->qpos[gq[1]]-model->qpos0[gq[1]])-0.8*data->qvel[gv[1]];
    }
    mj_step(model.get(), data.get());
    for (int warning=mjWARN_BADQPOS; warning<=mjWARN_BADCTRL; ++warning)
      if (data->warning[warning].number) throw std::runtime_error("MuJoCo reported an invalid or unstable state");
    for (int i=0; i<model->nq; ++i) if (!std::isfinite(data->qpos[i])) throw std::runtime_error("Non-finite MuJoCo position");
    for (int i=0; i<model->nv; ++i) if (!std::isfinite(data->qvel[i])) throw std::runtime_error("Non-finite MuJoCo velocity");
    telemetry.steps++;
    telemetry.time=data->time; telemetry.x=data->qpos[root_q]; telemetry.y=data->qpos[root_q+1]; telemetry.z=data->qpos[root_q+2];
    telemetry.roll=roll; telemetry.pitch=pitch; telemetry.yaw=yaw_unwrapped; telemetry.speed=output.velocity;
    telemetry.left_length=output.left_length; telemetry.right_length=output.right_length; telemetry.left_alpha=output.left_alpha; telemetry.right_alpha=output.right_alpha;
    telemetry.state=static_cast<int>(output.state);
    telemetry.left_wheel_torque=enabled?motor_torque[2]:0; telemetry.right_wheel_torque=enabled?motor_torque[5]:0;
    telemetry.max_tilt=std::max(telemetry.max_tilt, std::acos(clamp(1-2*(x*x+y*y),-1,1)));
    for (int i=0; i<data->ncon; ++i) {
      int b1=model->geom_bodyid[data->contact[i].geom[0]], b2=model->geom_bodyid[data->contact[i].geom[1]];
      const bool robot1=model->body_rootid[b1]==root, robot2=model->body_rootid[b2]==root;
      if (robot1==robot2) continue;
      int robot_body=robot1 ? b1 : b2;
      if (robot_body!=wheel_body[0] && robot_body!=wheel_body[1]) { telemetry.nonwheel_contact_steps++; break; }
    }
  }
};

extern "C" {
WbrSim* wbr_create(const char* robot, const char* arena, const double* spawn, char* error, int size) {
  try { if (!robot) throw std::runtime_error("Robot path is required"); return new WbrSim(robot, arena, spawn); }
  catch (const std::exception& e) { report(error,size,e.what()); return nullptr; }
}
void wbr_destroy(WbrSim* sim) { delete sim; }
int wbr_reset(WbrSim* sim, double pitch, char* error, int size) {
  try { if (!sim) throw std::runtime_error("Invalid simulator"); sim->reset(pitch); return 0; }
  catch (const std::exception& e) { report(error,size,e.what()); return -1; }
}
int wbr_reset_mode(WbrSim* sim, double pitch, int start_balanced, char* error, int size) {
  try { if (!sim) throw std::runtime_error("Invalid simulator"); sim->reset(pitch,start_balanced!=0); return 0; }
  catch (const std::exception& e) { report(error,size,e.what()); return -1; }
}
void wbr_set_modes(WbrSim* sim, int spin, int jump, int stair, int fly) {
  if (!sim) return;
  sim->spin=(spin!=0);
  sim->jump_pending |= (jump!=0);
  sim->stair_pending |= (stair!=0);
  sim->fly_pending |= (fly!=0);
}
int wbr_step(WbrSim* sim, int steps, double velocity, double yaw, double length, int enabled, char* error, int size) {
  try {
    if (!sim || steps<1) throw std::runtime_error("Invalid simulator or step count");
    for (int i=0; i<steps; ++i) sim->step(velocity,yaw,length,enabled!=0);
    return 0;
  }
  catch (const std::exception& e) { report(error,size,e.what()); return -1; }
}
void wbr_telemetry(const WbrSim* sim, WbrTelemetry* out) { if (sim && out) *out=sim->telemetry; }
void wbr_model_info(const WbrSim* sim, WbrModelInfo* out) {
  if (!sim || !out) return;
  const auto& p=sim->parameters.controller;
  out->timestep=sim->model->opt.timestep; out->gravity=p.gravity; out->supported_mass=p.supported_mass;
  out->min_length=p.min_length; out->home_length=p.home_length; out->max_length=p.max_length;
  for (int i=0;i<2;++i) {
    out->link1[i]=p.leg[i].link1; out->link2[i]=p.leg[i].link2;
    out->wheel_radius[i]=p.leg[i].wheel_radius; out->wheel_mass[i]=p.leg[i].wheel_mass;
  }
  std::copy(sim->parameters.torque_lower.begin(),sim->parameters.torque_lower.end(),out->motor_lower);
  std::copy(sim->parameters.torque_upper.begin(),sim->parameters.torque_upper.end(),out->motor_upper);
  out->solver_tolerance=sim->model->opt.tolerance;
  out->integrator=sim->model->opt.integrator; out->solver=sim->model->opt.solver;
  out->iterations=sim->model->opt.iterations;
}
int wbr_nq(const WbrSim* sim) { return sim ? static_cast<int>(sim->model->nq) : 0; }
int wbr_nv(const WbrSim* sim) { return sim ? static_cast<int>(sim->model->nv) : 0; }
void wbr_copy_state(const WbrSim* sim, double* qpos, double* qvel) {
  if (sim && qpos && qvel) { std::copy_n(sim->data->qpos,sim->model->nq,qpos); std::copy_n(sim->data->qvel,sim->model->nv,qvel); }
}
void wbr_save_model(const WbrSim* sim, const char* path) { if (sim && path) mj_saveModel(sim->model.get(),path,nullptr,0); }
}
