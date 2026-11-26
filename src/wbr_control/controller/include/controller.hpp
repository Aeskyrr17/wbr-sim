#pragma once

#include <array>
#include "lqr.hpp"
#include "odometry.hpp"
#include "pendulum.hpp"

namespace chassis {

struct MotorFeedback { float positionFdb=0, speedFdb=0, torqueFdb=0; };
struct SimMotor {
  MotorFeedback motorFeedback;
  float torqueSet=0, currentSet=0, speedSet=0, KP=0, KD=0;
};

// Motor positions and torques use the 2026 firmware's motor conventions.
struct Feedback {
  std::array<MotorFeedback, 6> motors{};
  float quaternion[4]{1,0,0,0}, accel[3]{};
  float roll=0, pitch=0, yaw=0, gyro_r=0, gyro_p=0, gyro_y=0;
};
struct Command {
  float velocity=0, yaw_rate=0, length=0.24f;
  bool move=true, spin=false, jump=false, stair=false, fly=false;
};
struct Output {
  // Hip values are motor torques; wheel values are wheel torques, not currents.
  std::array<float, 6> torque{};
  float x=0, velocity=0, left_length=0, right_length=0, left_alpha=0, right_alpha=0;
  chassis_state_e state=RELAX;
};

class Controller {
public:
  // An already-upright MuJoCo keyframe can enter NORMAL without the hardware
  // recovery sequence. false runs the original RELAX -> FLATTEN -> NEUTRAL path.
  explicit Controller(bool start_balanced=true, const ModelParameters& model = {});
  Output Update(const Feedback& feedback, const Command& command);
private:
  struct Ins { float roll=0, gyro_r=0, accel[3]{}; } ins;
  struct Cmd { float x=0,v=0,yaw=0,dyaw=0,len=Lmin; bool move=false,spin=false,ifjump=false,gostair=false,iffly=false; } cmd;
  struct PendulumData { bool recovered=false,normal=false; } pendulum_data;
  struct PidTuning { float kp=2000,ki=0,kd=-400; } lenpd_tuning;
  ModelParameters model_;
  SimMotor LJoint1,LJoint4,LWheel,RJoint1,RJoint4,RWheel;
  Pendulum<SimMotor,SimMotor> lpendulum{false,&LJoint1,&LJoint4,&LWheel,model_.leg[0],model_.gravity,model_.timestep};
  Pendulum<SimMotor,SimMotor> rpendulum{true,&RJoint1,&RJoint4,&RWheel,model_.leg[1],model_.gravity,model_.timestep};
  Odometry odom{model_.timestep};
  float observedX[10]{}, refX[10]{};
  LQR lqr{refX,observedX};
  PID roll_pd{0.7f,0.0001f*model_.timestep/0.001f,1.4f*0.001f/model_.timestep,0.05f,0.005f};
  SLOPE len_slope{model_.min_length,0.2f*model_.timestep};
  chassis_state_e chassis_state=RELAX;
  jump_stage_e jump_stage=DONT;
  float target_len=Lmin,cmd_len=Lmin,Twl=0,Twr=0,Fl[2]{},Fr[2]{},maintain_yaw=0;
  std::uint32_t jumpair_cnt=0,airprotect_cnt=0,landing_cnt=0,flipover_cnt=0;
  bool offground=false,landing=false,just_offground=false,going_stair=false,flying=false;
  bool start_balanced_, first_tick_=true, maintained_x_=false, maintained_yaw_=false;
  float held_x_=0, held_yaw_=0;
};
}
