#include "simulation.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>

int main() {
  try {
    char error[2048]{};
    std::unique_ptr<WbrSim,decltype(&wbr_destroy)> sim(
      wbr_create("assets/robot/v1/mjmodel.xml", nullptr, nullptr, error, sizeof(error)), wbr_destroy);
    if (!sim) throw std::runtime_error(error);
    auto check=[](bool ok, const char* message) { if (!ok) throw std::runtime_error(message); };
    WbrModelInfo info{}; wbr_model_info(sim.get(),&info);
    check(info.timestep>0 && info.min_length<info.home_length && info.home_length<info.max_length,
          "Invalid model parameters");
    auto ticks=[&](double seconds) { return static_cast<int>(std::round(seconds/info.timestep)); };
    auto reset=[&](double pitch=0.0) { if(wbr_reset(sim.get(),pitch,error,sizeof(error))) throw std::runtime_error(error); };
    auto step=[&](int n, double v=0, double yaw=0, double length=-1, bool enabled=true) {
      if (length<0) length=info.home_length;
      if(wbr_step(sim.get(),n,v,yaw,length,enabled,error,sizeof(error))) throw std::runtime_error(error);
      WbrTelemetry t{}; wbr_telemetry(sim.get(), &t); return t;
    };
    reset(0.1);
    auto t=step(ticks(10));
    check(t.steps==ticks(10) && std::abs(t.time-info.timestep*t.steps)<1e-7, "Incorrect physics timing");
    check(t.max_tilt<0.35 && std::abs(t.pitch)<0.1 && t.nonwheel_contact_steps==0, "Disturbed robot did not balance");
    check(std::abs(t.speed)<0.1, "Robot did not settle after pitch disturbance");
    check(std::abs(t.x+10.0042)<1.0, "Standing position drift exceeds one metre");
    reset();
    t=step(1);
    check(std::abs(t.time-info.timestep)<1e-9 && std::abs(t.left_length-info.home_length)<0.0001, "Reset or hip coordinate mapping failed");
    t=step(ticks(5),0.3);
    check(t.x>-9.0 && t.speed>0.1 && t.max_tilt<0.35, "Forward command did not produce stable forward motion");
    check(t.left_wheel_torque>=info.motor_lower[2] && t.left_wheel_torque<=info.motor_upper[2] &&
          t.right_wheel_torque>=info.motor_lower[5] && t.right_wheel_torque<=info.motor_upper[5], "Wheel torque exceeds MJCF limit");
    t=step(1,0,0,0.24,false);
    check(t.left_wheel_torque==0 && t.right_wheel_torque==0, "Disabled motors retained wheel torque");
    reset();
    t=step(ticks(5),0,0.5);
    check(t.yaw>0.5 && t.max_tilt<0.35, "Yaw command did not turn the robot");
    reset();
    wbr_set_modes(sim.get(),1,0,0,0);
    t=step(10,0,0.5);
    check(t.state==6, "Spin mode was not passed to the firmware state machine");
    wbr_set_modes(sim.get(),0,0,0,0);
    t=step(2);
    check(t.state==4, "Spin mode did not return to normal");
    reset();
    wbr_set_modes(sim.get(),0,1,0,0);
    t=step(1);
    check(t.state==8, "Jump request was not passed to the firmware state machine");
    check(wbr_reset_mode(sim.get(),0,0,error,sizeof(error))==0, "Firmware startup reset failed");
    t=step(1);
    check(t.state==2, "Firmware startup did not enter flatten state");
    reset();
    t=step(ticks(10),0,0,0.32);
    check(t.left_length>0.29 && t.right_length>0.29 && t.max_tilt<0.35, "Leg-length command failed");
    int count=t.steps;
    check(wbr_step(sim.get(),1,std::numeric_limits<double>::quiet_NaN(),0,0.24,1,error,sizeof(error))!=0,
          "Non-finite command was accepted");
    wbr_telemetry(sim.get(), &t);
    check(t.steps==count, "Invalid command advanced physics");
    std::cout << "C++ simulation integration checks passed\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << "\n"; return 1; }
}
