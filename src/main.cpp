#include "simulation.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  try {
    std::string robot="assets/robot/v1/mjmodel.xml", arena="assets/arena/rmuc2027_battlefield_mjcf/model.xml";
    int steps=10000; double velocity=0, yaw=0, length=0.24, pitch=0, spawn[3]{};
    bool has_spawn=false, require_balance=false, firmware_start=false, spin=false, has_length=false, model_info=false;
    auto value=[&](int& i) -> const char* { if (++i>=argc) throw std::runtime_error("Missing argument value"); return argv[i]; };
    auto number=[&](int& i) { std::string text=value(i); size_t end=0; double n=std::stod(text,&end); if(end!=text.size() || !std::isfinite(n)) throw std::runtime_error("Invalid number: "+text); return n; };
    for (int i=1; i<argc; ++i) {
      std::string arg=argv[i];
      if(arg=="--flat") arena.clear();
      else if(arg=="--arena") arena=value(i);
      else if(arg=="--robot") robot=value(i);
      else if(arg=="--steps") { double n=number(i); if(n<1 || n>100000000 || std::floor(n)!=n) throw std::runtime_error("Invalid step count"); steps=static_cast<int>(n); }
      else if(arg=="--velocity") velocity=number(i);
      else if(arg=="--yaw") yaw=number(i);
      else if(arg=="--leg-length") { length=number(i); has_length=true; }
      else if(arg=="--pitch") pitch=number(i);
      else if(arg=="--spawn") { for (double &n:spawn) n=number(i); has_spawn=true; }
      else if(arg=="--require-balance") require_balance=true;
      else if(arg=="--firmware-start") firmware_start=true;
      else if(arg=="--spin") spin=true;
      else if(arg=="--model-info") model_info=true;
      else if(arg=="--help") {
        std::cout << "wbr_headless [--flat | --arena XML] [--robot XML] [--spawn X Y Z] [--steps N] [--velocity M/S] [--yaw RAD/S] [--leg-length M] [--pitch RAD] [--spin] [--firmware-start] [--require-balance] [--model-info]\n";
        return 0;
      } else throw std::runtime_error("Unknown argument: "+arg);
    }
    char error[2048]{};
    std::unique_ptr<WbrSim,decltype(&wbr_destroy)> sim(wbr_create(robot.c_str(),arena.c_str(),has_spawn?spawn:nullptr,error,sizeof(error)),wbr_destroy);
    if(!sim || wbr_reset_mode(sim.get(),pitch,!firmware_start,error,sizeof(error))) throw std::runtime_error(error);
    WbrModelInfo info{}; wbr_model_info(sim.get(),&info);
    if(model_info) {
      auto value=[](double n) { if(std::isfinite(n)) std::cout << n; else std::cout << "null"; };
      auto pair=[&](const double* p) { std::cout << '['; value(p[0]); std::cout << ','; value(p[1]); std::cout << ']'; };
      std::cout << "{\"timestep_s\":" << info.timestep << ",\"gravity_m_s2\":" << info.gravity
                << ",\"supported_mass_kg\":" << info.supported_mass << ",\"leg_length_m\":["
                << info.min_length << ',' << info.home_length << ',' << info.max_length << "]"
                << ",\"link1_m\":"; pair(info.link1); std::cout << ",\"link2_m\":"; pair(info.link2);
      std::cout << ",\"wheel_radius_m\":"; pair(info.wheel_radius); std::cout << ",\"wheel_mass_kg\":"; pair(info.wheel_mass);
      std::cout << ",\"motor_torque_lower_Nm\":[";
      for (int i=0;i<6;++i) { if(i) std::cout << ','; value(info.motor_lower[i]); }
      std::cout << "],\"motor_torque_upper_Nm\":[";
      for (int i=0;i<6;++i) { if(i) std::cout << ','; value(info.motor_upper[i]); }
      std::cout << "],\"integrator\":" << info.integrator << ",\"solver\":" << info.solver
                << ",\"iterations\":" << info.iterations << ",\"tolerance\":" << info.solver_tolerance << "}\n";
      return 0;
    }
    if(!has_length) length=info.home_length;
    wbr_set_modes(sim.get(),spin,0,0,0);
    if(wbr_step(sim.get(),steps,velocity,yaw,length,1,error,sizeof(error))) throw std::runtime_error(error);
    WbrTelemetry t{}; wbr_telemetry(sim.get(),&t);
    std::cout << "{\"steps\":" << t.steps << ",\"sim_time_s\":" << t.time
              << ",\"base_position_m\":[" << t.x << "," << t.y << "," << t.z << "]"
              << ",\"roll_rad\":" << t.roll << ",\"pitch_rad\":" << t.pitch << ",\"yaw_rad\":" << t.yaw
              << ",\"speed_m_s\":" << t.speed << ",\"leg_length_m\":[" << t.left_length << "," << t.right_length
              << "],\"leg_alpha_rad\":[" << t.left_alpha << "," << t.right_alpha << "]"
              << ",\"max_tilt_rad\":" << t.max_tilt << ",\"nonwheel_contact_steps\":" << t.nonwheel_contact_steps
              << ",\"controller_state\":" << t.state << "}\n";
    return require_balance && (t.max_tilt>0.5 || t.nonwheel_contact_steps>0) ? 2 : 0;
  } catch (const std::exception& e) { std::cerr << "wbr_headless: " << e.what() << "\n"; return 1; }
}
