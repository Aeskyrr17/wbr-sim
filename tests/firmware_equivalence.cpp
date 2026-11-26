#include "lqr.hpp"
#include "vmc.hpp"
#include "odometry.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

int main() {
  try {
    auto near=[](float actual, float expected) {
      if (std::fabs(actual-expected)>0.0002f) throw std::runtime_error("Controller differs from firmware reference");
    };
    float ref[10]={.1f,.2f,-.1f,.5f,.07f,0,.08f,0,0,0};
    float obs[10]={.12f,-.1f,.3f,-.1f,.03f,.2f,.06f,-.1f,.04f,.3f};
    const float expected[3][4]={{.621697783f,-.654385328f,17.8782043f,24.2721882f},
                                 {1.48193765f,-.379289627f,15.9079113f,26.2119217f},
                                 {.941772103f,-.524592519f,21.8899288f,29.3130074f}};
    chassis::LQR lqr(ref,obs);
    for (int mode=0;mode<3;++mode) {
      lqr.lqr_type=static_cast<chassis::lqr_mode_e>(mode);
      lqr.Update(.213f,.287f);
      for (int i=0;i<4;++i) near(lqr.Tout[i],expected[mode][i]);
    }
    chassis::VMCsolver vmc;
    vmc.Resolve(2.7451577f,.333959f,250.0f); // Original firmware reference force.
    float joint_vel[2]={.17f,-.09f}, leg_vel[2]{}, force[2]={60,-2}, torque[2]{};
    vmc.VMCVelCal(joint_vel,leg_vel);
    vmc.VMCCal(force,torque);
    near(vmc.GetLen(),.237858817f); near(vmc.GetPhi(),1.53955841f); near(vmc.GetFs(),54.1025925f);
    near(leg_vel[0],-.0398905352f); near(leg_vel[1],.0399999954f);
    near(torque[0],-10.2055073f); near(torque[1],8.20550728f);
    // Independent reference from MuJoCo's closed-chain constraint and tendon
    // Jacobians at the supplied MJCF home keyframe.
    chassis::LegParameters model;
    model.link1=.214999936f; model.link2=.254000234f;
    model.spring_p1_radius=.047500025f; model.spring_p1_angle=-1.221730163f;
    model.spring_p2_radius=.049999965f; model.spring_p2_angle=.120292897f; model.spring_span=.02f;
    chassis::VMCsolver model_vmc(model);
    model_vmc.Resolve(2.745157654f,.333959f,495.012404f);
    near(model_vmc.GetLen(),.232304534f); near(model_vmc.GetPhi(),1.539556954f);
    if (std::fabs(model_vmc.GetFs()-111.763739f)>0.002f)
      throw std::runtime_error("Spring projection differs from MuJoCo closed-chain Jacobian");
    near(chassis::SpringCompensationForce,430.0f);
    model_vmc.Resolve(2.745157654f,.333959f);
    if (std::fabs(model_vmc.GetFs()-97.085260f)>0.002f)
      throw std::runtime_error("Fixed 430 N spring compensation differs from MuJoCo geometry");
    model_vmc.Resolve(PI-.0327283f,.0327652f,525.004790f);
    if (std::fabs(model_vmc.GetLen()-.142462946f)>0.00002f || std::fabs(model_vmc.GetFs()-72.591072f)>0.02f)
      throw std::runtime_error("Compressed-leg projection differs from MuJoCo");
    model_vmc.Resolve(PI-.75316f,.753161f,438.953257f);
    if (std::fabs(model_vmc.GetLen()-.346834135f)>0.00002f || std::fabs(model_vmc.GetFs()-135.675786f)>0.02f)
      throw std::runtime_error("Extended-leg projection differs from MuJoCo");
    chassis::Odometry odom;
    float q[4]={1,0,0,0}, acc[3]={0,0,9.78f};
    const float measurements[4][2]={{.2f,.5f},{.4f,-.2f},{.1f,1.2f},{-.3f,.1f}};
    for (const auto& m:measurements) { acc[0]=m[1]; odom.Update(q,acc,m[0],0); }
    near(odom.x,.00039875f); near(odom.v,.09994336f); near(odom.az,9.78f);
    std::cout << "LQR and VMC match firmware reference; odometry matches the reference Kalman equations\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << "\n"; return 1; }
}
