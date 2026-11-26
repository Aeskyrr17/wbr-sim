#include "simulation.h"
#include <mujoco/mujoco.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
void replace_all(std::string& text, const std::string& from, const std::string& to) {
  std::size_t count=0, pos=0;
  while ((pos=text.find(from,pos))!=std::string::npos) {
    text.replace(pos,from.size(),to); pos+=to.size(); ++count;
  }
  if (!count) throw std::runtime_error("Test fixture text not found: "+from);
}
void check(bool ok, const char* msg) { if (!ok) throw std::runtime_error(msg); }
}

int main() {
  try {
    const std::filesystem::path robot="assets/robot/v1/mjmodel.xml";
    std::ifstream file(robot,std::ios::binary);
    check(static_cast<bool>(file),"Cannot read robot fixture");
    std::string xml((std::istreambuf_iterator<char>(file)),std::istreambuf_iterator<char>());
    const std::string mesh_dir=std::filesystem::absolute(robot.parent_path()/"assets").generic_string()+"/";
    replace_all(xml,"file=\"assets/","file=\""+mesh_dir);
    replace_all(xml,"<compiler angle=\"radian\"/>",
                "<compiler angle=\"radian\"/><option timestep=\"0.003\" gravity=\"0 0 -8\" integrator=\"implicitfast\" iterations=\"35\"/>");
    replace_all(xml,"<mesh name=\"lwlink\" content_type=\"model/stl\"",
                "<mesh name=\"lwlink\" scale=\"1.1 1.1 1.1\" content_type=\"model/stl\"");
    replace_all(xml,"<general name=\"lwheel_actuator\" joint=\"lwheel\" ctrlrange=\"-5.2 5.2\" ctrllimited=\"true\" forcelimited=\"true\" forcerange=\"-5.2 5.2\"/>",
                "<general name=\"lwheel_actuator\" joint=\"lwheel\" gear=\"-2\" ctrlrange=\"-1.5 1\" ctrllimited=\"true\" forcelimited=\"true\" forcerange=\"-3 2\"/>");
    std::filesystem::create_directories("build/cmake/mjcf-parameter-test");
    const auto path=std::filesystem::absolute("build/cmake/mjcf-parameter-test/robot.xml");
    std::ofstream out(path,std::ios::binary); out << xml; out.close();
    check(static_cast<bool>(out),"Cannot write modified MJCF fixture");
    char error[2048]{};
    using Sim=std::unique_ptr<WbrSim,decltype(&wbr_destroy)>;
    Sim sim(wbr_create(path.string().c_str(),nullptr,nullptr,error,sizeof(error)),wbr_destroy);
    if (!sim) throw std::runtime_error(error);
    WbrModelInfo info{}; wbr_model_info(sim.get(),&info);
    check(std::abs(info.timestep-.003)<1e-12 && std::abs(info.gravity-8)<1e-6, "MJCF timestep or gravity ignored");
    check(info.iterations==35 && info.integrator==3, "MJCF solver options ignored");
    check(std::abs(info.link1[0]-.214999936)<1e-5 && std::abs(info.link2[0]-.254000234)<1e-5,
          "MJCF link dimensions ignored");
    check(std::abs(info.wheel_radius[0]-.0638)<1e-5 && std::abs(info.wheel_radius[1]-.058)<1e-5,
          "MJCF wheel mesh scale ignored");
    check(std::abs(info.motor_lower[2]+2)<1e-6 && std::abs(info.motor_upper[2]-3)<1e-6,
          "MJCF actuator gear or asymmetric limits ignored");
    check(std::abs(info.wheel_mass[0]-.740593025)<1e-5 && info.supported_mass>22 && info.supported_mass<23,
          "MJCF inertial masses ignored");
    const auto compiled=path.parent_path()/"compiled.mjb";
    wbr_save_model(sim.get(),compiled.string().c_str());
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> snapshot(mj_loadModel(compiled.string().c_str(),nullptr),mj_deleteModel);
    check(static_cast<bool>(snapshot),"Cannot load compiled scene");
    const int geom=mj_name2id(snapshot.get(),mjOBJ_GEOM,"robot/geom_1");
    check(geom>=0 && snapshot->geom_contype[geom]==1 && snapshot->geom_conaffinity[geom]==1,
          "MJCF robot collision filter was overridden");
    std::unique_ptr<mjData,decltype(&mj_deleteData)> state(mj_makeData(snapshot.get()),mj_deleteData);
    check(static_cast<bool>(state),"Cannot allocate compiled scene data");
    const int home=mj_name2id(snapshot.get(),mjOBJ_KEY,"robot/home");
    const int root=mj_name2id(snapshot.get(),mjOBJ_BODY,"robot/base_link");
    check(home>=0 && root>=0,"Compiled scene is missing robot elements");
    mj_resetDataKeyframe(snapshot.get(),state.get(),home);
    mj_forward(snapshot.get(),state.get());
    bool has_self_contact=false;
    for (int i=0;i<state->ncon;++i) {
      const int b1=snapshot->geom_bodyid[state->contact[i].geom[0]], b2=snapshot->geom_bodyid[state->contact[i].geom[1]];
      has_self_contact |= snapshot->body_rootid[b1]==root && snapshot->body_rootid[b2]==root;
    }
    check(!has_self_contact,"Unexpected robot internal self-collision at home keyframe");
    bool saturated=false;
    for (int i=0;i<100;++i) {
      if (wbr_step(sim.get(),1,2,0,info.home_length,1,error,sizeof(error))) throw std::runtime_error(error);
      WbrTelemetry t{}; wbr_telemetry(sim.get(),&t);
      check(t.left_wheel_torque>=-2.000001 && t.left_wheel_torque<=3.000001, "Controller violated modified MJCF wheel limits");
      saturated |= std::abs(t.left_wheel_torque)>1.9;
    }
    check(saturated,"Modified actuator limit was not exercised");

    replace_all(xml,"pos=\"-0.214234 -0.008 -0.0181319\"", "pos=\"-0.224234 -0.008 -0.0181319\"");
    replace_all(xml,"pos=\"-0.214234 -0.0175 -0.0181319\"", "pos=\"-0.224234 -0.0175 -0.0181319\"");
    const auto altered_links=path.parent_path()/"robot_changed_links.xml";
    std::ofstream links_file(altered_links,std::ios::binary); links_file << xml; links_file.close();
    check(static_cast<bool>(links_file),"Cannot write modified link geometry fixture");
    Sim different_links(wbr_create(altered_links.string().c_str(),nullptr,nullptr,error,sizeof(error)),wbr_destroy);
    if (!different_links) throw std::runtime_error(error);
    WbrModelInfo links{}; wbr_model_info(different_links.get(),&links);
    const double expected_link=std::hypot(.224234,.0181319);
    check(std::abs(links.link1[0]-expected_link)<1e-5 && std::abs(links.link1[1]-expected_link)<1e-5,
          "Changed MJCF link geometry was not propagated");
    std::cout << "Modified MJCF parameters and motor limits are applied\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
