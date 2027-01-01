#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <guik/viewer/light_viewer.hpp>
#include <imgui.h>
#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <stdexcept>

namespace fs = std::filesystem;
using V = Eigen::Vector3f;
using Points = std::vector<V>;
using Pose = Eigen::Isometry3f;
using Track = std::vector<Pose>;

// Iridescence 1.1.3 ignores enum-valued shader parameters. Send the
// GLSL integer modes explicitly so the offset stays in pixels at any zoom.
guik::ShaderSetting pixels(guik::ShaderSetting style, float size, bool circle) {
  style.add("point_scale_mode",int(guik::PointScaleMode::SCREENSPACE));
  style.add("point_shape_mode",int(circle ? guik::PointShapeMode::CIRCLE : guik::PointShapeMode::RECTANGLE));
  return style.set_point_size(0.f).set_point_size_offset(size);
}

Track readTrack(const fs::path& path) {
  std::ifstream f(path);
  Track t;
  std::string line;
  while (std::getline(f,line)) {
    std::istringstream row(line);
    Pose p = Pose::Identity();
    for (int i=0;i<12;++i)
      if (!(row >> p.matrix()(i/4,i%4))) throw std::runtime_error(path.string());
    t.push_back(p);
  }
  if (t.empty()) throw std::runtime_error(path.string());
  return t;
}

Points scan(const fs::path& root, int i) {
  std::ostringstream dir;
  dir << std::setw(6) << std::setfill('0') << i;
  auto path=root/(dir.str()+".bin");
  std::ifstream input(path,std::ios::binary);
  uint32_t n,m;
  if (!input.read(reinterpret_cast<char*>(&n),4) || !input.read(reinterpret_cast<char*>(&m),4)
      || !n || m>n || fs::file_size(path)!=8+24ull*(uint64_t(n)+m)) throw std::runtime_error(path.string());
  Points pts;
  pts.reserve(n);
  std::array<double,3> xyz;
  for (size_t j=0;j<n;++j) {
    if (!input.read(reinterpret_cast<char*>(xyz.data()),24)) throw std::runtime_error(path.string());
    pts.emplace_back(xyz[0],xyz[1],xyz[2]);
  }
  return pts;
}

int main(int argc,char** argv) try {
  if (argc<2) throw std::runtime_error("usage: viewer RESULTS [--ba] [--test]");
  bool test=false, ba=false;
  for (int i=2;i<argc;++i) {
    const std::string option(argv[i]);
    if (option=="--test") test=true;
    else if (option=="--ba") ba=true;
    else throw std::invalid_argument("unknown option: "+option);
  }
  const fs::path dir=argv[1];
  const std::string title=(ba ? "LiDAR BA | " : "GICP | ")+dir.filename().string();
  std::vector<Track> tracks{readTrack(dir/"baseline.txt")};
  if (ba) {
    tracks.push_back(readTrack(dir/"ba_online.txt"));
    tracks.push_back(readTrack(dir/"ba.txt"));
  }
  const int count=int(tracks.size());
  const int last=int(tracks.front().size())-1;
  std::vector<Points> lines(count);
  for (int j=0;j<count;++j) {
    if (tracks[j].size()!=tracks.front().size()) throw std::runtime_error("trajectory length mismatch");
    for (const auto& pose:tracks[j]) lines[j].push_back(pose.translation()+V(0,0,1));
  }
  if (!glfwInit()) throw std::runtime_error("No graphics display. Run from a desktop or WSLg terminal.");
  auto viewer=guik::LightViewer::instance({1280,800},test,title);
  if (!viewer) throw std::runtime_error("OpenGL initialization failed");
  viewer->disable_xy_grid();
  viewer->set_clear_color({0.035f,0.065f,0.105f,1});
  V lo=lines.back().front(), hi=lo;
  for (const auto& q:lines.back()) { lo=lo.cwiseMin(q); hi=hi.cwiseMax(q); }
  const bool indoor=(hi-lo).norm()<10;
  auto overview=[&]{
    viewer->use_orbit_camera_control(std::max(indoor ? 9.f : 60.f,(hi-lo).norm()*1.65f),-1.57,-1.30);
    viewer->lookat(V((lo+hi)*0.5f));
  };
  overview();
  int frame=last, shown=-1, mapEnd=-1;
  bool play=false,follow=false,map=true;
  int active=count-1;
  bool visible[]={true,true,true};
  const char* names[]={"GICP odometry","Online poses","LiDAR BA"};
  const V colors[]={{1,.46f,.15f},{.42f,.65f,1},{.1f,1,.77f}};
  float speed=1, residual=0, hz=10;
  std::ifstream rate(dir/"rate.txt");
  if (rate) rate>>hz;
  float mapSize=1.f, scanSize=2.f;
  auto draw=[&]{
    const int target=map ? frame/5 : -1;
    while (mapEnd>target) viewer->remove_drawable("map"+std::to_string(mapEnd--));
    while (mapEnd<target) {
      int k=5*(++mapEnd);
      auto pts=scan(dir,k);
      viewer->update_points("map"+std::to_string(mapEnd),pts,
        pixels(guik::FlatColor(.29f,.43f,.56f,1,tracks[active][k]),mapSize,false));
    }
    auto pts=scan(dir,frame);
    viewer->update_points("scan",pts,pixels(guik::FlatColor(1,.88f,.30f,1,tracks[active][frame]),scanSize,true));
    viewer->update_coord("sensor",guik::VertexColor(tracks[active][frame]));
    for (int j=0;j<count;++j) {
      auto c=colors[j];
      if (visible[j] && frame>0)
        viewer->update_thin_lines(names[j],lines[j].front().data(),nullptr,frame+1,nullptr,0,true,3,
          guik::FlatColor(c.x(),c.y(),c.z()));
      else viewer->remove_drawable(names[j]);
    }
    if (follow) viewer->lookat(V(tracks[active][frame].translation()));
    shown=frame;
  };
  viewer->register_ui_callback("replay",[&]{
    ImGui::SetNextWindowPos({18,18},ImGuiCond_Once);
    ImGui::Begin(title.c_str(),nullptr,ImGuiWindowFlags_AlwaysAutoResize);
    bool dirty=false;
    if (ImGui::Button(play?"Pause":"Play")) {
      if (frame==last) frame=0;
      play=!play;
    }
    ImGui::SameLine();
    if (ImGui::Button("Overview")) { follow=false; overview(); }
    ImGui::SameLine();
    if (ImGui::Checkbox("Follow",&follow)) {
      if (follow) viewer->use_orbit_camera_control(indoor ? 6 : 48,-1.57,-.85);
      dirty=true;
    }
    if (ImGui::SliderInt("Frame",&frame,0,last)) play=false;
    ImGui::SliderFloat("Speed",&speed,.25f,4,"%.2fx");
    ImGui::Separator();
    for (int j=0;j<count;++j) {
      auto c=colors[j];
      ImGui::PushStyleColor(ImGuiCol_Text,ImVec4(c.x(),c.y(),c.z(),1));
      dirty |= ImGui::Checkbox(names[j],&visible[j]);
      ImGui::PopStyleColor();
    }
    dirty |= ImGui::Checkbox("Map (every 5th scan)",&map);
    if (ba && ImGui::Combo("Map poses",&active,names,count)) {
      while (mapEnd>=0) viewer->remove_drawable("map"+std::to_string(mapEnd--));
      dirty=true;
    }
    if (ImGui::SliderFloat("Map px",&mapSize,1,6,"%.1f"))
      for (int i=0;i<=mapEnd;++i)
        viewer->find_drawable("map"+std::to_string(i)).first->set_point_size_offset(mapSize);
    dirty |= ImGui::SliderFloat("Scan px",&scanSize,1,8,"%.1f");
    ImGui::End();
    if (play) {
      residual+=ImGui::GetIO().DeltaTime*hz*speed;
      frame=std::min(last,frame+int(residual));
      residual-=int(residual);
      if (frame==last) play=false;
    }
    if (dirty || frame!=shown) draw();
  });
  if (test) {
    for (int k:{last,0,last/2,last}) {
      frame=k;
      if (!viewer->spin_once() || !viewer->spin_once() || frame!=shown) return 2;
    }
    if (!viewer->save_color_buffer((dir/"overview.png").string())) return 3;
    follow=true;
    viewer->use_orbit_camera_control(indoor ? 6 : 48,-1.57,-.85);
    frame=last/2;
    if (!viewer->spin_once() || !viewer->spin_once() ||
        !viewer->save_color_buffer((dir/"follow.png").string())) return 4;
  } else viewer->spin();
  guik::LightViewer::destroy();
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
