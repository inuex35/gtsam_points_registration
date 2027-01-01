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

Points scan(const fs::path& root, int i, bool mapMode) {
  std::ostringstream dir;
  dir << std::setw(6) << std::setfill('0') << i;
  if (mapMode) {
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
  auto path = root/dir.str()/"points.bin";
  std::ifstream file(path,std::ios::binary);
  Points points;
  std::array<double,4> p;
  while (file.read(reinterpret_cast<char*>(p.data()),sizeof(p)))
    points.emplace_back(p[0],p[1],p[2]);
  if (points.empty() || file.gcount()) throw std::runtime_error(path.string());
  return points;
}

int main(int argc,char** argv) try {
  if (argc<3) throw std::runtime_error("usage: viewer CACHE RESULTS [--joint|--ba] [--test]");
  bool test=false;
  std::string backend;
  for (int i=3;i<argc;++i) {
    const std::string option(argv[i]);
    if (option=="--test") test=true;
    else if ((option=="--joint" || option=="--ba") && backend.empty()) backend=option.substr(2);
    else throw std::invalid_argument("unknown option: "+option);
  }
  const fs::path root=argv[1], dir=argv[2];
  const bool comparison=!backend.empty();
  const bool mapMode=comparison || fs::exists(dir/"icp.txt");
  const std::string title=comparison ? (backend=="ba" ? "LiDAR BA | " : "RegistrationFactor SLAM | ")+dir.filename().string() : mapMode ? "Scan to map | "+dir.filename().string() : "LiDAR SLAM | KITTI 07";
  std::array<Track,3> tracks=comparison ?
    std::array<Track,3>{readTrack(dir/"baseline.txt"),readTrack(dir/(backend+"_online.txt")),readTrack(dir/(backend+".txt"))} :
    mapMode ?
    std::array<Track,3>{readTrack(dir/"kiss.txt"),readTrack(dir/"icp.txt"),readTrack(dir/"gicp.txt")} :
    std::array<Track,3>{readTrack(dir/"odom.txt"),readTrack(dir/"registration.txt"),readTrack(dir/"slam.txt")};
  const int last = int(tracks[2].size())-1;
  for (auto& t:tracks) if (t.size()!=tracks[2].size()) throw std::runtime_error("trajectory length mismatch");
  std::array<Points,3> lines;
  for (int j=0;j<3;++j)
    for (auto& pose:tracks[j]) lines[j].push_back(pose.translation()+V(0,0,1));
  std::vector<std::pair<int,int>> loops;
  std::vector<std::array<Points,6>> planes(last+1);
  if (!mapMode) {
    std::ifstream csv(dir/"loops.csv");
    std::string row;
    if (!std::getline(csv,row)) throw std::runtime_error("missing loops.csv");
    const bool legacy=row.find("accepted")!=std::string::npos;
    while (std::getline(csv,row)) {
      std::replace(row.begin(),row.end(),',',' ');
      std::istringstream r(row);
      int a,b,ok=1;
      double x,y,z,w;
      if (!(r>>a>>b) || (legacy && !(r>>x>>y>>z>>w>>ok)) || a<0 || a>=b || b>last) throw std::runtime_error("invalid loop");
      if (ok) loops.emplace_back(a,b);
    }
    std::ifstream log(dir/"planes.txt");
    if (!log) throw std::runtime_error("missing planes.txt");
    int end,id,key;
    V p;
    while (log>>end>>id>>key>>p.x()>>p.y()>>p.z()) {
      if (end<0 || end>last || id<0 || key<0 || key>end) throw std::runtime_error("invalid plane");
      planes[end][id%6].push_back(tracks[2][key]*p);
    }
  }
  if (!glfwInit()) throw std::runtime_error("No graphics display. Run from a desktop or WSLg terminal.");
  auto viewer=guik::LightViewer::instance({1280,800},test,title);
  if (!viewer) throw std::runtime_error("OpenGL initialization failed");
  viewer->disable_xy_grid();
  viewer->set_clear_color({0.035f,0.065f,0.105f,1});
  V lo=lines[2].front(), hi=lo;
  for (const auto& q:lines[2]) { lo=lo.cwiseMin(q); hi=hi.cwiseMax(q); }
  const bool indoor=(hi-lo).norm()<10;
  auto overview=[&]{
    viewer->use_orbit_camera_control(std::max(indoor ? 9.f : 60.f,(hi-lo).norm()*1.65f),-1.57,-1.30);
    viewer->lookat(V((lo+hi)*0.5f));
  };
  overview();
  int frame=last, shown=-1, mapEnd=-1, planeEnd=-1;
  bool play=false,follow=false,map=true,showPlanes=true,showLoops=true;
  int active=2;
  bool visible[3]={true,mapMode,true};
  const char* names[]={"Odometry","Registration","Registration + planes"};
  if (mapMode) {
    names[0]="KISS-ICP"; names[1]="Point-to-Point"; names[2]="GICP";
    if (comparison) {
      names[0]="GICP odometry"; names[1]="Online poses"; names[2]=backend=="ba" ? "LiDAR BA" : "Joint solution";
    }
    showPlanes=showLoops=false;
  }
  const V colors[]={{1,.46f,.15f},{.42f,.65f,1},{.1f,1,.77f}};
  const V palette[]={{1,.35f,.60f},{.35f,.9f,1},{.8f,.5f,1},{1,.65f,.15f},{.6f,1,.2f},{1,.25f,.16f}};
  float speed=1, residual=0, hz=10;
  std::ifstream rate(dir/"rate.txt");
  if (rate) rate>>hz;
  float mapSize=1.f, scanSize=2.f, planeSize=4.f;
  auto draw=[&]{
    const int target=map ? frame/5 : -1;
    while (mapEnd>target) viewer->remove_drawable("map"+std::to_string(mapEnd--));
    while (mapEnd<target) {
      int k=5*(++mapEnd);
      auto pts=scan(mapMode ? dir : root,k,mapMode);
      viewer->update_points("map"+std::to_string(mapEnd),pts,
        pixels(guik::FlatColor(.29f,.43f,.56f,1,tracks[active][k]),mapSize,false));
    }
    auto pts=scan(mapMode ? dir : root,frame,mapMode);
    viewer->update_points("scan",pts,pixels(guik::FlatColor(1,.88f,.30f,1,tracks[active][frame]),scanSize,true));
    viewer->update_coord("sensor",guik::VertexColor(tracks[active][frame]));
    for (int j=0;j<3;++j) {
      auto c=colors[j];
      if (visible[j] && frame>0)
        viewer->update_thin_lines(names[j],lines[j].front().data(),nullptr,frame+1,nullptr,0,true,3,
          guik::FlatColor(c.x(),c.y(),c.z()));
      else viewer->remove_drawable(names[j]);
    }
    int current=showPlanes ? frame : -1;
    while (current>=0 && std::all_of(planes[current].begin(),planes[current].end(),[](const auto& p){return p.empty();})) --current;
    if (current!=planeEnd) {
      planeEnd=current;
      for (int j=0;j<6;++j) {
        auto name="plane"+std::to_string(j);
        auto c=palette[j];
        if (current>=0 && !planes[current][j].empty())
          viewer->update_points(name,planes[current][j],pixels(guik::FlatColor(c.x(),c.y(),c.z()),planeSize,true));
        else viewer->remove_drawable(name);
      }
    }
    Points edges;
    if (showLoops) for (auto [a,b]:loops) if (b<=frame) {
      V x=lines[2][a],y=lines[2][b],mid=(x+y)/2+V(0,0,8);
      edges.insert(edges.end(),{x,mid,mid,y});
    }
    if (edges.empty()) viewer->remove_drawable("loops");
    else viewer->update_thin_lines("loops",edges,false,guik::FlatColor(1,.2f,.52f));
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
    for (int j=0;j<3;++j) {
      auto c=colors[j];
      ImGui::PushStyleColor(ImGuiCol_Text,ImVec4(c.x(),c.y(),c.z(),1));
      dirty |= ImGui::Checkbox(names[j],&visible[j]);
      ImGui::PopStyleColor();
    }
    dirty |= ImGui::Checkbox("Map (every 5th scan)",&map);
    if (mapMode) {
      if (ImGui::Combo("Map poses",&active,names,3)) {
        while (mapEnd>=0) viewer->remove_drawable("map"+std::to_string(mapEnd--));
        dirty=true;
      }
    } else {
      dirty |= ImGui::Checkbox("Plane observations",&showPlanes);
      dirty |= ImGui::Checkbox("Loop closures",&showLoops);
    }
    if (ImGui::SliderFloat("Map px",&mapSize,1,6,"%.1f"))
      for (int i=0;i<=mapEnd;++i)
        viewer->find_drawable("map"+std::to_string(i)).first->set_point_size_offset(mapSize);
    dirty |= ImGui::SliderFloat("Scan px",&scanSize,1,8,"%.1f");
    if (!mapMode && ImGui::SliderFloat("Plane px",&planeSize,1,10,"%.1f")) {
      planeEnd=-2;
      dirty=true;
    }
    for (auto [a,b]:loops) {
      auto title=std::to_string(a)+" - "+std::to_string(b);
      if (ImGui::SmallButton(title.c_str())) { frame=b; play=false; }
      ImGui::SameLine();
    }
    ImGui::NewLine();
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
