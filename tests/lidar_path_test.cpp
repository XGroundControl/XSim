// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#include "scene_fixture.hpp"
#include "systems/sensors.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace xsim {
struct TestComputeAccess {
  static void software(Sensors& owner) { owner.software_device_for_tests_ = true; }
};
} // namespace xsim
using namespace xsim;

namespace {
constexpr size_t count=8;
constexpr size_t width=360,height=16;
using Result=std::array<std::vector<uint8_t>,count>;
void expect(bool b,const char* why) {if(!b) throw std::runtime_error(why);}
bool software() {
  const char *env=std::getenv("LIBGL_ALWAYS_SOFTWARE");
  return env && std::string(env)=="1";
}
Json geometry() {
  return sceneFixture(Json{{"obstacles",Json::array({
      {{"type","box"},{"position",{0,0,-.6}},{"size",{50,50,.6}}},
      {{"type","box"},{"position",{4,1.2,1.75}},{"size",{1,7.75,3.1}}},
      {{"type","box"},{"position",{-3.25,-1,1}},{"size",{.8,7,2.12}}},
      {{"type","sphere"},{"position",{-1.5,3.7,.65}},{"radius",.6}}
  })}});
}
struct Run {
  Sensors sensors;
  std::vector<std::shared_ptr<Entity>> robots;
  Run(bool gpu, bool test, bool mixed) : sensors(geometry()) {
    if(test) TestComputeAccess::software(sensors);
    for(size_t i=0;i<count;i++) {
      auto e=std::make_shared<Entity>(parse_entity({{"name","uav"+std::to_string(i+1)},{"kind","scout"}}));
      e->id=5+i*11;e->alive=e->enabled=true;e->generation=1;
      const bool depth=mixed && i%2;
      e->sensor=sensors.prepare(e,{{"backend",gpu?"gpu":"cpu"},{"mode",depth?"depth":"raycast"},
         {"range",16},{"min_range",.18},{"h_res",width},{"v_res",height},
         {"width",121},{"height",23},{"rate_hz",10},{"h_fov_deg",depth?96:360},
         {"v_fov_deg",52},{"noise_std",mixed?.001:0.0},{"seed",25},
         {"scan_frame",mixed && i%3==1?"world_aligned":"body_attached"},
         {"world_bodies",true}});
      expect(e->sensor->accelerated==gpu && bool(e->sensor->cpu)!=gpu,"backend mismatch");
      robots.push_back(e);
    }
  }
  void scan(int tick,Result& out) {
    auto frame=std::make_shared<Frame>();
    frame->stamp=1000000000LL+500000000LL*tick;
    for(size_t i=0;i<count;i++) {
      auto &e=robots[i];State p;
      p.entity=e;p.enabled=true;p.key={e->id,e->generation};p.stamp=frame->stamp;
      const auto a=.0257*(tick%8)+i*.7853981633974483;
      p.position={1.35*std::cos(a),1.35*std::sin(a),.81+i*.049};
      p.orientation=Eigen::AngleAxisd(.17*i+.0147*(tick%8),Eigen::Vector3d::UnitZ());
      p.body_returns=true;p.body_radius=.157+i*.006;
      frame->states.push_back(p);
    }
    sensors.submit_frame(frame);
    const auto end=Clock::now()+std::chrono::seconds(4);
    for(size_t i=0;i<count;i++) {
      Sample sample;
      auto& e=robots[i];
      while(!Sensors::take(e->sensor,sample,out[i])) {
        if(e->sensor->errors || Clock::now()>=end) throw std::runtime_error(sensors.status().dump());
        std::this_thread::sleep_for(std::chrono::microseconds(20));
      }
      expect(sample.stamp==frame->stamp && sample.key.id==e->id &&
             sample.key.generation==e->generation,"cross-frame response");
      expect(!out[i].empty() && out[i].size()%16==0,"invalid tagged cloud");
    }
  }
};

struct Stats {
  uint64_t mismatches=0,static_hits=0,vehicle_hits=0;
  double error=0;
  void compare(const Result& gold,const Result& actual) {
    for(size_t i=0;i<count;i++) {
      const auto &a=gold[i],&b=actual[i];
      expect(a.size()==b.size(),"cloud count mismatch");
      for(size_t p=0;p<a.size();p+=16) {
        int32_t x,y;
        std::memcpy(&x,a.data()+p+12,4);std::memcpy(&y,b.data()+p+12,4);
        vehicle_hits+=x>=0;static_hits+=x<0;
        bool ok=x==y && x!=int(5+11*i);
        double squared=0;
        for(size_t j=0;j<3;++j) {
          float u,v;
          std::memcpy(&u,a.data()+p+4*j,4);std::memcpy(&v,b.data()+p+4*j,4);
          squared+=(double(u)-v)*(double(u)-v);
        }
        const auto d=std::sqrt(squared);
        if(!ok || !(d<=2.e-5)) ++mismatches;
        error=std::max(error,d);
      }
    }
  }
};
void moving_scene() {
  auto scene=sceneFixture({{"obstacles",Json::array({{{"type","box"},
      {"position",{4,0,0}},{"size",{1,4,4}}}})}});
  scene["document"]["obstacles"][0]["motion"]["type"]="constant_twist";
  Sensors sensors(scene);
  if(software()) TestComputeAccess::software(sensors);
  auto e=std::make_shared<Entity>(parse_entity({{"name","watcher"},{"kind","scout"}}));
  e->id=1;e->alive=e->enabled=true;e->generation=1;
  e->sensor=sensors.prepare(e,{{"backend","gpu"},{"h_fov_deg",10},{"v_fov_deg",10},
      {"h_res",4},{"v_res",2},{"range",30}});
  expect(sensors.bind_dynamic_scene("motion",1,"world",{"fixture-0"}),"scene binding");
  auto move=[&](double x){
    SceneObstaclePose pose;
    pose.id="fixture-0";
    pose.pose.position={x,0.,0.};
    pose.pose.orientation=Eigen::Quaterniond::Identity();
    expect(sensors.update_scene_state("world","motion",1,{pose}),"scene update");
  };
  move(4);
  const auto end=Clock::now()+std::chrono::seconds(5);
  while(!sensors.scene_ready()) {
    expect(Clock::now()<end,"dynamic scene bootstrap");
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  State state;
  state.entity=e;state.enabled=true;state.key={1,1};
  for(int tick=1;tick<=3;++tick) {
    if(tick==2) move(8);
    state.stamp=tick*1000000000LL;
    sensors.submit(state);
    Sample sample;
    std::vector<uint8_t> cloud;
    while(!Sensors::take(e->sensor,sample,cloud)) {
      expect(Clock::now()<end && !e->sensor->errors,"dynamic observation");
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    expect(sample.scene_version==(tick==3?2u:1u) && !cloud.empty(),"wrong scene revision");
    float x;
    std::memcpy(&x,cloud.data(),sizeof(x));
    expect(std::abs(x-(tick==3?7.5:3.5))<1.e-5,"stale moving obstacle");
  }
}
void suite() {
  moving_scene();
  if(software()) {
    bool rejected=false;
    try {Run forbidden(true,false,false);} catch (const std::runtime_error&) {rejected=true;}
    expect(rejected,"software fallback accepted");
  }
  for(const bool mixed:{false,true}) {
    Run a(false,false,mixed);Run b(true,software(),mixed);
    Stats stats;Result x,y;
    bool rejected=false;
    try {b.sensors.prepare(b.robots[0],{{"backend","gpu"},{"mode","penetrating"}});}
    catch(const std::invalid_argument&){rejected=true;}
    expect(rejected,"penetrating sensor silently changed semantics");
    for(int t=0;t<10;t++) {
      if(t==4) {
        ++a.robots[2]->generation;++b.robots[2]->generation;
      }
      a.scan(t,x);b.scan(t,y);stats.compare(x,y);
    }
    expect(!stats.mismatches && stats.static_hits && stats.vehicle_hits,"wrong observations");
    std::cout<<"matched static="<<stats.static_hits<<" vehicles="<<stats.vehicle_hits<<" max="<<stats.error<<'\n';
    b.sensors.stop();
    b.sensors.stop();
  }
}
void bench(int seconds) {
  std::array<Result,8> reference;
  {
    Run a(false,false,false);
    for(int i=0;i<8;i++) a.scan(i,reference[i]);
  }
  Run b(true,software(),false);
  Result out;
  b.scan(0,out);
  std::vector<double> latencies;
  Stats stats;
  const auto end=Clock::now()+std::chrono::seconds(seconds);
  int step=0;
  do {
    ++step;
    auto start=Clock::now();b.scan(step,out);
    latencies.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
    stats.compare(reference[step%8],out);
  }while(Clock::now()<end);
  for(const auto &e:b.robots)
    expect(e->sensor->computed_scans==uint64_t(step+1) && !e->sensor->errors,"skipped or cached scan");
  expect(stats.vehicle_hits && stats.static_hits,"insufficient scene contacts");
  std::sort(latencies.begin(),latencies.end());
  auto p=[&](size_t n){return latencies[(latencies.size()*n+99)/100-1];};
  auto &device=*b.robots.front()->sensor;
  std::cout<<std::fixed<<std::setprecision(12)
           <<"{\"schema\":\"xgc.lidar-bench.v1\",\"vendor\":"<<std::quoted(device.vendor)
           <<",\"renderer\":"<<std::quoted(device.renderer)
           <<",\"robots\":8,\"frames\":"<<step<<",\"beams\":"<<step*count*width*height
           <<",\"mismatches\":"<<stats.mismatches<<",\"p50_ms\":"<<p(50)
           <<",\"p95_ms\":"<<p(95)<<",\"p99_ms\":"<<p(99)<<",\"max_error_m\":"<<stats.error<<"}\n";
  expect(!stats.mismatches,"sensor output mismatch");
}
}
int main(int argc,char **argv) {
  try {
    if(argc==2 && std::string(argv[1])=="--software" && software()) {suite();return 0;}
    if(argc==3 && std::string(argv[1])=="--seconds") {
      expect(!software(),"Hardware benchmark requires a hardware renderer");
      std::size_t used=0;
      auto seconds=std::stoi(argv[2],&used);
      expect(used==std::string(argv[2]).size() && seconds>=5 && seconds<=120,"time limit");
      bench(seconds);return 0;
    }
    return 2;
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
