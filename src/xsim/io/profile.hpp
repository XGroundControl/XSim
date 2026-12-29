// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#pragma once
#include "config.hpp"
#include "telemetry_rates.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace xsim::profile {
constexpr int step_ms=1, output_ms=5, command_ms=5;
constexpr int max_step_ms=10, max_telemetry_hz=1000;
constexpr double lidar_hz=10, range_m=20, horizontal_deg=360, vertical_deg=30;
constexpr int columns=360, rows=32;
constexpr double max_lidar_hz=100;
constexpr unsigned default_sensor_timeout_ms=10000;
constexpr unsigned max_sensor_timeout_ms=600000;
constexpr std::size_t max_bytes=8u<<20;

inline std::string select_io(const std::string& requested,bool ros) {
  if(requested.empty() || requested=="auto") return ros?"ros":"none";
  if(requested!="ros" && requested!="hybrid" && requested!="none" && requested!="shm")
    throw std::invalid_argument("unsupported --io-mode: "+requested);
  if(!ros && (requested=="ros" || requested=="hybrid"))
    throw std::invalid_argument("ROS IO boundary is not compiled in this xsim binary");
  return requested;
}
inline Json describe(bool ros,bool compute) {
  Json modes={"auto","none","shm"};
  if(ros){modes.push_back("ros");modes.push_back("hybrid");}
  Json backends={"cpu","auto"};
  if(compute) backends.push_back("gpu");
  Json groups={{"fs150",{"localization","local","imu","imu_raw","state","extended_state","target"}},
               {"scout",{"localization","imu_raw"}},{"mecanum",{"localization","imu"}}};
  return {
    {"schema","xsim.capabilities.v1"},
    {"protocol","simulation.v1"},{"stdin","frozen-session"},{"stdin_limit_bytes",max_bytes},
    {"topologies",{"centralized","slot","hil"}},{"io_modes",modes},{"auto_io",select_io("auto",ros)},
    {"process_control","unix"},{"ros_compiled",ros},{"compute_compiled",compute},
    {"measure_ms",{{"min",100},{"max",600000},{"stage","server"}}},
    {"scene_parameters",{
      {"modelStepMs",{{"default",step_ms},{"min",1},{"max",max_step_ms}}},
      {"outputPeriodMs",{{"default",output_ms},{"min",1}}},
      {"commandPollMs",{{"default",command_ms},{"min",1}}},
      {"telemetryRatesHz",{{"default",TelemetryRates{}.json()},{"exclusive_min",0},{"max",max_telemetry_hz}}},
      {"pointCloudBackend",{{"default","auto"},{"choices",backends},{"auto_selects","cpu"}}}
    }},
    {"ros_groups_by_plant",groups},
    {"simple_lidar",{
      {"rateHz",lidar_hz},{"max_rate_hz",max_lidar_hz},{"rangeMeters",range_m},
      {"hFovDeg",horizontal_deg},{"vFovDeg",vertical_deg},{"hRes",columns},{"vRes",rows},
      {"depth_frustum",{{"hFovDeg",90},{"vFovDeg",60},{"hRes",160},{"vRes",120}}},
      {"max_resolution_per_axis",4096},{"max_range_m",200},{"gpu_max_beams",4000000},
      {"scanFrame","body_attached"},{"mode","raycast"},{"enabled",false},
      {"cpu_modes",{"raycast","depth_frustum","penetrating"}},
      {"gpu_modes",compute?Json::array({"raycast","depth_frustum"}):Json::array()}
    }},
    {"sensor_init_timeout_ms",{{"default",default_sensor_timeout_ms},{"min",1},{"max",max_sensor_timeout_ms}}}
  };
}

inline Json preview(const Json& config,const std::string& slot,bool hil,
                    const std::string& io,bool compute,const Json& bindings) {
  const bool ros=io=="ros" || io=="hybrid";
  const auto step=config.at("model_step_ns").get<int64_t>();
  const auto output=config.at("output_period_ns").get<int64_t>();
  const auto rates=TelemetryRates{}.patched(config.value("telemetry_rates_hz",Json::object()));
  const double ceiling=1.e9/double(output);
  const Json groups=describe(ros,compute).at("ros_groups_by_plant");
  Json plants=Json::array(),warnings=Json::array();
  if(config.at("entities").empty()) warnings.push_back("No simulated plants selected.");
  if(step>output) warnings.push_back("The nominal model step exceeds the output period.");
  if((output%step)!=0) warnings.push_back("The nominal step and output grid are not aligned.");
  for(const auto& item:config.at("entities")) {
    const std::string name=item.at("name");
    const std::string kind=item.at("kind");
    Json channels=Json::object();
    if(ros) {
      for(const auto& group:groups.at(kind)) {
        const std::string key=group.get<std::string>();
        const auto found=std::find(TelemetryRates::names.begin(),TelemetryRates::names.end(),key);
        if(found==TelemetryRates::names.end()) throw std::logic_error("Unknown telemetry channel");
        const auto i=std::size_t(found-TelemetryRates::names.begin());
        const auto hz=rates.hz[i];
        const auto period=rates.periods[i];
        const auto floor_frames=std::max<int64_t>(1,period/output);
        const auto ceil_frames=std::max<int64_t>(1,period/output+int64_t(period%output!=0));
        channels[key]={{"requested_hz",hz},{"ceiling_hz",std::min(hz,ceiling)},
          {"interval_on_grid_ms",Json::array({double(floor_frames)*output/1e6,double(ceil_frames)*output/1e6})},
          {"event_updates",key=="state" || key=="extended_state"}};
        if(hz>ceiling) warnings.push_back(name+"/"+key+" exceeds the snapshot frequency.");
      }
    }
    Json row={{"name",name},{"slot",bindings.at(name)},{"kind",kind},{"ros",channels}};
    if(item.contains("sensor")) {
      const auto &sensor=item.at("sensor");
      const std::string requested=sensor.at("backend");
      const auto mode=sensor.at("mode").get<std::string>();
      const bool accelerator=requested=="gpu";
      if(accelerator && !compute)
        throw std::invalid_argument("GPU sensing is unavailable in this CPU build. Select cpu or auto.");
      if(accelerator && mode=="penetrating")
        throw std::invalid_argument("Penetrating scans require cpu or auto");
      if(accelerator && sensor.at("h_res").get<int64_t>()*sensor.at("v_res").get<int64_t>()>4000000)
        throw std::invalid_argument("Unsupported LiDAR beam count");
      const double rate=sensor.at("rate_hz");
      if(rate>ceiling) warnings.push_back(name+"/lidar exceeds the snapshot frequency.");
      if(!ros) warnings.push_back(name+"/lidar has no ROS output in this IO mode.");
      row["lidar"]={{"mode",mode=="depth"?"depth_frustum":mode},
        {"backend",accelerator?"gpu":"cpu"},{"requested_hz",rate},
        {"ceiling_hz",std::min(rate,ceiling)},{"ros_output_enabled",ros},
        {"requested_backend",requested},{"topic",sensor.at("topic")},
        {"publish_beams",sensor.at("publish_beams")},{"scan_frame",sensor.value("scan_frame","body_attached")},
        {"horizontal_deg",sensor.at("h_fov_deg")},{"vertical_deg",sensor.at("v_fov_deg")},
        {"range_m",sensor.at("range")},{"min_range_m",sensor.value("min_range",0.)}};
      if(mode!="penetrating") {
        row["lidar"]["width"]=sensor.at("h_res");
        row["lidar"]["height"]=sensor.at("v_res");
      }
    }
    plants.push_back(std::move(row));
  }
  return {
      {"schema","xsim.preflight.v1"},{"topology",hil?"hil":slot.empty()?"centralized":"slot"},
      {"io",io},{"ros_clock",ros&&config.value("publish_clock",false)},
      {"model_step_ns",step},{"output_period_ns",output},{"command_poll_ns",config.at("input_poll_ns")},
      {"nominal_step_hz",1e9/double(step)},{"snapshot_ceiling_hz",ceiling},{"plants",plants},{"warnings",warnings},
      {"stage","configuration"},{"device_checked",false}
  };
}
} // namespace xsim::profile
