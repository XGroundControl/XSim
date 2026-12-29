// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#include <xsim/lidar/compute.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <utility>

using namespace xsim::lidar;
using Clock=std::chrono::steady_clock;
using O=scene::Obstacle;
using Vec=Eigen::Vector3d;
using Q=Eigen::Quaterniond;
using Map=std::shared_ptr<const scene::LidarScene>;
using Batch=std::vector<Capture>;
using Results=std::vector<Observation>;

namespace {
void require(bool value,const char *message) {
    if(!value) throw std::runtime_error(message);
}
Device lane() {
    const char* flag=std::getenv("LIBGL_ALWAYS_SOFTWARE");
    return flag && std::string(flag)=="1"?Device::SoftwareTest:Device::Hardware;
}
Map map_of(std::vector<O> v) {return std::make_shared<scene::LidarScene>(v,0.5);}
Q spin(double angle,Vec axis=Vec::UnitZ()) {return Q(Eigen::AngleAxisd(angle,axis.normalized()));}

Map mixed() {
    std::vector<O> world{
        O::box({0,0,-0.6},{32,30,0.6}),
        O::sphere({1.7,3.8,1.3},0.45),
        O::box({-3,1.45,2.6},{0.6,2.2,3.7},spin(0.31,{1,2,1})),
        O::capsule({2.9,-3.3,1.3},.45,1.4,spin(.88,{.4,1,.8})),
        O::cylinder({3.7,.2,.9},.62,2.6,spin(.31,{1.3,.4,.12})),
        O::ellipsoid({-1.1,-3.1,1.4},{1.2,.55,.35},spin(.4,{1,1,2})),
        O::convexHull({{-.6,0,0},{0,-.8,0},{0,.7,0},{.3,0,0},{0,0,2}}, {1.7,.7,0},spin(.15))
    };
    for(int k=0;k<36;k++) {
        double a=k*.17453292519943295, r=7+.2*(k%7);
        world.push_back(O::box({r*std::cos(a),r*std::sin(a),1.5},{.31,.42,4.},spin(.2*k)));
    }
    return map_of(std::move(world));
}
Batch fleet(unsigned tick) {
    Batch batch(8);
    for(unsigned i=0;i<8;++i) {
        auto& c=batch[i];
        double a=.7853981633974483*i+.031*tick;
        c.position={1.12*std::cos(a),1.12*std::sin(a),.88+.051*i};
        c.attitude=spin(.311*i-.056*tick)*spin(.02*i,Vec::UnitY());
        c.stamp_ns=4000000000ULL+10000000ULL*tick+5000*i;
        c.sequence=tick;
    }
    for(unsigned i=0;i<8;i++)
        for(unsigned j=0;j<8;j++)
            if(i!=j) batch[i].peers.push_back({int(77+37*j),batch[j].position,.19});
    return batch;
}
struct Oracle {
    std::vector<std::unique_ptr<scene::WorldLidar>> sensors;
    Oracle(const Map& m,const scene::SensorConfig& config) {
        for(int i=0;i<8;i++) {
            auto cpu=std::make_unique<scene::WorldLidar>(config);
            cpu->setScene(m);
            sensors.push_back(std::move(cpu));
        }
    }
    Results measure(const Batch& batch) {
        Results result(batch.size());
        for(std::size_t i=0;i<batch.size();i++){
            const auto &c=batch[i];auto &dest=result[i];
            dest.sequence=c.sequence; dest.stamp_ns=c.stamp_ns;
            sensors.at(i)->scanBeamsInto(c.position,c.attitude,c.peers,&dest.beams);
        }
        return result;
    }
};
struct Diff {
    std::uint64_t beams=0, mismatches=0, body_hits=0, hits=0;
    double peak=0;
    void check(const Results& expected,const Results& got) {
        require(expected.size()==got.size(),"row count");
        for(std::size_t i=0;i<expected.size();++i) {
            require(expected[i].stamp_ns==got[i].stamp_ns && expected[i].sequence==got[i].sequence,"capture mixup");
            const auto& a=expected[i].beams;const auto& b=got[i].beams;
            require(a.size()==b.size() && a.origin==b.origin,"scan layout");
            beams+=a.size();
            for(std::size_t k=0;k<a.size();k++) {
                const auto error=std::abs(a.range[k]-b.range[k]);
                peak=std::max(peak,error);
                hits+=a.hit[k];body_hits+=a.vehicle_id[k]>=0;
                if(a.hit[k]!=b.hit[k] || a.vehicle_id[k]!=b.vehicle_id[k] ||
                   !(error<=1.e-7) || !((a.direction[k]-b.direction[k]).norm()<=1.e-12)) {
                    if(++mismatches<5)
                        std::cerr<<"slot "<<i<<" beam "<<k<<": "<<int(a.hit[k])<<" "<<a.range[k]<<" "<<a.vehicle_id[k]
                                 <<" vs "<<int(b.hit[k])<<" "<<b.range[k]<<" "<<b.vehicle_id[k]<<'\n';
                }
            }
        }
    }
};
void verify() {
    auto map=mixed();
    Diff diff;
    for(int i=0;i<4;++i) {
        scene::SensorConfig config;
        config.h_res=213;config.v_res=17;config.min_range=.12;
        if(i&1) {config.mode=scene::SensorConfig::kDepthFrustum;config.width=71;config.height=39;config.h_fov_deg=97;}
        if(i&2) {config.scan_frame=scene::ScanFrame::WorldAligned;config.noise_std=.03;config.seed=377;}
        Compute gpu(config,map,lane());Oracle oracle(map,config);
        Results got;
        for(int tick=0;tick<4;tick++) {
            auto inputs=fleet(tick);
            auto gold=oracle.measure(inputs);
            gpu.scan(inputs,got);diff.check(gold,got);
            std::reverse(inputs.begin(),inputs.end());std::reverse(gold.begin(),gold.end());
            gpu.scan(inputs,got);diff.check(gold,got);
        }
        gpu.scan({},got);require(got.empty(),"stale empty batch");
    }
    require(diff.mismatches==0 && diff.body_hits!=0 && diff.hits>diff.body_hits,"reference discrepancy");
    {
        scene::SensorConfig config;
        config.h_res=config.v_res=1;config.h_fov_deg=35;config.min_range=.5;config.range=5.;
        auto empty=map_of({});
        Compute gpu(config,empty,lane());
        Results got;
        Batch in(1);
        auto point=[&](Map m,double r,bool hit,int id) {
            gpu.set_scene(std::move(m));gpu.scan(in,got);
            const auto &b=got.front().beams;
            require(b.size()==1 && b.hit[0]==hit && b.vehicle_id[0]==id && std::abs(b.range[0]-r)<1.e-9,
                    "single-return boundary");
        };
        point(empty,5.,false,-1);
        point(map_of({O::box({5.5,0,0},{1,1,1})}),5.,true,-1);
        point(map_of({O::sphere({.75,0,0},.25)}),.5,true,-1);
        point(map_of({O::sphere({0,0,0},1)}),1.,true,-1);
        point(map_of({O::capsule({0,0,0},1,2)}),1.,true,-1);
        point(map_of({O::cylinder({0,0,0},1,2)}),1.,true,-1);
        in[0].peers={{310,{2,0,0},.25},{98,{2,0,0},.25}};
        point(empty,1.75,true,310);
        point(map_of({O::sphere({2,0,0},.25)}),1.75,true,-1);
        point(map_of({O::box({.25,0,0},{.25,1,1})}),0.,false,-1);
        bool refused=false;
        try {gpu.set_scene(nullptr);}catch(const std::invalid_argument&){refused=true;}
        require(refused,"missing scene accepted");
        gpu.scan(in,got);require(!got[0].beams.hit[0] && got[0].beams.range[0]==0,"scene rollback");
        bool blocked=false;
        std::thread wrong([&]{try{gpu.scan(in,got);}catch(const std::logic_error&){blocked=true;}});
        wrong.join();require(blocked,"thread ownership");
        in.front().position.x()=std::numeric_limits<double>::quiet_NaN();refused=false;
        try{gpu.scan(in,got);}catch(const std::invalid_argument&){refused=true;}
        require(refused,"NaN pose accepted");
    }
    scene::SensorConfig c;c.mode=scene::SensorConfig::kPenetrating;
    bool denied=false;
    try{Compute invalid(c,map,lane());}catch(const std::invalid_argument&){denied=true;}
    require(denied,"silent mode substitution");
    if(lane()==Device::SoftwareTest) {
        bool blocked=false;
        try{Compute forbidden(scene::SensorConfig{},map);}catch(const std::runtime_error&){blocked=true;}
        require(blocked,"software was counted as a hardware device");
    }
    std::cout<<"checked "<<diff.beams<<" rays with "<<diff.body_hits<<" peer contacts. peak "<<diff.peak<<'\n';
}
void bench(int seconds) {
    auto map=mixed();
    scene::SensorConfig config;config.h_res=360;config.v_res=16;config.v_fov_deg=54;
    config.min_range=.1;
    Compute gpu(config,map,lane());Oracle oracle(map,config);
    std::vector<Batch> poses;std::vector<Results> expected;
    Results out;
    for(int i=0;i<8;++i) {
        poses.push_back(fleet(i));
        expected.push_back(oracle.measure(poses.back()));
    }
    gpu.scan(poses.front(),out);
    std::vector<double> durations;
    Diff diff;
    const auto stop=Clock::now()+std::chrono::seconds(seconds);
    do {
        const auto k=durations.size()%poses.size();
        auto start=Clock::now();gpu.scan(poses[k],out);
        durations.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
        diff.check(expected[k],out);
    }while(Clock::now()<stop);
    require(diff.body_hits && diff.hits>diff.body_hits,"empty oracle");
    std::sort(durations.begin(),durations.end());
    auto p=[&](std::size_t percentile){return durations[(durations.size()*percentile+99)/100-1];};
    std::cout<<std::fixed<<std::setprecision(12)
             <<"{\"schema\":\"xgc.lidar-bench.v1\",\"vendor\":"<<std::quoted(gpu.vendor())
             <<",\"renderer\":"<<std::quoted(gpu.renderer())
             <<",\"robots\":8,\"frames\":"<<durations.size()<<",\"beams\":"<<diff.beams
             <<",\"mismatches\":"<<diff.mismatches<<",\"p50_ms\":"<<p(50)
             <<",\"p95_ms\":"<<p(95)<<",\"p99_ms\":"<<p(99)<<",\"max_error_m\":"<<diff.peak<<"}\n";
    require(diff.mismatches==0,"wrong beam");
}
} // namespace

int main(int argc,char**argv) {
    try {
        if(argc==2 && std::string(argv[1])=="--verify") {verify();return 0;}
        if(argc==3 && std::string(argv[1])=="--seconds") {
            std::size_t used=0;int seconds=std::stoi(argv[2],&used);
            require(used==std::string(argv[2]).size() && seconds>=5 && seconds<=120,"time limit");
            require(lane()==Device::Hardware,"Hardware benchmark requires a hardware renderer");
            bench(seconds);return 0;
        }
        return 2;
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
