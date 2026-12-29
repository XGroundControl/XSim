// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#include <xsim/lidar/compute.hpp>
#include "geometry.hpp"
#include "headless.hpp"
#include "kernel.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace xsim::lidar {
namespace {
using namespace detail;
struct Storage {
    GLuint buffer=0;
    std::size_t capacity=0;
    Storage() {glGenBuffers(1,&buffer);check_gl("Allocate storage");}
    ~Storage() {glDeleteBuffers(1,&buffer);}
    Storage(const Storage&)=delete;
    Storage& operator=(const Storage&)=delete;
    void exchange(Storage& other) noexcept {
        std::swap(buffer,other.buffer); std::swap(capacity,other.capacity);
    }
    void allocate(std::size_t bytes, const void *source, GLenum usage) {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER,buffer);
        // Binding a zero-sized unsized array is not portable across drivers.
        if(capacity<bytes || !capacity) {
            const auto next=std::max<std::size_t>(bytes,256);
            glBufferData(GL_SHADER_STORAGE_BUFFER,static_cast<GLsizeiptr>(next),nullptr,usage);
            check_gl("Resize storage");
            capacity=next;
        }
        if(source && bytes) {
            glBufferSubData(GL_SHADER_STORAGE_BUFFER,0,static_cast<GLsizeiptr>(bytes),source);
            check_gl("Upload data");
        }
    }
    template<class T> void upload(const std::vector<T>& data,std::size_t limit, GLenum usage=GL_STATIC_DRAW) {
        if(data.size()>limit/sizeof(T)) throw std::length_error("LiDAR storage exceeds device limit");
        allocate(data.size()*sizeof(T), data.data(),usage);
    }
    void bind(GLuint slot) const {glBindBufferBase(GL_SHADER_STORAGE_BUFFER,slot,buffer);}
};

struct Program {
    GLuint program=0;
    GLint rays=-1,tree=-1,horizon=-1;
    Program() {
        auto shader=glCreateShader(GL_COMPUTE_SHADER);
        try {
            const char *src=first_return_glsl;
            glShaderSource(shader,1,&src,nullptr);
            glCompileShader(shader);
            GLint ok=0;
            glGetShaderiv(shader,GL_COMPILE_STATUS,&ok);
            char log[4096]{};
            if(!ok) {
                glGetShaderInfoLog(shader,sizeof(log),nullptr,log);
                throw std::runtime_error(std::string("Compute shader compile failed: ")+log);
            }
            program=glCreateProgram();
            glAttachShader(program,shader);
            glLinkProgram(program);
            glGetProgramiv(program,GL_LINK_STATUS,&ok);
            if(!ok) {
                glGetProgramInfoLog(program,sizeof(log),nullptr,log);
                throw std::runtime_error(std::string("Compute link failed: ")+log);
            }
            glDetachShader(program,shader);
            glUseProgram(program);
            rays=glGetUniformLocation(program,"rays");
            tree=glGetUniformLocation(program,"treeSize");
            horizon=glGetUniformLocation(program,"horizon");
            if(rays<0 || tree<0 || horizon<0) throw std::runtime_error("LiDAR kernel ABI mismatch");
            check_gl("Link compute kernel");
        } catch(...) {glDeleteShader(shader);glDeleteProgram(program);throw;}
        glDeleteShader(shader);
    }
    ~Program(){glDeleteProgram(program);}
    Program(const Program&)=delete;
    Program& operator=(const Program&)=delete;
};

scene::SensorConfig validated(scene::SensorConfig c) {
    scene::resolveSensorConfig(&c);
    if(c.mode!=scene::SensorConfig::kRaycast && c.mode!=scene::SensorConfig::kDepthFrustum)
        throw std::invalid_argument("First-return device requires raycast or depth mode");
    if(c.range>1.e12) throw std::invalid_argument("Range outside supported metric domain");
    const std::uint64_t n=(c.mode==scene::SensorConfig::kRaycast)?
        std::uint64_t(c.h_res)*c.v_res:std::uint64_t(c.width)*c.height;
    if(n==0 || n>4000000) throw std::length_error("Unsupported LiDAR beam count");
    return c;
}
} // namespace

struct Compute::Impl {
    scene::SensorConfig config;
    std::shared_ptr<const scene::BeamPattern> pattern;
    std::shared_ptr<const scene::LidarScene> current;
    Headless gl;
    Program kernel;
    Storage nodes,solids,directions,poses,peers,returns,planes;
    std::size_t max_storage=0;
    GLuint tree_size=0;
    GLint max_rows=0, max_groups=0;
    std::vector<Pose> batch;
    std::vector<Peer> fleet;
    std::vector<Pair> raw;
    std::vector<Eigen::Matrix3d> rotations;
    scene::RangeNoise noise;

    Impl(scene::SensorConfig c,Device mode): config(validated(c)),pattern(scene::BeamPattern::make(config)),
        gl(mode==Device::SoftwareTest) {
        GLint64 block=0;
        glGetInteger64v(GL_MAX_SHADER_STORAGE_BLOCK_SIZE,&block);
        GLint& groups=max_groups;
        glGetIntegeri_v(GL_MAX_COMPUTE_WORK_GROUP_COUNT,0,&groups);
        glGetIntegeri_v(GL_MAX_COMPUTE_WORK_GROUP_COUNT,1,&max_rows);
        check_gl("Device limits");
        if(block<=0 || groups<=0 || max_rows<=0 || (pattern->size()+63)/64>std::size_t(groups))
            throw std::length_error("LiDAR pattern exceeds dispatch limit");
        max_storage=static_cast<std::size_t>(std::min<GLint64>(block,128*1024*1024));
        std::vector<V4> axes;
        axes.reserve(pattern->size());
        for(const auto& d:pattern->directions()) axes.push_back(pack(d));
        directions.upload(axes,max_storage);
    }
    void configure(scene::SensorConfig next) {
        gl.check();
        next=validated(next);
        if(!pattern->matches(next)) {
            auto beams=scene::BeamPattern::make(next);
            if((beams->size()+63)/64>std::size_t(max_groups))
                throw std::length_error("LiDAR pattern exceeds dispatch limit");
            std::vector<V4> axes;
            axes.reserve(beams->size());
            for(const auto& d:beams->directions()) axes.push_back(pack(d));
            Storage replacement;
            replacement.upload(axes,max_storage);
            directions.exchange(replacement);
            pattern=std::move(beams);
        }
        config=next;
    }
    void set_scene(std::shared_ptr<const scene::LidarScene> next) {
        gl.check();
        if(!next) throw std::invalid_argument("Empty scene handle");
        if(next==current) return;
        Geometry index(*next);
        // Commit all GPU resources together. A rejected replacement leaves
        // the previous revision usable and does not change its timestamp.
        Storage a,b,c;
        a.upload(index.nodes,max_storage);
        b.upload(index.solids,max_storage);
        c.upload(index.planes,max_storage);
        nodes.exchange(a);solids.exchange(b);planes.exchange(c);
        tree_size=static_cast<GLuint>(index.nodes.size());
        current=std::move(next);
    }
    void prepare(const std::vector<Capture>& inputs) {
        if(inputs.size()>std::size_t(max_rows) ||
           inputs.size()>max_storage/sizeof(Pair)/pattern->size())
            throw std::length_error("LiDAR batch too large");
        batch.clear();fleet.clear();rotations.clear();
        for(const auto &p:inputs) {
            if(!p.position.allFinite() || !p.attitude.coeffs().allFinite() ||
               std::abs(p.attitude.squaredNorm()-1)>1.e-6)
                throw std::invalid_argument("Invalid scan pose");
            if(p.peers.size()>max_storage/sizeof(Peer)-fleet.size()) throw std::length_error("Peer budget exceeded");
            Eigen::Matrix3d m=Eigen::Matrix3d::Identity();
            if(config.scan_frame==scene::ScanFrame::BodyAttached) m=p.attitude.toRotationMatrix();
            rotations.push_back(m);
            batch.push_back({pack(p.position,double(fleet.size())),pack(m.col(0),double(p.peers.size())),
                             pack(m.col(1)),pack(m.col(2))});
            for(const auto& b:p.peers) {
                if(!b.position.allFinite() || !(b.radius>0.) || !std::isfinite(b.radius) || b.id<0)
                    throw std::invalid_argument("Invalid peer");
                fleet.push_back({pack(b.position,b.radius),{double(b.id),0,0,0}});
            }
        }
        poses.upload(batch,max_storage,GL_STREAM_DRAW);
        peers.upload(fleet,max_storage,GL_STREAM_DRAW);
        raw.resize(batch.size()*pattern->size());
        returns.allocate(raw.size()*sizeof(Pair),nullptr,GL_STREAM_READ);
    }
    void trace() {
        glUseProgram(kernel.program);
        nodes.bind(0);solids.bind(1);directions.bind(2);poses.bind(3);peers.bind(4);returns.bind(5);planes.bind(6);
        glUniform1ui(kernel.rays,static_cast<GLuint>(pattern->size()));
        glUniform1ui(kernel.tree,tree_size);
        glUniform1d(kernel.horizon,config.range);
        glDispatchCompute(static_cast<GLuint>((pattern->size()+63)/64),static_cast<GLuint>(batch.size()),1);
        glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER,returns.buffer);
        glGetBufferSubData(GL_SHADER_STORAGE_BUFFER,0,static_cast<GLsizeiptr>(raw.size()*sizeof(Pair)),raw.data());
        check_gl("First returns");
    }
    void scan(const std::vector<Capture>& inputs,std::vector<Observation>& output) {
        gl.check();
        if(inputs.empty()){output.clear();return;}
        prepare(inputs);
        trace();
        output.resize(inputs.size());
        for(std::size_t row=0;row<inputs.size();++row) {
            const auto& r=inputs[row];
            auto& sample=output[row];
            sample.stamp_ns=r.stamp_ns;sample.sequence=r.sequence;
            auto &beams=sample.beams;
            beams.clear();beams.origin=r.position;beams.reserve(pattern->size());
            const bool noisy=config.noise_std>0;
            if(noisy) noise.reseed(config.seed,r.sequence,config.noise_std);
            for(std::size_t k=0;k<pattern->size();++k) {
                const auto &t=raw[row*pattern->size()+k];
                const Vec d=rotations[row]*pattern->directions()[k];
                if(t.id==-2.) {beams.append(d,config.range,false,-1);continue;}
                if(!std::isfinite(t.distance) || t.distance<0 || t.distance>config.range ||
                   !(t.id>=-1 && t.id<=std::numeric_limits<int>::max()) || t.id!=std::floor(t.id))
                    throw std::runtime_error("Invalid LiDAR device result");
                const double range=t.distance+(noisy?noise():0.);
                const bool hit=t.distance>=config.min_range && range>=config.min_range &&
                               range<=config.range && (!noisy || range>0);
                beams.append(d,hit?range:0.,hit,hit?int(t.id):-1);
            }
        }
    }
};

Compute::Compute(scene::SensorConfig c,std::shared_ptr<const scene::LidarScene> map,Device mode):
    impl_(std::make_unique<Impl>(c,mode)) {impl_->set_scene(std::move(map));}
Compute::~Compute()=default;
void Compute::configure(scene::SensorConfig c) {impl_->configure(c);}
void Compute::set_scene(std::shared_ptr<const scene::LidarScene> m) {impl_->set_scene(std::move(m));}
void Compute::scan(const std::vector<Capture>& r,std::vector<Observation>& o) {impl_->scan(r,o);}
std::size_t Compute::rays() const noexcept {return impl_->pattern->size();}
const std::string &Compute::vendor() const noexcept {return impl_->gl.vendor();}
const std::string &Compute::renderer() const noexcept {return impl_->gl.renderer();}
} // namespace xsim::lidar
