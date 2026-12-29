// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#pragma once

#include <EGL/egl.h>
#include <EGL/eglext.h>
#define GL_GLEXT_PROTOTYPES
#include <GL/glcorearb.h>
#include <array>
#include <cctype>
#include <stdexcept>
#include <string>
#include <thread>
#include <mutex>
#include <map>

namespace xsim::lidar {
inline void check_gl(const char *operation) {
    const auto err = glGetError();
    if(err != GL_NO_ERROR)
        throw std::runtime_error(std::string(operation) + " GL error " + std::to_string(err));
}

// Use a private context on the calling worker. Never steal an application's
// current graphics context, or silently move a requested hardware job to Mesa.
class Headless {
    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLContext context_ = EGL_NO_CONTEXT;
    const std::thread::id owner_ = std::this_thread::get_id();
    std::string renderer_, vendor_;

    // EGL devices return the same display handle to simultaneous worlds.
    // A departing world must not terminate a display in use by another one.
    inline static std::mutex display_mutex;
    inline static std::map<EGLDisplay,std::size_t> leases;
    bool acquire(EGLDisplay display) {
        if(display==EGL_NO_DISPLAY) return false;
        std::lock_guard<std::mutex> lock(display_mutex);
        auto& n=leases[display];
        if(!n && !eglInitialize(display,nullptr,nullptr)) {leases.erase(display);return false;}
        ++n;
        display_=display;
        return true;
    }
    void release() noexcept {
        if(display_ != EGL_NO_DISPLAY) {
            if(context_ != EGL_NO_CONTEXT) {
                if(eglGetCurrentContext() == context_)
                    eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
                eglDestroyContext(display_, context_);
            }
            std::lock_guard<std::mutex> lock(display_mutex);
            auto it=leases.find(display_);
            if(it!=leases.end() && --it->second==0) {
                eglTerminate(display_);
                leases.erase(it);
            }
        }
        display_ = EGL_NO_DISPLAY;
        context_ = EGL_NO_CONTEXT;
    }

    bool open(EGLDisplay candidate, bool software) {
        if(!acquire(candidate)) return false;
        const EGLint selection[] = {EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,
                                    EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_NONE};
        EGLConfig config{};
        EGLint count=0;
        if(!eglChooseConfig(display_,selection,&config,1,&count) || !count) return false;
        if(!eglBindAPI(EGL_OPENGL_API)) return false;
        const EGLint attr[]={EGL_CONTEXT_MAJOR_VERSION,4,EGL_CONTEXT_MINOR_VERSION,3,
            EGL_CONTEXT_OPENGL_PROFILE_MASK,EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT,EGL_NONE};
        context_=eglCreateContext(display_,config,EGL_NO_CONTEXT,attr);
        if(context_==EGL_NO_CONTEXT ||
           !eglMakeCurrent(display_,EGL_NO_SURFACE,EGL_NO_SURFACE,context_)) return false;
        const auto *v=glGetString(GL_VENDOR), *r=glGetString(GL_RENDERER);
        if(!v || !r) return false;
        vendor_=reinterpret_cast<const char*>(v);
        renderer_=reinterpret_cast<const char*>(r);
        std::string key=renderer_;
        for(char &c:key) c=static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        bool emulated=false;
        for(const char *name:{"llvmpipe","softpipe","swrast","swiftshader","lavapipe","software","cpu"})
            if(key.find(name)!=std::string::npos) emulated=true;
        return software==emulated;
    }
  public:
    explicit Headless(bool software) {
        if(eglGetCurrentContext()!=EGL_NO_CONTEXT)
            throw std::runtime_error("LiDAR needs a dedicated compute worker");
        auto get=reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
        if(!get) throw std::runtime_error("EGL platforms unavailable");
        try {
            if(software) {
                if(open(get(EGL_PLATFORM_SURFACELESS_MESA,nullptr,nullptr),true)) return;
            } else {
                auto enumerate=reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
                std::array<EGLDeviceEXT,16> devices{};
                EGLint n=0;
                if(enumerate && enumerate(static_cast<EGLint>(devices.size()),devices.data(),&n)) {
                    for(EGLint i=0;i<n;++i) {
                        if(open(get(EGL_PLATFORM_DEVICE_EXT,devices[i],nullptr),false)) return;
                        release();
                    }
                }
            }
            throw std::runtime_error(software ? "No software test renderer" : "No hardware OpenGL 4.3 device");
        } catch(...) {release();throw;}
    }
    ~Headless() { release(); }
    Headless(const Headless&)=delete;
    Headless& operator=(const Headless&)=delete;
    void check() const {
        if(std::this_thread::get_id()!=owner_ || eglGetCurrentContext()!=context_)
            throw std::logic_error("LiDAR accessed outside its compute worker");
    }
    const std::string &vendor() const noexcept {return vendor_;}
    const std::string &renderer() const noexcept {return renderer_;}
};
} // namespace xsim::lidar
