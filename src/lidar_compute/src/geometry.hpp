// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#pragma once
#include <xsim/lidar/compute.hpp>
#include <xgc_math/scene/polytope.hpp>

#include <algorithm>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace xsim::lidar::detail {
using Vec=Eigen::Vector3d;
struct alignas(32) V4 {double x,y,z,w;};
struct alignas(16) Pair {double distance,id;};
inline V4 pack(const Vec& p,double w=0) {return {p.x(),p.y(),p.z(),w};}
struct Solid {V4 centre_tag,extent,x,y,z;};
struct Node {V4 low_skip,high_leaf;};
struct Pose {V4 centre_first,x_count,y,z;};
struct Peer {V4 centre_radius,identity;};
static_assert(sizeof(V4)==32 && sizeof(Node)==64 && sizeof(Solid)==160 && sizeof(Pose)==128 &&
              sizeof(Peer)==64 && sizeof(Pair)==16,"Invalid std430 layout");

struct Bounds {
    Vec low=Vec::Constant(std::numeric_limits<double>::infinity());
    Vec high=-low;
    void grow(const Vec& p) {low=low.cwiseMin(p);high=high.cwiseMax(p);}
    void grow(const Bounds& b) {grow(b.low);grow(b.high);}
    double middle(int k) const {return (low[k]+high[k])*0.5;}
};

struct Geometry {
    std::vector<Solid> solids;
    std::vector<Node> nodes;
    std::vector<V4> planes;

    explicit Geometry(const scene::LidarScene& map) {
        const auto& items=map.obstacles();
        if(items.empty()) return;
        if(items.size()>500000) throw std::length_error("LiDAR scene exceeds shape budget");
        std::vector<Bounds> bounds(items.size());
        using O=scene::Obstacle;
        for(std::size_t i=0;i<items.size();++i) {
            const auto& o=items[i];
            Eigen::Matrix3d m=o.orientation.normalized().toRotationMatrix();
            V4 shape{};
            int tag;
            Vec half=Vec::Zero();
            switch(o.type) {
            case O::kBox: tag=0;half=o.size*0.5;shape=pack(half);break;
            case O::kSphere: tag=1;half=Vec::Constant(o.radius);shape=pack(half);break;
            case O::kCylinder:
            case O::kCapsule:
                tag=o.type==O::kCapsule?3:2;
                half=Vec(o.radius,o.radius,0.5*o.height+(tag==3?o.radius:0));
                shape={o.radius,0.5*o.height,0,0};
                break;
            case O::kEllipsoid:tag=4;half=o.size;shape=pack(half);break;
            case O::kConvex: {
                tag=5;
                auto hull=scene::buildPolytope(o.vertices);
                const auto first=planes.size();
                if(hull.planes.size()>4000000-first) throw std::length_error("LiDAR plane budget exceeded");
                for(auto &f:hull.planes) planes.push_back(pack(f.n,f.d));
                shape={static_cast<double>(first),static_cast<double>(hull.planes.size()),0,0};
                for(auto &p:hull.vertices) bounds[i].grow(o.position+m*p);
                break;
            }
            default:throw std::invalid_argument("Unsupported solid for hardware LiDAR");
            }
            if(tag!=5) {
                Vec margin=m.cwiseAbs()*half;
                bounds[i].grow(o.position-margin);
                bounds[i].grow(o.position+margin);
            }
            if(!bounds[i].low.allFinite() || !bounds[i].high.allFinite())
                throw std::invalid_argument("Non-finite LiDAR bounds");
            solids.push_back({pack(o.position,tag),shape,pack(m.col(0)),pack(m.col(1)),pack(m.col(2))});
        }
        nodes.reserve(items.size()*2-1);
        std::vector<std::size_t> order(items.size());
        std::iota(order.begin(),order.end(),0);
        partition(bounds,order,0,order.size());
    }
  private:
    // Depth-first packing with an escape index. A missed subtree costs one
    // comparison, with no per-ray traversal stack or fixed tree depth.
    void partition(const std::vector<Bounds>& bounds,std::vector<std::size_t>& order,
                   std::size_t start,std::size_t end) {
        Bounds box;
        for(auto i=start;i<end;++i) box.grow(bounds[order[i]]);
        const auto root=nodes.size();
        const bool leaf=end-start==1;
        const Vec pad=(box.low.cwiseAbs().cwiseMax(box.high.cwiseAbs())+Vec::Ones())*1.e-12;
        nodes.push_back({pack(box.low-pad),pack(box.high+pad,leaf?static_cast<double>(order[start]):-1.)});
        if(!leaf) {
            Eigen::Index axis;
            (box.high-box.low).maxCoeff(&axis);
            auto mid=start+(end-start)/2;
            std::nth_element(order.begin()+start,order.begin()+mid,order.begin()+end,
                             [&](std::size_t i,std::size_t j) {
                double a=bounds[i].middle(axis),b=bounds[j].middle(axis);
                return a!=b?a<b:i<j;
            });
            partition(bounds,order,start,mid);
            partition(bounds,order,mid,end);
        }
        nodes[root].low_skip.w=static_cast<double>(nodes.size());
    }
};
} // namespace xsim::lidar::detail
