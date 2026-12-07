#pragma once

#include "arm_config.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdint>

namespace lamp {
constexpr float pi = 3.14159265358979323846f;
constexpr float rad = pi/180.f;
constexpr float deg = 180.f/pi;
constexpr float stepAngle = 360.f/counts;
enum class Mode { Desk, Sphere };
using Expired = bool (*)();

struct Vec {
    float x, y, z;
    Vec operator+(Vec q) const { return {x+q.x, y+q.y, z+q.z}; }
    Vec operator-(Vec q) const { return {x-q.x, y-q.y, z-q.z}; }
    Vec operator*(float s) const { return {x*s, y*s, z*s}; }
};

inline float dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline float norm(Vec p) { return std::sqrt(dot(p,p)); }
inline float clamp(float x, float lo, float hi) { return std::max(lo,std::min(x,hi)); }
inline float wrap(float x) { return std::remainder(x, 360.f); }

inline Vec smoothTarget(Vec previous,Vec sample,uint32_t elapsedMs) {
    const float alpha=1.f-std::exp(-static_cast<float>(elapsedMs)/150.f);
    return previous+(sample-previous)*alpha;
}

struct Pose {
    Vec points[5];
    Vec beam;
    float yaw, pitch;
};

inline float geometric(int id, float raw) {
    return geometricZero[id]+sign[id]*(raw-home[id])*stepAngle;
}

inline Pose forward(const Angles &q) {
    Pose pose{};
    const float yaw = q[0]*rad;
    const float cy = std::cos(yaw), sy = std::sin(yaw);
    float radius = 0.f, z = shoulderHeight, pitch = 0.f;
    pose.points[1] = {0,0,z};
    for (int i=0; i<3; ++i) {
        pitch += q[i+1]*rad;
        radius += links[i]*std::cos(pitch);
        z += links[i]*std::sin(pitch);
        pose.points[i+2] = {radius*cy,radius*sy,z};
    }
    pose.beam = {std::cos(pitch)*cy,std::cos(pitch)*sy,std::sin(pitch)};
    pose.yaw = yaw;
    pose.pitch = pitch;
    return pose;
}

inline Pose forward(const Raw &raw) {
    Angles q{};
    for (int i=0; i<4; ++i) q[i] = geometric(i,raw[i]);
    return forward(q);
}

inline bool rawInRange(const Raw &raw, int margin=0) {
    for (int i=0; i<4; ++i) {
        if (raw[i] < minimum[i]+margin || raw[i] > maximum[i]-margin ||
            raw[i] < 32 || raw[i] > counts-32) return false;
    }
    return true;
}

inline bool toRaw(const Angles &q, Raw &raw) {
    for (int i=0; i<4; ++i) {
        float center = geometric(i,(minimum[i]+maximum[i])*.5f);
        float unwrapped = center+wrap(q[i]-center);
        float count = home[i]+sign[i]*(unwrapped-geometricZero[i])/stepAngle;
        if (!std::isfinite(count) || count < minimum[i] || count > maximum[i]) return false;
        raw[i]=static_cast<int>(std::lround(count));
    }
    return rawInRange(raw,3);
}

inline float pointSegment(Vec p, Vec a, Vec d, float squared) {
    float t = squared > 1e-9f ? clamp(dot(p-a,d)/squared,0.f,1.f) : 0.f;
    return norm(p-(a+d*t));
}

inline float segmentGap(Vec a, Vec b, Vec c, Vec d) {
    Vec u=b-a, v=d-c, w=a-c;
    float aa=dot(u,u), cc=dot(v,v);
    float gap=std::min(std::min(pointSegment(a,c,v,cc), pointSegment(b,c,v,cc)),
                       std::min(pointSegment(c,a,u,aa), pointSegment(d,a,u,aa)));
    // Use double just for the near-parallel determinant. Keeping this check
    // accurate matters more than saving cycles on an ambiguous collision.
    if (aa > 0 && cc > 0) {
        const double ax=u.x, ay=u.y, az=u.z, bx=v.x, by=v.y, bz=v.z;
        const double du=ax*ax+ay*ay+az*az, dv=bx*bx+by*by+bz*bz;
        const double uv=ax*bx+ay*by+az*bz;
        const double uw=ax*w.x+ay*w.y+az*w.z, vw=bx*w.x+by*w.y+bz*w.z;
        const double det=du*dv-uv*uv;
        if (det>1e-12) {
            const double s=(uv*vw-dv*uw)/det, t=(du*vw-uv*uw)/det;
            if (s>=0 && s<=1 && t>=0 && t<=1)
                gap=std::min(gap,norm((a+u*static_cast<float>(s))-(c+v*static_cast<float>(t))));
        }
    }
    return gap;
}

// Certify the whole independent-motion box, including an outstanding goal.
// A midpoint plus prismatic endpoint bounds encloses all intermediate links.
inline bool certifyBox(const Angles &lo, const Angles &hi, int depth, Expired expired) {
    if (expired && expired()) return false;
    Angles mid{}, delta{};
    int axis=0;
    for (int i=0; i<4; ++i) {
        mid[i]=(lo[i]+hi[i])*.5f;
        delta[i]=(hi[i]-lo[i])*.5f*rad;
        if (delta[i]>delta[axis]) axis=i;
    }
    Pose pose=forward(mid);
    float margin[5]{};
    float sweep=delta[0]+delta[1];
    for (int i=0;i<3;++i) {
        margin[i+2]=margin[i+1]+sweep*links[i];
        if (i<2) sweep+=delta[i+2];
    }
    constexpr float roundingMargin=.08f;
    bool certified=true;
    for (int i=1;i<5;++i) {
        const float clearance=pose.points[i].z-tableZ-floorClearance-roundingMargin;
        if (clearance<0) return false;
        if (clearance<margin[i]) certified=false;
    }
    for (int i=0;i<4;++i) {
        for (int j=i+2;j<4;++j) {
            float gap=segmentGap(pose.points[i],pose.points[i+1],pose.points[j],pose.points[j+1]);
            float clearance=gap-linkClearance-roundingMargin;
            if (clearance<0) return false;
            if (clearance<margin[i+1]+margin[j+1]) certified=false;
        }
    }
    if (certified) return true;
    if (depth>=7) return false;
    Angles left=hi, right=lo;
    left[axis]=right[axis]=mid[axis];
    return certifyBox(lo,left,depth+1,expired) && certifyBox(right,hi,depth+1,expired);
}

inline bool safeTransition(const Raw &actual,const Raw &previous,const Raw &goal,Expired expired=nullptr) {
    Angles lo{}, hi{};
    for (int i=0;i<4;++i) {
        int a=std::min({actual[i],previous[i],goal[i]})-3;
        int b=std::max({actual[i],previous[i],goal[i]})+3;
        if (a<minimum[i] || b>maximum[i] || a<32 || b>counts-32) return false;
        float qa=geometric(i,a), qb=geometric(i,b);
        lo[i]=std::min(qa,qb);
        hi[i]=std::max(qa,qb);
    }
    return certifyBox(lo,hi,0,expired);
}

inline Vec worldRay(const Pose &pose, Vec ray) {
    float cy=std::cos(pose.yaw), sy=std::sin(pose.yaw);
    float cp=std::cos(pose.pitch), sp=std::sin(pose.pitch);
    return pose.beam*ray.x+Vec{-sy,cy,0}*ray.y+Vec{-cy*sp,-sy*sp,cp}*ray.z;
}

inline bool project(Mode mode, const Raw &sample, Vec headRay, Vec &target,
                    float deskRadius=tableRadius) {
    if (!rawInRange(sample)) return false;
    const float length=norm(headRay);
    if (!std::isfinite(length) || length<.95f || length>1.05f || headRay.x<=0) return false;
    Pose pose=forward(sample);
    const Vec origin=pose.points[4], ray=worldRay(pose,headRay*(1.f/length));
    if (mode==Mode::Desk) {
        if (ray.z>=-1e-6f || origin.z<=tableZ) return false;
        target=origin+ray*((tableZ-origin.z)/ray.z);
        target.z=tableZ;
        return std::hypot(target.x,target.y)<=deskRadius;
    }
    const Vec relative=origin-Vec{0,0,tableZ};
    const float halfB=dot(relative,ray);
    const float discriminant=halfB*halfB-dot(relative,relative)+sphereRadius*sphereRadius;
    if (discriminant<0) return false;
    const float root=std::sqrt(discriminant);
    for (float travel : {-halfB-root,-halfB+root}) {
        target=origin+ray*travel;
        if (travel>1e-3f && target.z>tableZ+1e-3f) return true;
    }
    return false;
}

inline bool selectSurface(Mode previous,const Raw &sample,Vec ray,Mode &selected,Vec &target) {
    // Require a little more travel into the disk before switching back to Desk.
    const float entryRadius=previous==Mode::Sphere ? tableRadius-20.f : tableRadius;
    if (project(Mode::Desk,sample,ray,target,entryRadius)) {
        selected=Mode::Desk;
        return true;
    }
    if (project(Mode::Sphere,sample,ray,target)) {
        selected=Mode::Sphere;
        return true;
    }
    selected=Mode::Desk;
    return project(Mode::Desk,sample,ray,target);
}

struct Candidate {
    Raw raw;
    float directionError;
    int totalTravel;
    int peakTravel;
};

inline bool ranksBefore(const Candidate &a,const Candidate &b) {
    if (a.directionError!=b.directionError) return a.directionError<b.directionError;
    if (a.totalTravel!=b.totalTravel) return a.totalTravel<b.totalTravel;
    return a.peakTravel<b.peakTravel;
}

inline void circleAngles(float r,float z,float orbit,float separation,float shift,
                         float *samples,int &count) {
    float d=std::hypot(r,z);
    if (d<1e-5f || orbit<1e-5f) return;
    float cosAngle=(d*d+orbit*orbit-separation*separation)/(2*d*orbit);
    if (std::fabs(cosAngle)>1.f) return;
    float center=std::atan2(z,r)-shift, delta=std::acos(cosAngle);
    samples[count++]=(center-delta)*deg;
    samples[count++]=(center+delta)*deg;
}

inline bool planAim(Mode mode, const Raw &actual, const Raw &previous, Vec target,
                    Raw &goal, Expired expired=nullptr,bool coarse=false) {
    if (!rawInRange(actual) || !rawInRange(previous)) return false;
    const float distance=mode==Mode::Desk ? deskDistance : sphereDistance;
    const float a=links[0], b=links[1], reach=distance+links[2];
    const float radial=std::hypot(target.x,target.y), height=target.z-shoulderHeight;
    const Pose live=forward(actual);
    const float bearing=radial>1e-5f ? std::atan2(target.y,target.x) : live.yaw;
    const float cy=std::cos(bearing), sy=std::sin(bearing);
    const Vec preferred{std::cos(deskTilt*rad)*std::cos(deskBeamAzimuth*rad),
                        std::cos(deskTilt*rad)*std::sin(deskBeamAzimuth*rad),-std::sin(deskTilt*rad)};
    float extra[24];
    int extras=0;
    extra[extras++]=std::atan2(live.beam.z,live.beam.x*cy+live.beam.y*sy)*deg;
    extra[extras++]=-deskTilt;
    extra[extras++]=-180.f+deskTilt;
    if (mode==Mode::Sphere) {
        const float shoulder=geometric(1,actual[1])*rad;
        const float elbow=geometric(2,actual[2])*rad;
        const float wrist=geometric(3,actual[3])*rad;
        for (float bend : {elbow,0.f,geometric(2,minimum[2])*rad,geometric(2,maximum[2])*rad})
            circleAngles(radial,height,reach,std::sqrt(a*a+b*b+2*a*b*std::cos(bend)),0.f,extra,extras);
        const float combinedR=reach+b*std::cos(wrist), combinedZ=-b*std::sin(wrist);
        for (float orientation : {1.f,-1.f}) {
            circleAngles(radial-orientation*a*std::cos(shoulder),height-a*std::sin(shoulder),
                         reach,b,0.f,extra,extras);
            circleAngles(radial,height,std::hypot(combinedR,combinedZ),a,
                         orientation*std::atan2(combinedZ,combinedR),extra,extras);
        }
    }
    // One workspace, reused by the single-threaded planner. Fill using IK and
    // cheap encoder constraints, then certify only in score order.
    static Candidate candidates[(720+24)*4];
    int used=0;
    const int steps=coarse ? 180 : 720;
    for (int i=0;i<steps+extras;++i) {
        if (expired && expired()) return false;
        float pitch=(i<steps ? -180.f+i*(360.f/steps) : extra[i-steps])*rad;
        const float c=std::cos(pitch), s=std::sin(pitch);
        if (mode==Mode::Desk && s>=-1e-5f) continue;
        if (target.z-distance*s<tableZ+floorClearance) continue;
        float r=radial-reach*c, z=height-reach*s;
        float cosine=(r*r+z*z-a*a-b*b)/(2*a*b);
        if (std::fabs(cosine)>1.000002f) continue;
        const float bend=std::acos(clamp(cosine,-1.f,1.f));
        const float error=mode==Mode::Desk ? 1.f-dot(preferred,{c*cy,c*sy,s}) : 0.f;
        for (int yawBranch=0;yawBranch<2;++yawBranch) {
            const float orientation=yawBranch ? -1.f : 1.f;
            const float yaw=bearing+(yawBranch ? pi : 0.f);
            const float headPitch=yawBranch ? pi-pitch : pitch;
            const float wristAngle=std::atan2(z,r*orientation);
            for (float elbow : {bend,-bend}) {
                float shoulder=wristAngle-std::atan2(b*std::sin(elbow),a+b*std::cos(elbow));
                Raw result;
                if (!toRaw({yaw*deg,shoulder*deg,elbow*deg,(headPitch-shoulder-elbow)*deg},result)) continue;
                int total=0, peak=0;
                for (int j=0;j<4;++j) {
                    int move=std::abs(result[j]-actual[j]);
                    total+=move;
                    peak=std::max(peak,move);
                }
                candidates[used++]={result,error,total,peak};
            }
        }
    }
    std::sort(candidates,candidates+used,ranksBefore);
    for (int i=0;i<used;++i) {
        if (expired && expired()) return false;
        const Raw &result=candidates[i].raw;
        if (!safeTransition(actual,previous,result,expired)) continue;
        const Pose posed=forward(result);
        const Vec sight=target-posed.points[4];
        const float depth=dot(sight,posed.beam);
        if (depth<=0 || std::fabs(norm(sight)-distance)>2.f ||
            norm(sight-posed.beam*depth)>2.f) continue;
        goal=result;
        return true;
    }
    return false;
}

inline bool planNearbyAim(Mode mode,const Raw &actual,const Raw &previous,Vec requested,
                          const Vec *lastReachable,Raw &goal,Vec &accepted,Expired expired=nullptr) {
    const Vec center{0,0,tableZ};
    Vec anchor{};
    const bool haveAnchor=lastReachable || project(mode,actual,{1,0,0},anchor);
    if (lastReachable) anchor=*lastReachable;
    const Vec radial=requested-center;
    const float radius=std::hypot(radial.x,radial.y);
    const Vec sideways=radius>1e-3f ? Vec{-radial.y/radius,radial.x/radius,0} : Vec{0,1,0};
    const Vec inward=mode==Mode::Desk ?
        (radius>1e-3f ? Vec{-radial.x/radius,-radial.y/radius,0} : Vec{1,0,0}) :
        Vec{-radial.x*radial.z/(sphereRadius*std::max(1e-3f,radius)),
            -radial.y*radial.z/(sphereRadius*std::max(1e-3f,radius)),radius/sphereRadius};
    Vec samples[18];
    int count=0;
    auto add=[&](Vec point) {
        if (mode==Mode::Sphere) {
            Vec relative=point-center;
            relative.z=std::max(1.f,relative.z);
            point=center+relative*(sphereRadius/norm(relative));
        } else {
            point.z=tableZ;
            if (std::hypot(point.x,point.y)>tableRadius) return;
        }
        if (norm(point-requested)<2.f) return;
        for (int i=0;i<count;++i) if (norm(point-samples[i])<2.f) return;
        samples[count++]=point;
    };
    if (haveAnchor) {
        for (float fraction : {.12f,.3f,.55f,1.f})
            add(requested+(anchor-requested)*fraction);
    }
    for (float offset : {18.f,45.f,100.f}) {
        add(requested+inward*offset);
        add(requested-inward*offset);
        add(requested+sideways*offset);
        add(requested-sideways*offset);
    }
    std::sort(samples,samples+count,[&](Vec a,Vec b) {
        return norm(a-requested)<norm(b-requested);
    });
    for (int i=0;i<count && (!expired || !expired());++i) {
        if (planAim(mode,actual,previous,samples[i],goal,expired,true)) {
            accepted=samples[i];
            return true;
        }
    }
    return false;
}

inline bool deskVisible(const Raw &goal) {
    Vec target;
    return project(Mode::Desk,goal,{1,0,0},target);
}

inline bool planView(Mode desired,const Raw &actual,const Raw &previous,
                     const Raw *savedDesk,Raw &goal,Expired expired=nullptr) {
    if (desired==Mode::Desk && savedDesk && deskVisible(*savedDesk) &&
        safeTransition(actual,previous,*savedDesk,expired)) {
        goal=*savedDesk;
        return true;
    }
    const Pose live=forward(actual);
    if (desired==Mode::Desk && deskVisible(actual) && safeTransition(actual,previous,actual,expired)) {
        goal=actual;
        return true;
    }
    const float pitch=live.pitch*deg;
    // Near straight-up HOME, the horizontal beam component cannot reliably
    // distinguish front from back. Raise toward the base's forward heading.
    const bool uprightRaise=desired==Mode::Sphere && std::fabs(wrap(pitch-90.f))<=5.f;
    const bool backward=!uprightRaise && std::cos(live.pitch)<-1e-6f;
    for (float tilt : {0.f,45.f,60.f,75.f}) {
        if ((desired==Mode::Sphere)!=(tilt==0.f)) continue;
        const float lift=wrap((backward ? 180.f+tilt : -tilt)-pitch);
        for (int step=0;step<=36;++step) {
            for (int joint=1;joint<=2;++joint) {
                for (float direction : {1.f,-1.f}) {
                    if (expired && expired()) return false;
                    if (step==0 && (joint!=1 || direction<0)) continue;
                    Angles angles{};
                    for (int i=0;i<4;++i) angles[i]=geometric(i,actual[i]);
                    const float shift=direction*step*5.f;
                    angles[joint]+=shift;
                    angles[3]+=lift-shift;
                    Raw result;
                    if (toRaw(angles,result) && (desired==Mode::Sphere || deskVisible(result)) &&
                        safeTransition(actual,previous,result,expired)) {
                        goal=result;
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

inline bool approximateViewReached(Mode desired,const Raw &actual,const Raw &goal) {
    constexpr int maxJointError=64;
    for (int i=0;i<4;++i) {
        if (std::abs(actual[i]-goal[i])>maxJointError) return false;
    }
    constexpr float maxBeamError=7.f*rad;
    if (dot(forward(actual).beam,forward(goal).beam)<std::cos(maxBeamError)) return false;
    Vec hit;
    return project(desired,actual,{1,0,0},hit);
}

inline uint16_t crc16(const char *bytes, unsigned length) {
    uint16_t crc=0xffff;
    for (unsigned i=0;i<length;++i) {
        crc^=static_cast<uint16_t>(static_cast<uint8_t>(bytes[i]))<<8;
        for (int bit=0;bit<8;++bit) crc=(crc&0x8000) ? (crc<<1)^0x1021 : crc<<1;
    }
    return crc;
}
}  // namespace lamp
