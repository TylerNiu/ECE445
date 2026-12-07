#include <cassert>
#include <iostream>
#include "../esp32/standalone_lamp/arm_kinematics.h"

int main() {
    using namespace lamp;
    const Pose upright=forward(home);
    assert(std::fabs(upright.points[4].z-429.12f)<.02f);
    assert(safeTransition(home,home,home));
    Raw invalid=home;
    invalid[1]=4000;
    assert(!safeTransition(home,home,invalid));
    const char fixture[]="123456789";
    assert(crc16(fixture,sizeof(fixture)-1)==0x29b1);
    const Vec first{350,0,0}, next{380,30,0};
    const Vec steady=smoothTarget(first,first,90);
    assert(norm(steady-first)<.01f);
    const Vec filtered=smoothTarget(first,next,90);
    assert(filtered.x>first.x && filtered.x<next.x);
    assert(filtered.y>first.y && filtered.y<next.y && filtered.z==0);

    Raw desk{};
    assert(planAim(Mode::Desk,home,home,{350,0,0},desk));
    assert(deskVisible(desk));
    const Pose view=forward(desk);
    const Vec target{350,0,0};
    const Vec sight=target-view.points[4];
    assert(std::fabs(norm(sight)-deskDistance)<2);
    assert(norm(sight-view.beam*dot(sight,view.beam))<2);
    Raw level{}, returned{};
    assert(planView(Mode::Sphere,desk,desk,nullptr,level));
    assert(std::fabs(forward(level).beam.z)<.01f);
    assert(planView(Mode::Desk,level,level,&desk,returned));
    assert(returned==desk);
    Vec hit{};
    assert(project(Mode::Sphere,level,{1,0,0},hit));
    assert(std::fabs(norm(hit)-sphereRadius)<.05f);
    assert(!project(Mode::Desk,level,{1,0,0},hit));
    Mode selected=Mode::Desk;
    assert(selectSurface(Mode::Desk,level,{1,0,0},selected,hit));
    assert(selected==Mode::Sphere);
    assert(selectSurface(Mode::Sphere,desk,{1,0,0},selected,hit));
    assert(selected==Mode::Desk);

    const Raw savedHome=home;
    home={2002,2074,2071,1275};
    for (int wristOffset : {-12,0,12}) {
        Raw nearHome=home;
        nearHome[3]+=wristOffset;
        Raw forwardView{};
        assert(planView(Mode::Sphere,nearHome,nearHome,nullptr,forwardView));
        const Pose raised=forward(forwardView);
        assert(std::fabs(raised.beam.z)<.01f);
        assert(dot(raised.beam,{std::cos(raised.yaw),std::sin(raised.yaw),0})>.99f);
    }
    home={2018,2135,2081,1261};
    const Raw viewGoal{2018,2192,2081,294};
    const Raw settledView{2018,2135,2081,297};
    assert(approximateViewReached(Mode::Sphere,settledView,viewGoal));
    assert(safeTransition(settledView,viewGoal,settledView));
    assert(!approximateViewReached(Mode::Desk,settledView,viewGoal));
    assert(!approximateViewReached(Mode::Sphere,home,viewGoal));
    Raw excessiveBeamError=viewGoal;
    excessiveBeamError[1]-=60;
    excessiveBeamError[2]-=60;
    assert(!approximateViewReached(Mode::Sphere,excessiveBeamError,viewGoal));
    home=savedHome;

    const Vec unreachable{-360,-240,0};
    Vec nearby{};
    Raw substitute{};
    assert(!planAim(Mode::Desk,home,home,unreachable,substitute));
    assert(planNearbyAim(Mode::Desk,home,home,unreachable,nullptr,substitute,nearby));
    assert(norm(nearby-unreachable)<20);
    assert(safeTransition(home,home,substitute));
    const Pose substitutePose=forward(substitute);
    assert(std::fabs(norm(nearby-substitutePose.points[4])-deskDistance)<2);

    // Optional replay input uses mode, measured encoders, and target XYZ.
    char surface;
    Raw start, goal;
    Vec point;
    while (std::cin >> surface >> start[0] >> start[1] >> start[2] >> start[3]
                    >> point.x >> point.y >> point.z) {
        const Mode mode=surface=='D' ? Mode::Desk : Mode::Sphere;
        if (!planAim(mode,start,start,point,goal)) {
            std::cout << "miss\n";
            continue;
        }
        assert(safeTransition(start,start,goal));
        auto pose=forward(goal);
        const Vec ray=point-pose.points[4];
        const float distance=mode==Mode::Desk ? deskDistance : sphereDistance;
        assert(std::fabs(norm(ray)-distance)<2);
        assert(norm(ray-pose.beam*dot(ray,pose.beam))<2);
        std::cout << goal[0] << ' ' << goal[1] << ' ' << goal[2] << ' ' << goal[3] << '\n';
    }
}
