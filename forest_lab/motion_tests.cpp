#include "motion.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace fl;

void check(bool condition, const char* explanation) {
    if (!condition) throw std::runtime_error(explanation);
}

Vec3 ground(Vec3 p) { return {p.x, 0, p.z}; }
float gap(const Motion& m) { return length(ground(m.rabbit.position)-m.robot.position); }

void checkPath() {
    const BezierPath path;
    const auto control = path.controls();
    check(control.size() >= 8 && control.size()%4 == 0, "closed path exposes cubic control points");
    check(path.totalLength() > 40, "route covers the forest");
    check(length(path.samples().front()-path.samples().back()) < 0.0001f, "sample loop closes");
    for (std::size_t i=0; i<control.size(); i+=4) {
        const std::size_t next = (i+4)%control.size();
        check(length(control[i+3]-control[next]) < 0.0001f, "endpoints agree");
        check(length((control[i+3]-control[i+2])-(control[next+1]-control[next])) < 0.0001f,
              "incoming and outgoing derivatives agree");
    }
    constexpr float stride = 0.15f;
    for (float d=0; d<path.totalLength(); d+=stride) {
        const auto p=path.atDistance(d);
        const float spacing=length(path.atDistance(d+stride)-p);
        check(spacing > stride*0.98f && spacing < stride*1.02f, "distance lookup approximates constant speed");
        check(length(path.atDistance(path.nearestDistance(p))-p) < 0.008f, "nearest point matches route");
    }
    check(length(path.atDistance(-2)-path.atDistance(path.totalLength()-2)) < 0.001f,
          "negative distance wraps");
}

void checkManualAndPatrol() {
    Motion motion;
    const Vec3 start = motion.robot.position;
    float maxHop = 0;
    for (int i=0; i<100; ++i) {
        motion.update(1.0f/60, {});
        maxHop = std::max(maxHop, motion.rabbit.position.y);
        check(motion.rabbit.position.y >= 0, "rabbit remains above the ground");
    }
    check(length(motion.robot.position-start) < 0.001f && motion.robot.gaitStrength == 0,
          "idle robot remains still");
    check(maxHop > 0.2f, "rabbit visibly hops");
    for (int i=0; i<240; ++i) motion.update(1.0f/60, {0,0,-1});
    check(motion.robot.position.z < start.z-0.8f, "manual control translates the actor");
    const float d = motion.path.nearestDistance(motion.robot.position);
    check(length(motion.robot.position-motion.path.atDistance(d)) <= Motion::trailHalfWidth+0.002f,
          "manual control stays within the reserved trail");
    const Vec3 offCenter = motion.robot.position;
    motion.setMode(Mode::Patrol);
    for (int i=0; i<180; ++i) {
        const Vec3 before=motion.robot.position;
        motion.update(1.0f/60, {});
        check(length(motion.robot.position-before) < 0.08f, "switch to patrol is continuous");
    }
    check(length(motion.robot.position-offCenter) > 2.5f && motion.robot.gaitStrength > 0.25f,
          "patrol walks away and uses gait");
}

int checkChase(Motion& motion) {
    motion.setMode(Mode::Chase);
    bool pursued=false;
    for (int i=1; i<=60*60; ++i) {
        const Vec3 before=motion.robot.position;
        const float previousGap=gap(motion);
        motion.update(1.0f/60, {});
        check(length(motion.robot.position-before) < 0.08f, "chase moves continuously");
        if (motion.chaseState == ChaseState::Pursuing) pursued=true;
        if (motion.chaseState == ChaseState::Caught) {
            check(pursued, "robot runs before reaching the rabbit");
            check(previousGap <= Motion::catchRadius+0.06f, "catch requires reaching the rabbit");
            return i;
        }
    }
    throw std::runtime_error("robot never caught rabbit");
}

void checkChaseAndTimestep() {
    Motion motion;
    const int frames = checkChase(motion);
    check(frames >= 90 && frames < 600, "starting chase lasts long enough to demonstrate without stalling");
    const Vec3 stopped = motion.robot.position;
    for (int i=0; i<120; ++i) motion.update(1.0f/60, {});
    check(length(motion.robot.position-stopped) < 0.001f && motion.robot.gaitStrength == 0,
          "catch stops the robot");
    check(motion.rabbit.position.y < 0.001f, "rabbit lands after chase");
    checkChase(motion);

    Motion fine, coarse;
    fine.setMode(Mode::Patrol);
    coarse.setMode(Mode::Patrol);
    for (int i=0; i<720; ++i) fine.update(1.0f/120, {});
    for (int i=0; i<180; ++i) coarse.update(1.0f/30, {});
    check(length(fine.robot.position-coarse.robot.position) < 0.001f &&
          length(fine.rabbit.position-coarse.rabbit.position) < 0.001f,
          "30 and 120 updates per second yield the same simulated scene");
}
}

int main() {
    try {
        checkPath();
        checkManualAndPatrol();
        checkChaseAndTimestep();
        std::cout << "PASS: closed Bezier, arc-length lookup, manual/patrol/chase, fixed timestep\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
