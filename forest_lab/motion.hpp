#pragma once

#include "geometry.hpp"

#include <array>
#include <vector>

namespace fl {

class BezierPath {
public:
    BezierPath();

    // The polyline includes its repeated first point. Cumulative chord
    // lengths provide a lookup from distance back to spline parameter.
    const std::vector<Vec3>& samples() const { return samples_; }
    std::vector<Vec3> controls() const;
    Vec3 atDistance(float distance) const;
    Vec3 tangentAtDistance(float distance) const;
    float totalLength() const { return cumulative_.back(); }
    float nearestDistance(Vec3 position) const;

private:
    static constexpr int samplesPerSegment = 64;
    std::array<std::array<Vec3, 4>, 7> segments_;
    std::vector<Vec3> samples_;
    std::vector<float> cumulative_;

    float parameterAtDistance(float distance) const;
};

struct Actor {
    Vec3 position;
    float yaw = 0;          // Radians, positive turns +Z toward +X.
    float gaitPhase = 0;    // Radians, one full cycle per pair of steps.
    float gaitStrength = 0; // Normalized movement intensity.
};

enum class Mode { Manual, Patrol, Chase };
enum class ChaseState { Seeking, Pursuing, Caught };

class Motion {
public:
    static constexpr float trailHalfWidth = 1.55f;
    static constexpr float catchRadius = 0.92f;

    BezierPath path;
    Actor robot;
    Actor rabbit;
    Mode mode = Mode::Manual;
    ChaseState chaseState = ChaseState::Seeking;

    Motion();
    void reset();
    void setMode(Mode next);
    const char* status() const;
    void update(float dt, Vec3 worldInput);

private:
    double remainder_ = 0;
    float rabbitDistance_ = 0;
    float rabbitSpeed_ = 0;
    float robotSpeed_ = 0;
    float hopStrength_ = 0;
    float escapeTime_ = 0;

    void tick(float dt, Vec3 worldInput);
};
}
