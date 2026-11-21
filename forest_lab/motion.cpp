#include "motion.hpp"

#include <algorithm>
#include <cmath>

namespace fl {
namespace {
using Cubic = std::array<Vec3, 4>;
constexpr double stepSeconds = 1.0 / 120.0;
constexpr float rabbitStartDistance = 4.5f;

Vec3 evaluate(const Cubic& p, float t) {
    const float u = 1 - t;
    return p[0]*(u*u*u) + p[1]*(3*u*u*t) + p[2]*(3*u*t*t) + p[3]*(t*t*t);
}

Vec3 derivative(const Cubic& p, float t) {
    const float u = 1 - t;
    return 3*(p[1]-p[0])*(u*u) + 6*(p[2]-p[1])*(u*t) + 3*(p[3]-p[2])*(t*t);
}

Vec3 horizontal(Vec3 p) { return {p.x, 0, p.z}; }
float yawOf(Vec3 t) { return std::atan2(t.x, t.z); }

float wrap(float x, float period) {
    x = std::fmod(x, period);
    return x < 0 ? x + period : x;
}

float approach(float value, float target, float maxChange) {
    return value + std::clamp(target-value, -maxChange, maxChange);
}

float turnToward(float value, float target, float maxChange) {
    const float delta = std::remainder(target-value, 2*pi);
    return std::remainder(value + std::clamp(delta, -maxChange, maxChange), 2*pi);
}
}

BezierPath::BezierPath() {
    constexpr std::array<Vec3, 7> knots{{
        {-7.0f, 0, -4.8f}, {-1.2f, 0, -6.6f}, {6.3f, 0, -5.9f},
        {9.1f, 0, -0.5f}, {6.6f, 0, 5.2f}, {-1.8f, 0, 6.5f}, {-8.6f, 0, 2.5f}
    }};
    samples_.reserve(segments_.size() * samplesPerSegment + 1);
    cumulative_.reserve(samples_.capacity());
    samples_.push_back(knots.front());
    cumulative_.push_back(0);
    for (std::size_t i = 0; i < knots.size(); ++i) {
        const std::size_t n = knots.size();
        const Vec3 prev = knots[(i+n-1)%n], start = knots[i];
        const Vec3 end = knots[(i+1)%n], next = knots[(i+2)%n];
        // Each knot uses the same derivative on its incoming and outgoing cubic.
        auto& p = segments_[i];
        p = {start, start+(end-prev)/6, end-(next-start)/6, end};
        for (int j = 1; j <= samplesPerSegment; ++j) {
            const Vec3 x = evaluate(p, static_cast<float>(j)/samplesPerSegment);
            cumulative_.push_back(cumulative_.back()+length(x-samples_.back()));
            samples_.push_back(x);
        }
    }
}

std::vector<Vec3> BezierPath::controls() const {
    std::vector<Vec3> result;
    result.reserve(segments_.size()*4);
    for (const auto& p : segments_) result.insert(result.end(), p.begin(), p.end());
    return result;
}

float BezierPath::parameterAtDistance(float distance) const {
    const float d = wrap(distance, totalLength());
    const auto right = std::upper_bound(cumulative_.begin(), cumulative_.end(), d);
    if (right == cumulative_.end()) return 0;
    const auto i = static_cast<std::size_t>(right - cumulative_.begin() - 1);
    const float t = (d-cumulative_[i])/(cumulative_[i+1]-cumulative_[i]);
    return (static_cast<float>(i)+t)/samplesPerSegment;
}

Vec3 BezierPath::atDistance(float distance) const {
    const float t = parameterAtDistance(distance);
    const auto i = static_cast<std::size_t>(t);
    return i < segments_.size() ? evaluate(segments_[i], t-i) : segments_[0][0];
}

Vec3 BezierPath::tangentAtDistance(float distance) const {
    const float t = parameterAtDistance(distance);
    const auto i = static_cast<std::size_t>(t);
    return normalize(i < segments_.size() ? derivative(segments_[i], t-i) :
                     derivative(segments_[0], 0));
}

float BezierPath::nearestDistance(Vec3 position) const {
    position = horizontal(position);
    float best = 0, nearest2 = dot(position-samples_[0], position-samples_[0]);
    for (std::size_t i = 1; i < samples_.size(); ++i) {
        const Vec3 a = samples_[i-1], edge = samples_[i]-a;
        const float t = std::clamp(dot(position-a, edge)/dot(edge,edge), 0.0f, 1.0f);
        const Vec3 displacement = position-(a+edge*t);
        const float distance2 = dot(displacement, displacement);
        if (distance2 < nearest2) {
            nearest2 = distance2;
            best = cumulative_[i-1] + (cumulative_[i]-cumulative_[i-1])*t;
        }
    }
    return best;
}

Motion::Motion() { reset(); }

void Motion::reset() {
    mode = Mode::Manual;
    chaseState = ChaseState::Seeking;
    remainder_ = 0;
    rabbitDistance_ = rabbitStartDistance;
    rabbitSpeed_ = 1.25f;
    robotSpeed_ = hopStrength_ = escapeTime_ = 0;
    robot = {path.atDistance(0), yawOf(path.tangentAtDistance(0)), 0, 0};
    rabbit = {path.atDistance(rabbitDistance_), yawOf(path.tangentAtDistance(rabbitDistance_)), 0, 0};
}

void Motion::setMode(Mode next) {
    if (mode == next && (next != Mode::Chase || chaseState != ChaseState::Caught)) return;
    mode = next;
    chaseState = ChaseState::Seeking;
    const float gap = length(horizontal(rabbit.position)-robot.position);
    // If starting side by side, let the rabbit take a few bounds before pursuit.
    escapeTime_ = mode == Mode::Chase && gap < 2 ? 1.5f : 0;
}

const char* Motion::status() const {
    if (mode == Mode::Manual) return "MANUAL";
    if (mode == Mode::Patrol) return "PATROL";
    if (escapeTime_ > 0) return "CHASE: RABBIT SCATTER";
    switch (chaseState) {
    case ChaseState::Seeking: return "CHASE: SEEKING";
    case ChaseState::Pursuing: return "CHASE: PURSUING";
    case ChaseState::Caught: return "CHASE: CAUGHT";
    }
    return "CHASE";
}

void Motion::update(float dt, Vec3 worldInput) {
    if (!std::isfinite(dt) || dt <= 0) return;
    // Discard a long stall rather than jumping actors across the clearing.
    remainder_ += std::min(static_cast<double>(dt), 0.25);
    while (remainder_ >= stepSeconds) {
        tick(static_cast<float>(stepSeconds), worldInput);
        remainder_ -= stepSeconds;
    }
}

void Motion::tick(float dt, Vec3 worldInput) {
    const Vec3 robotBefore = robot.position;
    const float gap = length(horizontal(rabbit.position)-robotBefore);
    const bool gainingHeadStart = escapeTime_ > 0;
    escapeTime_ = std::max(0.0f, escapeTime_-dt);

    if (mode == Mode::Chase && !gainingHeadStart && chaseState == ChaseState::Seeking && gap <= 5.25f) {
        chaseState = ChaseState::Pursuing;
    }
    if (mode == Mode::Chase && !gainingHeadStart && gap <= catchRadius &&
        chaseState == ChaseState::Pursuing) {
        chaseState = ChaseState::Caught;
    }
    const bool caught = mode == Mode::Chase && chaseState == ChaseState::Caught;
    const bool fleeing = mode == Mode::Chase && (gainingHeadStart || chaseState == ChaseState::Pursuing);
    const float rabbitTarget = caught ? 0.0f : fleeing ? 2.55f : 1.25f;
    rabbitSpeed_ = approach(rabbitSpeed_, rabbitTarget, (caught ? 11.0f : 4.5f)*dt);
    rabbitDistance_ = wrap(rabbitDistance_+rabbitSpeed_*dt, path.totalLength());
    rabbit.gaitPhase = wrap(rabbit.gaitPhase+2*pi*rabbitSpeed_*dt/1.08f, 2*pi);
    hopStrength_ = approach(hopStrength_, std::min(rabbitSpeed_/1.25f, 1.0f), 6.5f*dt);
    rabbit.position = path.atDistance(rabbitDistance_);
    rabbit.position.y = 0.27f*std::sin(rabbit.gaitPhase*0.5f)*hopStrength_;
    rabbit.yaw = yawOf(path.tangentAtDistance(rabbitDistance_));
    rabbit.gaitStrength = hopStrength_;

    Vec3 direction{};
    float targetSpeed = 0;
    const float s = path.nearestDistance(robotBefore);
    if (mode == Mode::Manual) {
        worldInput = horizontal(worldInput);
        const float amount = length(worldInput);
        if (amount > 0.001f) {
            direction = worldInput/amount;
            targetSpeed = 2.8f*std::min(amount, 1.0f);
        }
    } else if (!caught && !gainingHeadStart) {
        const Vec3 toRabbit = horizontal(rabbit.position)-robotBefore;
        const float nearRabbit = length(toRabbit);
        const float rabbitAhead = wrap(rabbitDistance_-s, path.totalLength());
        const float lookahead = std::clamp(0.85f+robotSpeed_*0.16f, 0.85f, 1.5f);
        const Vec3 waypoint = path.atDistance(s+lookahead);
        direction = normalize(waypoint-robotBefore);
        if (mode == Mode::Patrol) {
            targetSpeed = 1.75f;
        } else {
            // Use direct pursuit only nearby. Further away, follow the trail
            // rather than cutting across bends and through the forest.
            const float blend = std::clamp((2.6f-nearRabbit)/1.15f, 0.0f, 1.0f);
            direction = normalize(direction*(1-blend) + normalize(toRabbit)*blend);
            targetSpeed = chaseState == ChaseState::Seeking ? 2.65f :
                (rabbitAhead < 5.0f || nearRabbit < 3.0f)
                    ? 3.15f+0.95f*std::clamp((nearRabbit-catchRadius)/3.2f, 0.0f, 1.0f)
                    : 4.1f;
        }
    }

    robotSpeed_ = approach(robotSpeed_, targetSpeed, (targetSpeed < robotSpeed_ ? 8.0f : 5.5f)*dt);
    Vec3 proposed = robotBefore + direction*(robotSpeed_*dt);
    if (dot(direction,direction) > 0.5f) {
        const Vec3 pathPoint = path.atDistance(path.nearestDistance(proposed));
        const Vec3 offset = proposed-pathPoint;
        const float radius = length(offset);
        if (radius > trailHalfWidth) proposed = pathPoint+offset*(trailHalfWidth/radius);
    }
    robot.position = proposed;
    const Vec3 travel = robot.position-robotBefore;
    const float travelLength = length(travel);
    if (travelLength > 0.0002f) {
        robot.yaw = turnToward(robot.yaw, yawOf(travel), 7.5f*dt);
        robot.gaitPhase = wrap(robot.gaitPhase+2*pi*travelLength/1.24f, 2*pi);
    }
    const float intensity = std::clamp(travelLength/(2.9f*dt), 0.0f, 1.0f);
    robot.gaitStrength = approach(robot.gaitStrength, intensity, 6.0f*dt);
}
}
