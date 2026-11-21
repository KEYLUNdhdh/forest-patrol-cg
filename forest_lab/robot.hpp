#pragma once

#include "geometry.hpp"

#include <array>
#include <filesystem>
#include <string>

namespace fl {

// Pivot-local rigid meshes share the same pose in both visual modes.
// Lengths are in scene units. Gait phase and armLift are in radians.
struct Robot {
    bool load(const std::filesystem::path& file, std::string& error);
    void draw(Mesh& out, const Mat4& root, bool imported,
              float gaitPhase, float gaitStrength, float armLift) const;

private:
    enum Part { Body, Head, ArmL, ArmR, ThighL, ThighR, ShinL, ShinR, FootL, FootR, PartCount };
    std::array<Mesh, PartCount> pieces_;
    bool loaded_ = false;
};

void drawRabbit(Mesh& out, const Mat4& root);

} // namespace fl
