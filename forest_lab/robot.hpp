#pragma once

#include "geometry.hpp"

#include <array>
#include <filesystem>
#include <string>

namespace fl {

enum class CharacterModel { Block, Obj, Batman };
inline const char* modelName(CharacterModel model) {
    return model == CharacterModel::Batman ? "batman" : model == CharacterModel::Obj ? "obj" : "block";
}
inline CharacterModel nextModel(CharacterModel model, bool objAvailable, bool batmanAvailable) {
    for (int i = 0; i < 3; ++i) {
        model = static_cast<CharacterModel>((static_cast<int>(model) + 1) % 3);
        if (model == CharacterModel::Block ||
            (model == CharacterModel::Obj ? objAvailable : batmanAvailable)) return model;
    }
    return CharacterModel::Block;
}

// Imported meshes share the same pose in all visual modes. An optional .rig
// supplies model-specific pivots and blended weights for continuous joints.
// Lengths are in scene units. Gait phase and armLift are in radians.
struct Robot {
    static constexpr std::size_t maxTriangles = 6000;
    bool load(const std::filesystem::path& file, std::string& error);
    std::size_t triangleCount() const { return vertexCount_ / 3; }
    bool skinned() const { return skinned_; }
    void draw(Mesh& out, const Mat4& root, bool imported,
              float gaitPhase, float gaitStrength, float armLift) const;

private:
    enum Part { Body, Head, ArmL, ArmR, ThighL, ThighR, ShinL, ShinR, FootL, FootR, Cape, PartCount };
    struct Influence {
        std::array<Part, 4> joints{};
        std::array<float, 4> weights{};
    };
    std::array<Mesh, PartCount> pieces_;
    std::array<Vec3, PartCount> pivots_{};
    std::array<std::vector<Influence>, PartCount> influences_;
    std::size_t vertexCount_ = 0;
    bool loaded_ = false;
    bool skinned_ = false;
};

void drawRabbit(Mesh& out, const Mat4& root);

} // namespace fl
