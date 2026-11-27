#include "robot.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace fl;
namespace fs = std::filesystem;
namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
bool finite(Vec3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
void checkPose(const Robot& robot, float phase, float strength, float arm) {
    Mesh mesh;
    robot.draw(mesh, identity(), true, phase, strength, arm);
    require(mesh.vertices.size() == robot.triangleCount()*3, "pose lost model geometry");
    for (const auto& v : mesh.vertices) {
        require(finite(v.pos) && finite(v.normal) && finite(v.color), "nonfinite animated geometry");
        require(std::abs(length(v.normal)-1) < 0.001f, "invalid face normal");
        require(v.pos.y >= -0.012f && v.pos.y < 2.1f, "foot penetration or unbounded pose");
        require(std::abs(v.pos.x) < .85f && std::abs(v.pos.z) < 1.f, "unbounded animated pose");
    }
}
struct TempObj {
    fs::path path = fs::current_path()/"forest_model_invalid.obj";
    fs::path rig = fs::current_path()/"forest_model_invalid.rig";
    ~TempObj() { std::error_code ignored; fs::remove(path, ignored); fs::remove(rig, ignored); }
    void write(const std::string& content) const { std::ofstream(path) << content; }
};
void verify(const fs::path& assets) {
    Robot original, batman;
    std::string error;
    if (!original.load(assets/"robot.obj", error)) throw std::runtime_error(error);
    if (!batman.load(assets/"batman.obj", error)) throw std::runtime_error(error);
    require(original.triangleCount() == 2872, "original robot changed unexpectedly");
    require(batman.triangleCount() >= 5000 && batman.triangleCount() <= Robot::maxTriangles,
            "Batman exceeded its asset budget or lost a large part");
    require(batman.skinned() && !original.skinned(), "imported rig or original rigid model changed");
    for (const auto* model : {&original, &batman}) {
        checkPose(*model, 0, 0, 0);
        for (int i=0; i<32; ++i) {
            checkPose(*model, i*pi/16, 1, 0);
            checkPose(*model, i*pi/16, 1, .95f);
        }
    }
    Mesh still, raised, walking;
    batman.draw(still, identity(), true, 0, 0, 0);
    batman.draw(raised, identity(), true, 0, 0, .95f);
    batman.draw(walking, identity(), true, pi*.3f, 1, 0);
    std::size_t armChanges=0, gaitChanges=0;
    for (std::size_t i=0; i<still.vertices.size(); ++i) {
        armChanges += length(still.vertices[i].pos-raised.vertices[i].pos) > .01f;
        gaitChanges += length(still.vertices[i].pos-walking.vertices[i].pos) > .01f;
    }
    require(armChanges > 400 && gaitChanges > 1200, "Batman arm/gait did not animate");

    auto selected = CharacterModel::Block;
    for (auto expected : {CharacterModel::Obj, CharacterModel::Batman, CharacterModel::Block}) {
        selected=nextModel(selected, true, true);
        require(selected==expected, "three-model cycle is incomplete");
    }
    require(nextModel(CharacterModel::Block, false, true)==CharacterModel::Batman,
            "missing original model prevents selecting Batman");
    require(nextModel(CharacterModel::Obj, true, false)==CharacterModel::Block,
            "missing Batman was selected");
    require(nextModel(CharacterModel::Block, false, false)==CharacterModel::Block,
            "unavailable model was selected");

    TempObj malformed;
    malformed.write("v 0 0 0\nv 1 0 0\nv 0 1 0\ng body\nf 1 2 3\n");
    require(!batman.load(malformed.path, error) && error.find("missing geometry")!=std::string::npos,
            "incomplete articulated asset was accepted");
    malformed.write("v 0 0 0\nv 1 0 0\nv 0 1 0\ng body\nf 1 2 99\n");
    require(!batman.load(malformed.path, error) && error.find("out of range")!=std::string::npos,
            "invalid vertex index was accepted");
    malformed.write("# forest-patrol: skinning-v1\n");
    require(!batman.load(malformed.path, error) && error.find("required .rig")!=std::string::npos,
            "skinned asset silently fell back after losing its rig");
    std::string large = "v 0 0 0\nv 1 0 0\nv 0 1 0\ng body\n";
    for (std::size_t i=0; i<=Robot::maxTriangles; ++i) large+="f 1 2 3\n";
    malformed.write(large);
    require(!batman.load(malformed.path, error) && error.find("budget")!=std::string::npos,
            "high-poly model was accepted");
    for (const auto& bad : {
             std::string("version 2\n"),
             std::string("version 1\nweight 1 body -1\n"),
             std::string("version 1\nweight 1 body .5\n"),
             std::string("version 1\nweight 1 body .5 body .5\n"),
             std::string("version 1\nweight 18001 body 1\n"),
             std::string("version 1\nweight 1 unknown 1\n"),
             std::string("version 1\npivot head 0 1 0\npivot head 0 1 0\n"),
             std::string("version 1\n")}) {
        std::ofstream(malformed.rig) << bad;
        require(!batman.load(malformed.path, error) && error.find("rig")!=std::string::npos,
                "malformed skinning metadata was accepted");
    }
    Mesh afterFailedReload;
    batman.draw(afterFailedReload, identity(), true, 0, 0, 0);
    require(afterFailedReload.vertices.size()==still.vertices.size(), "failed reload destroyed active model");
    for (std::size_t i=0; i<still.vertices.size(); ++i)
        require(length(still.vertices[i].pos-afterFailedReload.vertices[i].pos)<1e-6f,
                "failed reload changed active geometry");
    require(batman.skinned(), "failed reload discarded the rig");
    Mesh walkingAfterFailure;
    batman.draw(walkingAfterFailure, identity(), true, pi*.3f, 1, 0);
    for (std::size_t i=0; i<walking.vertices.size(); ++i)
        require(length(walking.vertices[i].pos-walkingAfterFailure.vertices[i].pos)<1e-6f,
                "failed reload changed joint animation");
    std::cout << "Robot " << original.triangleCount() << "; Batman " << batman.triangleCount()
              << " triangles. Three-model selection, 130 poses, blended joints and import guards passed.\n";
}
}
int main(int argc, char** argv) {
    try {
        require(argc==2, "expected asset directory");
        verify(fs::path(argv[1]));
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
