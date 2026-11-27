#include "robot.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace fl {
namespace {
constexpr Color shell{0.96f, 0.57f, 0.19f};
constexpr Color dark{0.09f, 0.13f, 0.15f};
constexpr Color joint{0.26f, 0.33f, 0.35f};
constexpr Color light{0.62f, 0.91f, 0.74f};
constexpr Color cream{0.97f, 0.87f, 0.66f};
constexpr Color accent{0.31f, 0.55f, 0.38f};

constexpr float hipY = 0.95f;
constexpr float thighLength = 0.395f;
constexpr float shinLength = 0.415f;
constexpr Vec3 neckPivot{0, 1.525f, 0};
constexpr Vec3 capePivot{0, 1.45f, -0.20f};
constexpr Vec3 shoulderPivot(float sign) { return {sign * 0.392f, 1.39f, 0}; }
constexpr Vec3 hipPivot(float sign) { return {sign * 0.143f, hipY, 0}; }

bool finite(Vec3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void readMaterials(const std::filesystem::path& path, std::unordered_map<std::string, Color>& palette) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open robot MTL");
    std::string material;
    for (std::string line; std::getline(input, line);) {
        std::istringstream tokens(line);
        std::string key;
        if (!(tokens >> key)) continue;
        if (key == "newmtl") {
            if (!(tokens >> material)) throw std::runtime_error("missing MTL material name");
        } else if (key == "Kd") {
            Color color{};
            if (material.empty() || !(tokens >> color.x >> color.y >> color.z) || !finite(color) ||
                std::min({color.x, color.y, color.z}) < 0 || std::max({color.x, color.y, color.z}) > 1) {
                throw std::runtime_error("invalid MTL diffuse color");
            }
            palette[material] = color;
        }
    }
    if (input.bad()) throw std::runtime_error("failed to read robot MTL");
}

std::size_t posIndex(const std::string& corner, std::size_t count) {
    // OBJ face corners can also contain texture or normal indices; this
    // rigid model uses the positions and computes flat normals per face.
    const auto position = corner.substr(0, corner.find('/'));
    std::size_t end = 0;
    const long long index = std::stoll(position, &end);
    if (end != position.size() || index == 0) throw std::runtime_error("invalid vertex index");
    const auto n = static_cast<long long>(count);
    const auto i = index < 0 ? n + index : index - 1;
    if (i < 0 || i >= n) throw std::runtime_error("vertex index out of range");
    return static_cast<std::size_t>(i);
}

struct LegPose { float hip, knee; };

LegPose legPose(float phase, float strength, float pelvisDrop, float thigh, float shin) {
    // Horizontal foot motion alternates; only the forward swing half
    // of each leg's cycle adds a lift. Keep the ground foot level.
    const float step = strength * 0.224f * std::sin(phase);
    const float lift = strength * 0.112f * std::max(0.0f, std::cos(phase));
    const float down = thigh + shin - pelvisDrop - lift;
    const float cosine = (down * down + step * step - thigh * thigh -
                          shin * shin) / (2.0f * thigh * shin);
    const float knee = std::acos(std::clamp(cosine, -1.0f, 1.0f));
    const float hip = std::atan2(-step, down) -
                      std::atan2(shin * std::sin(knee), thigh + shin * std::cos(knee));
    return {hip, knee};
}
} // namespace

bool Robot::load(const std::filesystem::path& file, std::string& error) {
    const std::unordered_map<std::string, Part> groups{
        {"body", Body}, {"head", Head}, {"arm_l", ArmL}, {"arm_r", ArmR},
        {"thigh_l", ThighL}, {"thigh_r", ThighR}, {"shin_l", ShinL}, {"shin_r", ShinR},
        {"foot_l", FootL}, {"foot_r", FootR}, {"cape", Cape}};
    std::unordered_map<std::string, Color> palette;
    std::array<Vec3, PartCount> pivots{{
        {}, neckPivot, shoulderPivot(-1), shoulderPivot(1), hipPivot(-1), hipPivot(1),
        {-0.143f, hipY-thighLength, 0}, {0.143f, hipY-thighLength, 0},
        {-0.143f, hipY-thighLength-shinLength, 0}, {0.143f, hipY-thighLength-shinLength, 0}, capePivot}};

    std::ifstream input(file);
    if (!input) { error = "cannot open robot OBJ"; return false; }

    std::vector<Vec3> positions;
    std::array<Mesh, PartCount> parsed;
    std::array<std::vector<Influence>, PartCount> parsedInfluences;
    std::vector<Influence> positionInfluences;
    std::vector<bool> weightSeen;
    bool skinned = false;
    int part = -1;
    Color color = shell;
    std::string line;
    unsigned lineNumber = 0;
    std::size_t triangleCount = 0;
    try {
        auto rigFile = file;
        rigFile.replace_extension(".rig");
        if (std::filesystem::exists(rigFile)) {
            std::ifstream rig(rigFile);
            if (!rig) throw std::runtime_error("cannot open model rig");
            std::array<bool, PartCount> pivotSeen{};
            bool versionSeen = false;
            for (std::string record; std::getline(rig, record);) {
                if (const auto comment = record.find('#'); comment != std::string::npos) record.resize(comment);
                std::istringstream fields(record);
                std::string key, name;
                if (!(fields >> key)) continue;
                if (key == "version") {
                    int version = 0;
                    if (versionSeen || !(fields >> version) || version != 1)
                        throw std::runtime_error("unsupported or duplicate rig version");
                    versionSeen = true;
                } else if (key == "pivot") {
                    Vec3 pivot;
                    if (!(fields >> name >> pivot.x >> pivot.y >> pivot.z) || !finite(pivot) ||
                        std::max({std::abs(pivot.x), std::abs(pivot.y), std::abs(pivot.z)}) > 3)
                        throw std::runtime_error("invalid rig pivot");
                    const auto group = groups.find(name);
                    if (group == groups.end() || pivotSeen[group->second])
                        throw std::runtime_error("unknown or duplicate rig pivot");
                    pivots[group->second] = pivot;
                    pivotSeen[group->second] = true;
                } else if (key == "weight") {
                    std::size_t index = 0, count = 0;
                    float sum = 0, weight = 0;
                    Influence influence;
                    if (!(fields >> index) || index == 0 || index > maxTriangles * 3)
                        throw std::runtime_error("rig weight vertex out of range");
                    if (index > positionInfluences.size()) {
                        positionInfluences.resize(index);
                        weightSeen.resize(index);
                    }
                    if (weightSeen[index-1]) throw std::runtime_error("duplicate rig weight vertex");
                    while (fields >> name) {
                        const auto group = groups.find(name);
                        if (count == 4 || group == groups.end() || !(fields >> weight) ||
                            !std::isfinite(weight) || weight <= 0 || weight > 1)
                            throw std::runtime_error("invalid rig weight");
                        for (std::size_t i=0; i<count; ++i)
                            if (influence.joints[i] == group->second) throw std::runtime_error("duplicate rig weight joint");
                        influence.joints[count] = group->second;
                        influence.weights[count++] = weight;
                        sum += weight;
                    }
                    if (!count || std::abs(sum-1) > 0.0001f) throw std::runtime_error("rig weights must sum to one");
                    positionInfluences[index-1] = influence;
                    weightSeen[index-1] = true;
                } else throw std::runtime_error("unknown rig record");
                if (fields >> name) throw std::runtime_error("trailing rig data");
            }
            if (rig.bad() || !versionSeen ||
                std::find(pivotSeen.begin(), pivotSeen.end(), false) != pivotSeen.end())
                throw std::runtime_error("incomplete model rig");
            for (int side=0; side<2; ++side) {
                const Vec3 hip=pivots[ThighL+side], knee=pivots[ShinL+side], ankle=pivots[FootL+side];
                if (hip.y-knee.y < .1f || knee.y-ankle.y < .1f ||
                    std::abs(hip.x-knee.x)+std::abs(knee.x-ankle.x)+
                    std::abs(hip.z-knee.z)+std::abs(knee.z-ankle.z) > .0001f)
                    throw std::runtime_error("rig legs must have vertical rest axes");
            }
            skinned = true;
        }
        while (std::getline(input, line)) {
            ++lineNumber;
            if (line == "# forest-patrol: skinning-v1" && !skinned)
                throw std::runtime_error("missing required .rig skinning metadata");
            if (const auto comment = line.find('#'); comment != std::string::npos) line.resize(comment);
            std::istringstream tokens(line);
            std::string key;
            if (!(tokens >> key)) continue;
            if (key == "v") {
                Vec3 v{};
                if (!(tokens >> v.x >> v.y >> v.z) || !finite(v))
                    throw std::runtime_error("invalid vertex coordinates");
                positions.push_back(v);
            } else if (key == "g") {
                std::string name;
                if (!(tokens >> name)) throw std::runtime_error("missing group name");
                const auto it = groups.find(name);
                if (it == groups.end()) throw std::runtime_error("unknown robot part " + name);
                part = it->second;
                color = shell;
            } else if (key == "mtllib") {
                std::string name;
                if (!(tokens >> name)) throw std::runtime_error("missing MTL filename");
                const std::filesystem::path materialFile(name);
                if (materialFile.filename() != materialFile || materialFile.extension() != ".mtl")
                    throw std::runtime_error("MTL must name a file next to the OBJ");
                readMaterials(file.parent_path() / materialFile, palette);
            } else if (key == "usemtl") {
                std::string name;
                if (!(tokens >> name)) throw std::runtime_error("missing material name");
                const auto it = palette.find(name);
                if (it == palette.end()) throw std::runtime_error("unknown robot material " + name);
                color = it->second;
            } else if (key == "f") {
                if (part < 0) throw std::runtime_error("face outside a named part");
                std::vector<std::size_t> corners;
                for (std::string corner; tokens >> corner;) corners.push_back(posIndex(corner, positions.size()));
                if (corners.size() < 3) throw std::runtime_error("face must have at least three corners");
                triangleCount += corners.size() - 2;
                if (triangleCount > maxTriangles)
                    throw std::runtime_error("model exceeds the 6000-triangle real-time budget");
                // The shipped asset has convex polygons with consistent winding.
                const Vec3 pivot = pivots[part];
                const Vec3 a = positions[corners[0]] - pivot;
                for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
                    const Vec3 b = positions[corners[i]] - pivot, c = positions[corners[i+1]] - pivot;
                    const Vec3 n = cross(b - a, c - a);
                    if (dot(n, n) <= 1.0e-14f) throw std::runtime_error("degenerate face");
                    parsed[part].tri(a, b, c, color);
                    if (skinned) {
                        for (auto index : {corners[0], corners[i], corners[i+1]}) {
                            if (index >= weightSeen.size() || !weightSeen[index])
                                throw std::runtime_error("missing rig weight for vertex");
                            parsedInfluences[part].push_back(positionInfluences[index]);
                        }
                    }
                }
            }
        }
        if (input.bad()) throw std::runtime_error("failed to read OBJ");
        if (skinned && (positions.size() != positionInfluences.size() ||
            std::find(weightSeen.begin(), weightSeen.end(), false) != weightSeen.end()))
            throw std::runtime_error("rig weight count does not match OBJ");
        for (const auto& group : groups) {
            if (group.second != Cape && parsed[group.second].vertices.empty())
                throw std::runtime_error("missing geometry for " + group.first);
        }
    } catch (const std::exception& e) {
        error = "robot OBJ line " + std::to_string(lineNumber) + ": " + e.what();
        return false;
    }
    pieces_ = std::move(parsed);
    pivots_ = pivots;
    influences_ = std::move(parsedInfluences);
    skinned_ = skinned;
    vertexCount_ = triangleCount * 3;
    loaded_ = true;
    error.clear();
    return true;
}

void Robot::draw(Mesh& out, const Mat4& root, bool imported,
                 float gaitPhase, float gaitStrength, float armLift) const {
    const bool useModel = imported && loaded_;
    // The caller retains this staging buffer between frames; reserve once for a
    // newly selected mesh instead of growing it while appending individual parts.
    out.vertices.reserve(out.vertices.size() + (useModel ? vertexCount_ : 1600));
    const float strength = std::clamp(gaitStrength, 0.0f, 1.0f);
    const float stride = std::sin(gaitPhase) * strength;
    const float pelvisDrop = strength * (0.033f - 0.014f * std::cos(2.0f * gaitPhase));
    const Mat4 body = root * translation({0, -pelvisDrop, 0});
    const Mat4 head = body * translation(useModel ? pivots_[Head] : neckPivot) * rotationY(-0.07f * stride);
    std::array<Mat4, PartCount> frames;
    const auto box = [&](const Mat4& frame, Vec3 center, Vec3 size, Color color) {
        Mesh part;
        addBox(part, center, size, color);
        appendMesh(out, part, frame);
    };
    const auto model = [&](Part part, const Mat4& frame) {
        if (skinned_) frames[part] = frame;
        else appendMesh(out, pieces_[part], frame);
    };

    if (useModel) {
        model(Body, body);
        model(Head, head);
        model(Cape, body * translation(pivots_[Cape]) *
                    rotationX(0.035f + strength * (0.09f + 0.035f * std::sin(2 * gaitPhase))) *
                    rotationZ(0.025f * stride));
    } else {
        box(body, {0, 1.24f, 0}, {0.58f, 0.50f, 0.34f}, shell);
        box(body, {0, 1.25f, 0.177f}, {0.37f, 0.27f, 0.038f}, dark);
        box(body, {0, 1.25f, 0.200f}, {0.26f, 0.15f, 0.018f}, accent);
        for (float x : {-0.07f, 0.0f, 0.07f})
            box(body, {x, 1.25f, 0.215f}, {0.033f, 0.071f, 0.017f}, light);
        box(body, {0, 1.26f, -0.207f}, {0.37f, 0.29f, 0.10f}, joint);
        box(body, {0, 0.99f, 0}, {0.44f, 0.15f, 0.29f}, dark);
        box(body, {0, 1.515f, 0}, {0.21f, 0.10f, 0.21f}, joint);
        box(head, {0, 0.158f, 0}, {0.48f, 0.28f, 0.33f}, shell);
        box(head, {0, 0.152f, 0.167f}, {0.40f, 0.17f, 0.045f}, dark);
        for (float x : {-0.105f, 0.105f})
            box(head, {x, 0.168f, 0.195f}, {0.097f, 0.049f, 0.020f}, light);
        box(head, {0, 0.105f, 0.196f}, {0.090f, 0.019f, 0.020f}, joint);
        box(head, {0.136f, 0.321f, -0.044f}, {0.041f, 0.125f, 0.041f}, dark);
        box(head, {0.136f, 0.396f, -0.044f}, {0.062f, 0.055f, 0.062f}, light);
    }

    for (int side = 0; side < 2; ++side) {
        const float sign = side == 0 ? -1.0f : 1.0f;
        const float armPitch = -sign * 0.37f * stride - (side == 1 ? armLift : 0.0f);
        const Vec3 shoulder = useModel ? pivots_[ArmL+side] : shoulderPivot(sign);
        const Vec3 hip = useModel ? pivots_[ThighL+side] : hipPivot(sign);
        const float thighSize = useModel ? hip.y-pivots_[ShinL+side].y : thighLength;
        const float shinSize = useModel ? pivots_[ShinL+side].y-pivots_[FootL+side].y : shinLength;
        const Mat4 arm = body * translation(shoulder) *
                         rotationX(armPitch) * rotationZ(useModel && skinned_ ? 0.f : sign * 0.10f);
        const LegPose p = legPose(gaitPhase + (side == 0 ? 0.0f : pi), strength, pelvisDrop, thighSize, shinSize);
        const Mat4 thigh = body * translation(hip) * rotationX(p.hip);
        const Mat4 shin = thigh * translation({0, -thighSize, 0}) * rotationX(p.knee);
        const Mat4 foot = shin * translation({0, -shinSize, 0}) * rotationX(-p.knee - p.hip);
        if (useModel) {
            model(side == 0 ? ArmL : ArmR, arm);
            model(side == 0 ? ThighL : ThighR, thigh);
            model(side == 0 ? ShinL : ShinR, shin);
            model(side == 0 ? FootL : FootR, foot);
        } else {
            box(arm, {-sign * 0.03f, 0, 0}, {0.17f, 0.19f, 0.18f}, joint);
            box(arm, {0, -0.17f, 0}, {0.20f, 0.30f, 0.20f}, shell);
            box(arm, {0, -0.34f, 0}, {0.135f, 0.11f, 0.14f}, dark);
            box(arm, {0, -0.45f, 0.012f}, {0.174f, 0.15f, 0.17f}, cream);
            box(arm, {0, -0.54f, 0.027f}, {0.147f, 0.08f, 0.14f}, joint);
            box(thigh, {0, -0.20f, 0}, {0.207f, 0.34f, 0.22f}, shell);
            box(shin, {0, 0, 0}, {0.19f, 0.138f, 0.18f}, joint);
            box(shin, {0, -0.19f, 0.015f}, {0.178f, 0.275f, 0.19f}, cream);
            box(shin, {0, -0.33f, -0.010f}, {0.102f, 0.11f, 0.14f}, joint);
            box(foot, {0, -0.064f, 0.065f}, {0.213f, 0.125f, 0.33f}, dark);
            box(foot, {0, -0.119f, 0.065f}, {0.216f, 0.042f, 0.33f}, joint);
        }
    }
    if (useModel && skinned_) {
        std::array<Mat4, PartCount> normalFrames;
        for (int part=0; part<PartCount; ++part) {
            const auto& m = frames[part];
            const Vec3 x{m.m[0],m.m[1],m.m[2]}, y{m.m[4],m.m[5],m.m[6]}, z{m.m[8],m.m[9],m.m[10]};
            Vec3 cx=cross(y,z), cy=cross(z,x), cz=cross(x,y);
            if (dot(x,cx)<0) { cx=-cx; cy=-cy; cz=-cz; }
            auto& n=normalFrames[part];
            n=identity();
            n.m[0]=cx.x; n.m[1]=cx.y; n.m[2]=cx.z;
            n.m[4]=cy.x; n.m[5]=cy.y; n.m[6]=cy.z;
            n.m[8]=cz.x; n.m[9]=cz.y; n.m[10]=cz.z;
        }
        for (int part=0; part<PartCount; ++part) {
            for (std::size_t i=0; i<pieces_[part].vertices.size(); ++i) {
                Vertex vertex=pieces_[part].vertices[i];
                const Vec3 rest=vertex.pos+pivots_[part], normal=vertex.normal;
                vertex.pos={}; vertex.normal={};
                const auto& influence=influences_[part][i];
                for (int j=0; j<4; ++j) {
                    const float weight=influence.weights[j];
                    if (weight==0) continue;
                    const auto bone=influence.joints[j];
                    vertex.pos += transformPoint(frames[bone], rest-pivots_[bone])*weight;
                    vertex.normal += transformVector(normalFrames[bone], normal)*weight;
                }
                vertex.normal=normalize(vertex.normal);
                out.vertices.push_back(vertex);
            }
        }
    }
}

void drawRabbit(Mesh& out, const Mat4& root) {
    // Grounded, +Z-facing, with a white tail and darker ear tips.
    // An immutable mesh is enough: the scene controls its root arc and heading.
    static const Mesh rabbit = [] {
        Mesh mesh;
        constexpr Color fur{0.77f, 0.60f, 0.44f};
        constexpr Color cheek{0.88f, 0.75f, 0.57f};
        constexpr Color innerEar{0.74f, 0.39f, 0.36f};
        constexpr Color white{0.95f, 0.89f, 0.78f};
        constexpr Color eye{0.065f, 0.047f, 0.042f};
        addEllipsoid(mesh, {0, 0.23f, -0.06f}, {0.185f, 0.18f, 0.26f}, fur);
        addEllipsoid(mesh, {0, 0.34f, 0.196f}, {0.143f, 0.14f, 0.158f}, fur);
        addEllipsoid(mesh, {0, 0.282f, 0.294f}, {0.106f, 0.083f, 0.085f}, cheek);
        addEllipsoid(mesh, {0, 0.299f, 0.372f}, {0.042f, 0.026f, 0.025f}, innerEar, 8, 5);
        addEllipsoid(mesh, {0, 0.20f, -0.308f}, {0.087f, 0.086f, 0.090f}, white, 10, 6);
        for (float sign : {-1.0f, 1.0f}) {
            addEllipsoid(mesh, {sign*0.132f, 0.366f, 0.253f}, {0.024f, 0.029f, 0.030f}, eye, 8, 6);
            addEllipsoid(mesh, {sign*0.151f, 0.376f, 0.268f}, {0.008f, 0.008f, 0.008f}, white, 8, 5);
            addEllipsoid(mesh, {sign*0.127f, 0.073f, -0.128f}, {0.108f, 0.073f, 0.14f}, fur);
            addEllipsoid(mesh, {sign*0.099f, 0.046f, 0.188f}, {0.064f, 0.046f, 0.120f}, cheek);
            Mesh ear;
            addEllipsoid(ear, {0, 0.135f, 0}, {0.044f, 0.174f, 0.045f}, fur, 8, 6);
            addEllipsoid(ear, {0, 0.141f, 0.033f}, {0.027f, 0.124f, 0.021f}, innerEar, 8, 6);
            appendMesh(mesh, ear, translation({sign*0.073f, 0.41f, 0.156f}) *
                       rotationZ(-sign*0.20f) * rotationX(-0.24f));
        }
        return mesh;
    }();
    appendMesh(out, rabbit, root);
}

} // namespace fl
