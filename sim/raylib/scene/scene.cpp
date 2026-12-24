#include "scene/scene.hpp"

#include "scene/frames.hpp"

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/vec3.hpp>

#include <rlgl.h>

#include <cmath>
#include <cstddef>
#include <span>

namespace sim {

namespace {

// The camera: tilted up 25 degrees, as a racing quad's is for flying fast, 6 cm ahead of the quad's
// middle and 2 cm below its arms, with a wide lens.
constexpr float kUptiltDeg = 25.0F;
constexpr fc::Vec3 kLensM{.x = 0.06F, .y = 0.0F, .z = 0.02F};
constexpr float kFovyDeg = 80.0F;

// The physics puts the quad's lowest point at its position; its arms are this far up.
constexpr fc::Vec3 kArmsM{.x = 0.0F, .y = 0.0F, .z = -0.0334F};

// A plain dark scene, so the white hoops stand out.
constexpr Color kSky{30, 33, 36, 255};
constexpr Color kHoop = WHITE;

// The ground: one grey, marked out in tiles kTileM square by lighter lines. It is a square that
// reaches as far as the camera draws on every side (GroundTiles), and it is drawn under the
// camera wherever that is, so the camera never sees its edge.
constexpr float kTileM = 1.0F;
constexpr Color kGroundGrey{50, 54, 58, 255};
constexpr Color kTileLine{82, 87, 92, 255};
// One tile's texture: this many pixels across, so its lines stay sharp up close, with a line this
// many pixels wide along each edge (two tiles side by side make a line twice as wide).
constexpr int kTilePx = 64;
constexpr int kTileLinePx = 1;

Vector3 to_raylib(fc::Vec3 ned) {
    const fc::Vec3 s = to_screen(ned);
    return Vector3{s.x, s.y, s.z};
}

// Each triangle in the hoops' colour, darker the more it faces sideways, so the bars' sides and
// tops read apart without lighting.
void draw_hoops(const std::vector<Triangle>& hoops) {
    // Both sides of each triangle are drawn: they aren't all wound the same way round. raylib
    // only collects triangles as they are given to it and draws them later, all at once, with
    // whatever the switch says by then. So what it has collected is drawn before the switch goes
    // off, and the hoops before it goes back on. Without those two lines the switch did nothing.
    rlDrawRenderBatchActive();
    rlDisableBackfaceCulling();
    for (const Triangle& t : hoops) {
        const fc::Vec3 normal = fc::normalized(fc::cross(t.b - t.a, t.c - t.a));
        const float shade = 0.6F + (0.4F * std::fabs(normal.z));
        DrawTriangle3D(to_raylib(t.a), to_raylib(t.b), to_raylib(t.c),
                       ColorBrightness(kHoop, shade - 1.0F));
    }
    rlDrawRenderBatchActive();
    rlEnableBackfaceCulling();
}

} // namespace

Camera3D fpv_camera(const QuadState& s) {
    // In the body frame (forward, right, down): the lens looks forward and up, and the top of the
    // picture leans back with it.
    const float tilt = fc::deg_to_rad(kUptiltDeg);
    const fc::Vec3 lens{.x = std::cos(tilt), .y = 0.0F, .z = -std::sin(tilt)};
    const fc::Vec3 top{.x = -std::sin(tilt), .y = 0.0F, .z = -std::cos(tilt)};
    const fc::Vec3 eye = s.position_m + fc::rotate(s.attitude, kArmsM + kLensM);
    Camera3D c{};
    c.projection = CAMERA_PERSPECTIVE;
    c.position = to_raylib(eye);
    c.target = to_raylib(eye + fc::rotate(s.attitude, lens));
    c.up = to_raylib(fc::rotate(s.attitude, top));
    c.fovy = kFovyDeg;
    return c;
}

GroundTiles::GroundTiles() {
    // One tile's texture, grey with a line round its edge, repeated across the ground by the
    // graphics card. Its mipmaps fade far-off lines into the grey, where single pixels would
    // shimmer, and anisotropic filtering keeps lines seen at a low angle sharp rather than blurred.
    Image tile = GenImageColor(kTilePx, kTilePx, kGroundGrey);
    const auto size = static_cast<float>(kTilePx);
    ImageDrawRectangleLinesEx(&tile, Rectangle{0.0F, 0.0F, size, size}, kTileLinePx, kTileLine);
    tiles_ = LoadTextureFromImage(tile);
    UnloadImage(tile);
    GenTextureMipmaps(&tiles_);
    // Trilinear first: it is what makes the graphics card use the mipmaps at all. Asking for
    // anisotropic filtering alone only adds to the filter there already is, which for a new
    // texture is none: the far-off lines were single pixels, and shimmered.
    SetTextureFilter(tiles_, TEXTURE_FILTER_TRILINEAR);
    SetTextureFilter(tiles_, TEXTURE_FILTER_ANISOTROPIC_16X);
    SetTextureWrap(tiles_, TEXTURE_WRAP_REPEAT);

    // A square reaching as far as the camera draws (raylib's own limit, 4 km) on every side of
    // its middle. A plane's texture coordinates run from 0 to 1 across it: stretch them so the
    // texture repeats once every tile, and move it half a tile over, so the take-off pad sits in
    // the middle of a tile rather than on a line running right under the camera.
    const float across_m = 2.0F * static_cast<float>(rlGetCullDistanceFar());
    const Mesh plane = GenMeshPlane(across_m, across_m, 1, 1);
    const std::span<float> uvs{plane.texcoords, static_cast<std::size_t>(plane.vertexCount) * 2};
    for (float& uv : uvs) {
        uv = (uv * across_m / kTileM) + 0.5F;
    }
    UpdateMeshBuffer(plane, 1, plane.texcoords,
                     plane.vertexCount * 2 * static_cast<int>(sizeof(float)), 0);
    model_ = LoadModelFromMesh(plane);
    model_.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = tiles_;
}

GroundTiles::~GroundTiles() {
    UnloadModel(model_); // the mesh; raylib leaves a model's textures to whoever made them
    UnloadTexture(tiles_);
}

void GroundTiles::draw(Vector3 eye) const {
    // Under the camera, to the nearest whole tile: moved by whole tiles, the lines stay where
    // they are on the ground.
    const auto whole_tiles = [](float metres) { return std::round(metres / kTileM) * kTileM; };
    DrawModel(model_, Vector3{whole_tiles(eye.x), 0.0F, whole_tiles(eye.z)}, 1.0F, WHITE);
}

void draw_scene(const Camera3D& camera, const GroundTiles& ground,
                const std::vector<Triangle>& hoops) {
    ClearBackground(kSky);
    BeginMode3D(camera);
    ground.draw(camera.position);
    draw_hoops(hoops);
    EndMode3D();
}

} // namespace sim
