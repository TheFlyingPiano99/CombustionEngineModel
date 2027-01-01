#pragma once

#include "render/inventory_paint.hpp"
#include "workshop/pocket_compass.hpp"
#include "common/geometry.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace SimulatorSandbox {

namespace inventory {

// Model units are case radii. +Z comes out of the glass towards the
// viewer. The fourth paint channel is polish, not opacity.
struct Vertex {
    Vector3 position;
    Color paint;
};

struct Compass {
    enum Part { casework, lid, card, needle, count };
    struct Range { uint32_t first, size; };
    std::array<Range, count> parts{};
    std::vector<Vertex> vertices;

    static constexpr float hingeY=.99f, hingeZ=.165f, pivotZ=.085f;
    static constexpr float bladeWidth=.086f, bladeLength=.534f, capRadius=.053f;
    static constexpr float capBase=-.014f, capTop=.043f;

    // The card shader traces the light ray in the blade's own frame. Use
    // the same rotation as the mesh, including pitch and both pivot axes.
    static Quaternion toBlade(Matrix pointer) {
        return QuaternionInvert(QuaternionFromMatrix(pointer));
    }

    // The graduated face is part of the case. Both rocking axes go
    // through the pin *before* the needle swings about local north.
    static std::array<Matrix, count> transforms(const workshop::PocketCompass& motion) {
        const auto body = MatrixRotateX(motion.pitch());
        auto cover = MatrixMultiply(MatrixTranslate(0,-hingeY,-hingeZ),MatrixRotateX(-motion.lid()));
        cover = MatrixMultiply(cover,MatrixTranslate(0,hingeY,hingeZ));
        auto pointer = MatrixMultiply(MatrixRotateY(motion.roll()), MatrixRotateX(motion.rock()));
        pointer = MatrixMultiply(pointer,MatrixRotateZ(motion.azimuth()));
        pointer = MatrixMultiply(pointer,MatrixTranslate(0,0,pivotZ));
        return {body,MatrixMultiply(cover,body),body,MatrixMultiply(pointer,body)};
    }

    Compass() {
        const auto& model=fbx::asset("compass");
        constexpr const char* names[count]={"Case","Lid","Dial","Needle"};
        for(int i=0;i<count;++i) {
            const auto& part=model.require(names[i]);
            parts[i]={uint32_t(vertices.size()),uint32_t(part.size())};
            for(auto& v:part) vertices.push_back({v.position,paintBytes(v.material)});
        }
    }
};
} // namespace inventory

} // namespace SimulatorSandbox
