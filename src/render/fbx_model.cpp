#include "ui/primitives.hpp"
#include "render/fbx_model.hpp"
#include "common/paths.hpp"
#include "workshop/scene_units.hpp"
#include <ufbx.h>
#include "car/equipment_layout.hpp"
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <stdexcept>

namespace SimulatorSandbox {

namespace fbx {
const Triangles& Model::require(std::string_view name) const {
    const auto it=parts.find(name);
    if(it==parts.end()) throw std::runtime_error(path.string()+": missing FBX mesh "+std::string(name));
    return it->second;
}

void Model::append(Triangles& out,std::string_view name,Vector3 offset,Matrix rotation) const {
    const auto& src=require(name);
    const auto first=out.size();
    out.insert(out.end(),src.begin(),src.end());
    for(size_t i=first;i<out.size();++i) {
        auto& v=out[i];
        v.position=Vector3Add(Vector3Transform(v.position,rotation),offset);
        v.normal=Vector3Transform(v.normal,rotation);
    }
}

Model load(const std::filesystem::path& path) {
    ufbx_load_opts opts{};
    opts.file_format=UFBX_FILE_FORMAT_FBX;
    opts.target_axes=ufbx_axes_right_handed_z_up;
    // DCC tools can move the unit conversion into a parent transform.
    // Normalize back to the coordinate space consumed by each simulation.
    const auto file=path.filename();
    opts.target_unit_meters=(file=="launch.fbx" || file=="hangar.fbx") ? 1./test_stand::unitsPerMeter : 1.;
    opts.generate_missing_normals=true;
    opts.temp_allocator.memory_limit=512u<<20;
    opts.result_allocator.memory_limit=512u<<20;
    ufbx_error error{};
    const auto filename=path.u8string();
    std::unique_ptr<ufbx_scene,decltype(&ufbx_free_scene)> scene(
        ufbx_load_file(reinterpret_cast<const char*>(filename.c_str()),&opts,&error),ufbx_free_scene);
    if(!scene) throw std::runtime_error(path.string()+": "+error.description.data);
    Model result{path};
    for(const auto* node:scene->nodes) {
        const auto* mesh=node->mesh;
        if(!mesh) continue;
        const std::string name(node->name.data,node->name.length);
        const auto fail=[&](const char* reason) {
            throw std::runtime_error(path.string()+": "+name+": "+reason);
        };
        if(name.empty() || result.parts.contains(name)) fail("missing or duplicate mesh name");
        if(file=="truck-crane.fbx" || file=="flatbed-trailer.fbx") {
            auto* tag=ufbx_find_prop(&node->props,"SimulationPart");
            if(!tag || std::string_view(tag->value_str.data,tag->value_str.length)!=name)
                fail("expected matching SimulationPart");
        }
        const ufbx_vertex_vec4* paint=nullptr;
        const ufbx_vertex_vec2* binding=nullptr;
        for(auto& set:mesh->color_sets)
            if(std::string_view(set.name.data,set.name.length)=="Paint") paint=&set.vertex_color;
        for(auto& set:mesh->uv_sets)
            if(std::string_view(set.name.data,set.name.length)=="ShaderAndBinding") binding=&set.vertex_uv;
        if(!paint || !paint->exists || !binding || !binding->exists || !mesh->vertex_normal.exists)
            fail("expected Paint, ShaderAndBinding and normals");
        const auto& transform=node->geometry_to_world;
        const auto normals=ufbx_matrix_for_normals(&transform);
        const bool identity=transform.m00==1 && transform.m11==1 && transform.m22==1 &&
            transform.m01==0 && transform.m02==0 && transform.m10==0 &&
            transform.m12==0 && transform.m20==0 && transform.m21==0;
        const bool mirrored=ufbx_matrix_determinant(&transform)<0;
        auto& out=result.parts[name];
        out.reserve(mesh->num_triangles*3);
        std::vector<uint32_t> indices(mesh->max_face_triangles*3);
        for(auto face:mesh->faces) {
            const size_t count=3*ufbx_triangulate_face(indices.data(),indices.size(),mesh,face);
            if(!count) fail("invalid polygon");
            for(size_t k=0;k<count;++k) {
                const auto i=indices[mirrored ? (k/3)*3+(2-k%3) : k];
                const auto p=ufbx_transform_position(&transform,ufbx_get_vertex_vec3(&mesh->vertex_position,i));
                const auto n=ufbx_transform_direction(&normals,ufbx_get_vertex_vec3(&mesh->vertex_normal,i));
                const auto c=ufbx_get_vertex_vec4(paint,i);
                const auto uv=ufbx_get_vertex_vec2(binding,i);
                for(double value:{p.x,p.y,p.z,n.x,n.y,n.z,c.x,c.y,c.z,uv.x,uv.y})
                    if(!std::isfinite(float(value))) fail("non-finite vertex");
                if(uv.y<0 || uv.y>UINT32_MAX || std::floor(uv.y)!=uv.y) fail("invalid binding index");
                const Vector3 normal{float(n.x),float(n.y),float(n.z)};
                out.push_back({{float(p.x),float(p.y),float(p.z)},identity ? normal : Vector3Normalize(normal),
                               {float(c.x),float(c.y),float(c.z),float(uv.x)},uint32_t(uv.y)});
            }
        }
        if(out.empty()) fail("empty mesh");
    }
    if(result.parts.empty()) throw std::runtime_error(path.string()+": no meshes");
    if(file=="truck-crane.fbx") for(auto part:rig::craneParts) result.require(part);
    if(file=="flatbed-trailer.fbx") for(auto part:rig::trailerParts) result.require(part);
    if(file=="truck.fbx") for(auto part:{"Bed","Pintle","PintleLatch"}) result.require(part);
    return result;
}

std::filesystem::path assetPath(std::string_view name) {
    static const auto root=[]() -> std::filesystem::path {
#ifdef _WIN32
        const auto* dir=_wgetenv(L"ENGINE_MODEL_DIR");
#else
        const auto* dir=std::getenv("ENGINE_MODEL_DIR");
#endif
        if(dir && *dir) return dir;
        return paths::resources()/"assets"/"models";
    }();
    return root/(std::string(name)+".fbx");
}

const Model& asset(std::string_view name) {
    static std::mutex mutex;
    static std::map<std::string,Model,std::less<>> cache;
    std::lock_guard lock(mutex);
    if(auto it=cache.find(name);it!=cache.end()) return it->second;
    return cache.emplace(name,load(assetPath(name))).first->second;
}
}

} // namespace SimulatorSandbox
