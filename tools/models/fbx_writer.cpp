#include "fbx_writer.hpp"
#include "common/game_identity.hpp"
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <zlib.h>

namespace SimulatorSandbox {

namespace fbx {
namespace {
// Binary FBX 7.4 nodes carry absolute end offsets, including nested records.
// Emit only the model subset used by the simulator. No application-private blob.
struct Writer {
    static_assert(std::endian::native==std::endian::little);
    std::vector<char> bytes;

    void raw(std::string_view s) { bytes.insert(bytes.end(),s.begin(),s.end()); }
    void zeros(size_t count) { bytes.resize(bytes.size()+count); }
    template<class T> void scalar(T x) { raw({reinterpret_cast<const char*>(&x),sizeof x}); }
    void property(int32_t x) { scalar('I'); scalar(x); }
    void property(int64_t x) { scalar('L'); scalar(x); }
    void property(double x) { scalar('D'); scalar(x); }
    void property(std::string_view s) { scalar('S'); scalar(uint32_t(s.size())); raw(s); }

    template<class T> void property(const std::vector<T>& data) {
        scalar(std::is_same_v<T,double> ? 'd' : 'i');
        scalar(uint32_t(data.size()));
        scalar(uint32_t(1));
        const auto size=uLong(data.size()*sizeof(T));
        uLongf compressed=compressBound(size);
        const auto start=bytes.size();
        zeros(4+compressed);
        if(compress2(reinterpret_cast<Bytef*>(bytes.data()+start+4),&compressed,
                     reinterpret_cast<const Bytef*>(data.data()),size,6)!=Z_OK)
            throw std::runtime_error("FBX array compression failed");
        patch(start,uint32_t(compressed));
        bytes.resize(start+4+compressed);
    }
    void patch(size_t at,uint32_t value) { std::memcpy(bytes.data()+at,&value,4); }
    template<class... Args> size_t begin(std::string_view name,const Args&... args) {
        const auto offset=bytes.size();
        zeros(4);
        scalar(uint32_t(sizeof...(args)));
        zeros(4);
        scalar(uint8_t(name.size()));
        raw(name);
        const auto start=bytes.size();
        (property(args),...);
        patch(offset+8,uint32_t(bytes.size()-start));
        return offset;
    }
    void end(size_t offset,bool children=true) {
        if(children) zeros(13);
        patch(offset,uint32_t(bytes.size()));
    }
    template<class... Args> void field(std::string_view name,const Args&... args) {
        end(begin(name,args...),false);
    }

    void geometry(const std::string& name,const Triangles& mesh,int64_t id) {
        if(mesh.empty() || mesh.size()%3) throw std::runtime_error("Invalid triangle stream: "+name);
        std::vector<double> positions,normals,colors,binding;
        std::vector<int32_t> indices;
        for(const auto& [p,n,c,part]:mesh) {
            positions.insert(positions.end(),{p.x,p.y,p.z});
            normals.insert(normals.end(),{n.x,n.y,n.z});
            colors.insert(colors.end(),{c.x,c.y,c.z,1.});
            binding.insert(binding.end(),{double(c.w),double(part)});
            const auto i=int32_t(indices.size());
            indices.push_back(i%3==2 ? ~i : i);
        }
        const auto geom=begin("Geometry",id,name+std::string("\0\1Geometry",10),"Mesh");
        field("GeometryVersion",124);
        field("Vertices",positions);
        field("PolygonVertexIndex",indices);
        const auto layer=[&](const char* type,const char* label,const char* attr,const auto& array) {
            const auto l=begin(type,0);
            field("Version",101);
            field("Name",label);
            field("MappingInformationType","ByPolygonVertex");
            field("ReferenceInformationType","Direct");
            field(attr,array);
            end(l);
        };
        layer("LayerElementNormal","Normal","Normals",normals);
        layer("LayerElementColor","Paint","Colors",colors);
        layer("LayerElementUV","ShaderAndBinding","UV",binding);
        const auto layers=begin("Layer",0);
        field("Version",100);
        for(auto type:{"LayerElementNormal","LayerElementColor","LayerElementUV"}) {
            const auto elem=begin("LayerElement");
            field("Type",type);
            field("TypedIndex",0);
            end(elem);
        }
        end(layers);
        end(geom);
        const auto model=begin("Model",int64_t(id+1),name+std::string("\0\1Model",7),"Mesh");
        field("Version",232);
        const auto properties=begin("Properties70");
        field("P","SimulationPart","KString","","U",name);
        end(properties);
        end(model);
    }
};
}

void write(const std::filesystem::path& path,const Parts& parts,double metresPerUnit) {
    Writer w;
    w.raw({"Kaydara FBX Binary  \0\x1a\0",23});
    w.scalar(7400);
    const auto header=w.begin("FBXHeaderExtension");
    w.field("FBXHeaderVersion",1003);
    w.field("FBXVersion",7400);
    w.field("Creator",game::title);
    w.end(header);
    const auto settings=w.begin("GlobalSettings");
    w.field("Version",1000);
    const auto props=w.begin("Properties70");
    w.field("P","UpAxis","int","Integer","",2);
    w.field("P","UpAxisSign","int","Integer","",1);
    w.field("P","FrontAxis","int","Integer","",1);
    w.field("P","FrontAxisSign","int","Integer","",-1);
    w.field("P","CoordAxis","int","Integer","",0);
    w.field("P","CoordAxisSign","int","Integer","",1);
    w.field("P","UnitScaleFactor","double","Number","",100*metresPerUnit);
    w.end(props);
    w.end(settings);
    const auto objects=w.begin("Objects");
    int64_t id=100;
    for(const auto& [name,mesh]:parts) {
        w.geometry(name,mesh,id);
        id+=2;
    }
    w.end(objects);
    const auto connections=w.begin("Connections");
    for(int64_t i=100;i<id;i+=2) {
        w.field("C","OO",i,int64_t(i+1));
        w.field("C","OO",int64_t(i+1),int64_t(0));
    }
    w.end(connections);
    w.zeros(13);
    w.zeros(16);
    w.zeros(16-w.bytes.size()%16);
    w.zeros(4);
    w.scalar(7400);
    w.zeros(120);
    w.raw({"\xf8\x5a\x8c\x6a\xde\xf5\xd9\x7e\xec\xe9\x0c\xe3\x75\x8f\x29\x0b",16});
    std::ofstream out;
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out.open(path,std::ios::binary);
    out.write(w.bytes.data(),w.bytes.size());
    out.close();
}
}

} // namespace SimulatorSandbox
