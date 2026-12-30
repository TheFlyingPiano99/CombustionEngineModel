const std::array<foliage::SpeciesColors,foliage::count>& foliage::speciesColors() {
    static const auto colors=[] {
        const auto& palette=fbx::asset("plants/palette");
        std::array<SpeciesColors,count> result{};
        for(int i=0;i<count;++i) {
            const auto color=[&](const char* tag) {
                const auto& vertices=palette.require(tag);
                if(vertices.size()!=3*count) throw std::runtime_error("palette.fbx: expected one swatch per species");
                const auto c=vertices[3*i].material;
                return Vector3{c.x,c.y,c.z};
            };
            result[i]={color("Summer"),color("Autumn"),color("Bark")};
        }
        return result;
    }();
    return colors;
}

namespace {
constexpr Vector4 endWood{0,0,0,-4.125f};
struct TreeAsset {
    Mesh mesh;
    std::vector<EngineScene::Leaf> leaves;
};
const TreeAsset& treeAsset(int id) {
    static const auto assets=[] {
        std::array<TreeAsset,foliage::assets> result;
        for(int i=0;i<foliage::assets;++i) {
            auto model=fbx::load(fbx::assetPath(foliage::assetName(i)));
            auto& tree=result[i];
            model.require("Wood");
            tree.mesh=std::move(model.parts.at("Wood"));
            // One attachment triangle per blade. Keep the two metre-space
            // vectors independent of tree scale, including on distant cards.
            const auto& anchors=model.require("Leaves");
            tree.leaves.reserve(anchors.size()/3);
            for(size_t j=0;j<anchors.size();j+=3) {
                const auto axis=anchors[j+1].material;
                tree.leaves.push_back({anchors[j].position,{axis.x,axis.y,axis.z},anchors[j+2].material});
            }
        }
        return result;
    }();
    return assets.at(id);
}
} // namespace

std::span<const EngineScene::Leaf> EngineScene::leafLayout(int asset) {
    return treeAsset(asset).leaves;
}
