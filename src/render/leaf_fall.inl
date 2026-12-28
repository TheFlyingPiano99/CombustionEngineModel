namespace {
struct LeafSeason {
    float density,fall;
};
LeafSeason seasonAt(const foliage::Palette& palette,foliage::Species species,float altitude) {
    using namespace foliage;
    const float h=ramp(palette[meadow].w,palette[stride+meadow].w,altitude);
    const auto sample=[&](int i){return std::lerp(palette[i].w,palette[stride+i].w,h);};
    return {sample(species),sample(woodland)};
}
}

// The GPU instance keeps the sampled blade's actual length and half
// width, release height and species + random phase. Drift is CPU-only.
void EngineScene::shed(const Instance& tree,int count,float retained) {
    const auto p=tree.positionAngle,s=tree.sizeTint;
    const int asset=int(s.w);
    const auto layout=leafLayout(asset);
    const auto leaves=layout.first(size_t(std::clamp(retained,0.f,1.f)*layout.size()+.5f));
    const float c=std::cos(p.w),sn=std::sin(p.w);
    for(int i=0;i<count && litter.size()<leafLimit && !leaves.empty();++i) {
        const auto& leaf=leaves[world::mixBits(++leafSeed)%leaves.size()];
        const auto b=leaf.stem;
        const auto w=leaf.acrossTint;
        const float dz=b.z*s.z;
        const Instance copy{{p.x+(c*b.x-sn*b.y)*s.z,p.y+(sn*b.x+c*b.y)*s.z,p.z+dz,0},
                            {Vector3Length(leaf.axis),Vector3Length({w.x,w.y,w.z}),dz/unitsPerMeter,
                             float(foliage::speciesOf(asset))+.01f+.98f*leafRandom()}};
        litter.push_back({copy,{}});
    }
}

void EngineScene::shakeTree(planar_contact::VegetationImpact hit) {
    if(!hit.vegetation || hit.vegetation>trees->size() || hit.joules<20) return;
    const auto& tree=(*trees)[hit.vegetation-1];
    const auto p=tree.positionAngle,s=tree.sizeTint;
    const auto species=foliage::speciesOf(int(s.w));
    const float height=s.z/unitsPerMeter;
    const float strength=std::sqrt(hit.joules/(hit.joules+85.f*height*height));
    size_t slot=0;
    float oldest=-1;
    for(size_t i=0;i<impulses.size();++i) {
        const auto v=impulses[i];
        if(v.x==p.x && v.y==p.y && (v.z || v.w)) {
            if(ages[i]<.38f && strength<=1.2f*std::hypot(v.z,v.w)) return;
            slot=i;
            break;
        }
        const float age=(!v.z && !v.w) ? 4.f : ages[i];
        if(age>oldest) { slot=i; oldest=age; }
    }
    impulses[slot]={p.x,p.y,hit.direction.x*strength,hit.direction.y*strength};
    ages[slot]=0;
    const auto palette=foliage::palette(foliage::climateAt(locationAt({p.x,p.y,p.z})),worldClock().unixSeconds());
    const auto season=seasonAt(palette,species,terrainDatum_m()+p.z/unitsPerMeter);
    const float amount=(foliage::shrub(species)?12.f:28.f)*strength*season.density;
    shed(tree,int(amount*(1+4*season.fall)+leafRandom()),season.density);
}

void EngineScene::advanceLeaves(float dt,Vector3 eye,Vector2 wind) {
    dt=std::clamp(dt,0.f,.25f);
    if(dt<=0) return;
    for(size_t i=0;i<impulses.size();++i) {
        if(!impulses[i].z && !impulses[i].w) continue;
        ages[i]+=dt;
        if(ages[i]>3.f) impulses[i]={};
    }
    constexpr float u=unitsPerMeter;
    const float response=1-std::exp(-2.6f*dt);
    std::erase_if(litter,[&](FallingLeaf& leaf) {
        auto& p=leaf.positionAngle;
        auto& s=leaf.sizeTint;
        const float seed=s.w-std::floor(s.w);
        p.w+=dt;
        const float drift=.33f+.41f*seed;
        leaf.drift=Vector2Lerp(leaf.drift,Vector2Scale(wind,drift),response);
        p.x+=dt*u*leaf.drift.x;
        p.y+=dt*u*leaf.drift.y;
        const float drop=dt*(.73f+.62f*seed);
        p.z-=drop*u;
        s.z-=drop;
        if(p.w>14 || Vector3DistanceSqr(eye,{p.x,p.y,p.z})>14400*u*u) return true;
        // A low cadence terrain check is enough for fluttering particles.
        return (int(p.w*6)!=int((p.w-dt)*6) || s.z<0) &&
            p.z<=terrainHeightAt({p.x,p.y,0})+.045f*u;
    });
    leafSampleTime+=dt;
    if(leafSampleTime<.2f) return;
    const float interval=std::exchange(leafSampleTime,0.f);
    const float speed=Vector2Length(wind);
    if(speed<.15f || litter.size()>=leafLimit || lastRanges.trees_m<=0) return;
    const auto palette=foliage::palette(foliage::climateAt(locationAt(eye)),worldClock().unixSeconds());
    const float gust=speed*speed/(speed*speed+55.f);
    for(int id=0;id<foliage::assets;++id) {
        const auto species=foliage::speciesOf(id);
        for(const auto& tree:batches[solidTree+id]) {
            const auto p=tree.positionAngle;
            if(Vector3DistanceSqr(eye,{p.x,p.y,p.z})>55*55*u*u) continue;
            const auto season=seasonAt(palette,species,terrainDatum_m()+p.z/u);
            const float rate=foliage::deciduous(species)?.48f:.10f;
            const float events=interval*rate*gust*season.density*(1+15*season.fall);
            if(const int n=int(events+leafRandom());n>0) shed(tree,n,season.density);
            if(litter.size()>=leafLimit) return;
        }
    }
}
