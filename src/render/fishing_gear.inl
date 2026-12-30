namespace {
void fishingGear(Mesh& mesh, const workshop::FishingGame& game, const workshop::FishingBoat& boat) {
    using Fish = workshop::FishingGame::State;
    static const auto& model=fbx::asset("launch");
    const auto mode=game.state;
    const auto rod=game.rod();
    Vector3 tip=Vector3Scale(rod.point(0),unitsPerMeter);
    for(int i=1;i<=12;++i) {
        const float t=i/12.f;
        const auto next=Vector3Scale(rod.point(t),unitsPerMeter);
        stretch(mesh,model.require("Rod"+std::to_string(i)),tip,next);
        tip=next;
    }
    model.append(mesh,"Reel",Vector3Scale(rod.reel(),unitsPerMeter));
    if(rod.cast) {
        // The float rides the water, not the boat's rolling coordinate frame.
        const auto rotation=boat.rotation();
        auto offset=Vector3Transform({-.24f,-2.62f-2.6f*game.line,0},rotation);
        offset.z=boat.water.surface(boat.x+offset.x,boat.y+offset.y).height
                 -boat.originHeight()+(mode==Fish::bite?-.04f:.055f);
        const auto bob=Vector3Scale(Vector3Transform(offset,MatrixTranspose(rotation)),unitsPerMeter);
        stretch(mesh,model.require("Line"),tip,bob);
        model.append(mesh,"Float",bob);
    } else if(mode==Fish::landed) {
        const auto head=Vector3Add(tip,meters(0,0,-.35f));
        stretch(mesh,model.require("Leader"),tip,head);
        const float size=.36f+.09f*game.weight;
        const auto belly=Vector3Add(head,meters(0,0,-size*.4f)),tail=Vector3Add(head,meters(0,0,-size));
        stretch(mesh,model.require("FishHead"),head,belly);
        stretch(mesh,model.require("FishBody"),belly,tail);
        model.append(mesh,"Tail",tail);
        model.append(mesh,"Eyes",head);
    }
}
}
