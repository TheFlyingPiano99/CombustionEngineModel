namespace {
void fishingGear(Mesh& mesh, const workshop::FishingGame& game, const workshop::FishingBoat& boat) {
    using Fish = workshop::FishingGame::State;
    constexpr Vector4 jade{.065f,.29f,.30f,-.35f}, ivory{.89f,.78f,.56f,0},
        red{.73f,.13f,.065f,0}, teak{.34f,.17f,.083f,0};
    const auto mode=game.state;
    const bool cast=mode==Fish::waiting || mode==Fish::bite || mode==Fish::fighting;
    const float bend=mode==Fish::fighting ? game.tension : mode==Fish::bite ? .6f : 0;
    Vector3 tip=meters(-.62f,-.64f,.21f);
    for(int i=1;i<=12;++i) {
        const float t=i/12.f;
        const auto next=meters(-.62f+.37f*t,-.64f-(cast?1.95f:.32f)*t,.21f+(cast?1.55f:2.f)*t-bend*t*t);
        tube(mesh,tip,next,(.021f-.014f*t)*unitsPerMeter,(.020f-.014f*t)*unitsPerMeter,i<4?teak:dark);
        tip=next;
    }
    sphere(mesh,meters(-.55f,cast?-.97f:-.71f,.52f),.068f*unitsPerMeter,brass,10,6);
    if(cast) {
        // The float rides the water, not the boat's rolling coordinate frame.
        const auto rotation=boat.rotation();
        auto offset=Vector3Transform({-.24f,-2.62f-2.6f*game.line,0},rotation);
        offset.z=boat.water.surface(boat.x+offset.x,boat.y+offset.y,boat.time).height
                 -boat.originHeight()+(mode==Fish::bite?-.04f:.055f);
        const auto bob=Vector3Scale(Vector3Transform(offset,MatrixTranspose(rotation)),unitsPerMeter);
        tube(mesh,tip,bob,.003f*unitsPerMeter,.003f*unitsPerMeter,ivory);
        sphere(mesh,bob,.067f*unitsPerMeter,red,12,8);
        tube(mesh,bob,Vector3Add(bob,meters(0,0,.13f)),.018f*unitsPerMeter,.012f*unitsPerMeter,ivory);
    } else if(mode==Fish::landed) {
        const auto head=Vector3Add(tip,meters(0,0,-.35f));
        tube(mesh,tip,head,.004f*unitsPerMeter,.004f*unitsPerMeter,ivory);
        const float size=.36f+.09f*game.weight;
        const auto belly=Vector3Add(head,meters(0,0,-size*.4f)),tail=Vector3Add(head,meters(0,0,-size));
        tube(mesh,head,belly,.02f*unitsPerMeter,.09f*unitsPerMeter,jade);
        tube(mesh,belly,tail,.09f*unitsPerMeter,.025f*unitsPerMeter,steel);
        tube(mesh,tail,Vector3Add(tail,meters(0,0,-.10f)),.018f*unitsPerMeter,.084f*unitsPerMeter,red,true,4);
        for(float s:{-1.f,1.f})sphere(mesh,Vector3Add(head,meters(.051f*s,0,-.085f)),.013f*unitsPerMeter,dark,8,6);
    }
}
}
