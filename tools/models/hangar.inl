void twoSidedQuad(Mesh& mesh, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector4 material) {
    if (Vector3LengthSqr(Vector3CrossProduct(Vector3Subtract(c, a), Vector3Subtract(d, b))) < 1e-14f) {
        return;
    }
    quad(mesh, a, b, c, d, material);
    quad(mesh, a, d, c, b, material);
}
void hangarParts(Parts& parts) {
    Mesh mesh;
    auto save=[&](std::string name) { parts[name].swap(mesh); };
    auto h=hangar::hall({},2.1f);
    h.floor_m=0;
    const auto stand=test_stand::layout(EngineSceneModel::v8);
    const float F = h.floor_m;
    const float hw = h.halfWidth_m;
    const Vector4 timber{0.36f, 0.25f, 0.16f, 0};
    const Vector4 darkTimber{0.26f, 0.18f, 0.12f, 0};
    const Vector4 ironwork{0.22f, 0.23f, 0.24f, 0};
    const Vector4 bright{0.60f, 0.63f, 0.66f, 0};

    // The floor: planks along the hall in three weathered tones, worn darker down the middle.
    const std::array<Vector3, 3> woods{Vector3{0.50f, 0.38f, 0.26f}, Vector3{0.45f, 0.33f, 0.22f},
                                       Vector3{0.54f, 0.42f, 0.29f}};
    const auto boardColor=[&](unsigned seed,float y) {
        const auto tone=woods[std::size_t(hash01(seed)*2.99f)];
        return paint(Vector3Scale(tone,1-.18f*std::exp(-y*y/16)));
    };
    const int planks = int(2 * hw / 0.3f);
    for (int i = 0; i < planks; ++i) {
        const float y0 = -hw + 2 * hw * float(i) / float(planks), y1 = -hw + 2 * hw * float(i + 1) / float(planks);
        float x = h.aft_m;
        int run = 0;
        while (x < h.fore_m - 1e-3f) {
            const float length = std::min(3.0f + 2.5f * hash01(std::uint32_t(i * 131 + run)), h.fore_m - x);
            // Encode the cross-board coordinate in the opaque material tag.
            // Drawing caulking as separate slivers flickers at grazing angles.
            const auto start = mesh.size();
            ground(mesh,x,y0,x+length,y1,F,boardColor(i*977+run*13,.5f*(y0+y1)));
            for (auto k=start; k<mesh.size(); ++k)
                mesh[k].material.w = mesh[k].position.y < .5f*(y0+y1)*unitsPerMeter ? -2.f : -3.f;
            x += length;
            ++run;
        }
    }
    save("Floor");
    const float middle=.5f*(h.aft_m+h.fore_m),half=.5f*(h.fore_m-h.aft_m);
    block(mesh,{middle,0,-.84f},{half,hw,.5f},{.34f,.30f,.26f,0});
    for(auto& v:mesh) if(v.position.z < -unitsPerMeter) v.part=1;
    save("Foundation");
    block(mesh,{middle,0,F-.24f},{half+.045f,hw+.045f,.10f},{.48f,.44f,.385f,0});
    block(mesh,{middle,0,F-.08f},{half,hw,.06f},darkTimber);
    save("Sill");
    block(parts["Cap"],{},{.15f,h.rampHalfWidth_m-.15f,.155f},darkTimber);
    tube(parts["Pile"],{},{0,0,1},hangar::Footings::radius*unitsPerMeter,.145f*unitsPerMeter,timber,true,12);
    tube(parts["Band"],meters(0,0,-.32f),meters(0,0,-.25f),.164f*unitsPerMeter,.164f*unitsPerMeter,ironwork,true,12);
    for(float y:hangar::Footings::rows) if(y)
        beam(parts[y<0 ? "BraceLeft" : "BraceRight"],{0,y,-1.08f},{0,.7f*y,-.10f},.08f,.095f,darkTimber);
    box(parts["Rail"],{.5f,0,0},{.5f,.05f*unitsPerMeter,.05f*unitsPerMeter},ironwork);
    h.slipway.grade=0;
    const float width=h.rampHalfWidth_m;
    for(bool front:{false,true}) {
        const float begin=front ? h.fore_m : h.aft_m-h.entryRun_m;
        const float end=front ? h.fore_m+h.slipRun_m : h.aft_m;
        for(float x=begin;x<end;x+=.5f) {
            const float a=*h.rampHeight_m(x,0),b=*h.rampHeight_m(x+.5f,0);
            // The same timber palette, traffic wear and caulk as the floor.
            // These planks run across the ramp, so the joint coordinate is X.
            const auto seed=std::uint32_t(2*(x-begin))*977+(front ? 13 : 26);
            const auto first=mesh.size();
            for(float y:{-width,0.f})
                face(mesh,meters(x,y,a),meters(x+.5f,y,b),meters(x+.5f,y+width,b),meters(x,y+width,a),
                     {0,0,1},boardColor(seed,0));
            for(auto k=first;k<mesh.size();++k) {
                auto& v=mesh[k];
                v.material=boardColor(seed,v.position.y/unitsPerMeter);
                v.material.w=v.position.x<(x+.25f)*unitsPerMeter ? -2.f : -3.f;
            }
            for(float y:{-width,width})
                face(mesh,meters(x,y,a),meters(x+.5f,y,b),meters(x+.5f,y,b-.18f),meters(x,y,a-.18f),
                     {0,y,0},darkTimber);
            face(mesh,meters(x,width,a-.18f),meters(x+.5f,width,b-.18f),
                 meters(x+.5f,-width,b-.18f),meters(x,-width,a-.18f),{0,0,-1},darkTimber);
        }
    }
    save("Ramps");

    // The frame: posts and knee braces along the walls, a bowstring truss on every bay line, purlins between.
    const int bays = std::max(1, int(std::round((h.fore_m - h.aft_m) / h.bay_m)));
    constexpr int segments = 16;
    for (int k = 0; k <= bays; ++k) {
        const float x = h.aft_m + (h.fore_m - h.aft_m) * float(k) / float(bays);
        for (const float side : {-1.0f, 1.0f}) {
            const float y = side * (hw - 0.16f);
            beam(mesh, {x, y, F}, {x, y, F + h.eaves_m}, 0.14f, 0.14f, timber);
            beam(mesh, {x, y, F + h.eaves_m - 1.7f}, {x, side * (hw - 1.7f), F + h.eaves_m - 0.12f}, 0.07f, 0.06f,
                 darkTimber);
        }
        beam(mesh, {x, -hw, F + h.eaves_m}, {x, hw, F + h.eaves_m}, 0.11f, 0.14f, timber);
        std::array<std::array<float, 2>, segments + 1> chord{};
        for (int j = 0; j <= segments; ++j) {
            const float y = -hw + 2 * hw * float(j) / segments;
            chord[std::size_t(j)] = {y, F + h.roofHeight_m(y) - 0.18f};
        }
        for (int j = 0; j < segments; ++j) {
            const auto& c0 = chord[std::size_t(j)];
            const auto& c1 = chord[std::size_t(j) + 1];
            beam(mesh, {x, c0[0], c0[1]}, {x, c1[0], c1[1]}, 0.11f, 0.13f, timber);
            // Verticals at every second joint, diagonals between them sloping down towards the middle.
            if (j > 0 && j % 2 == 0 && c0[1] - (F + h.eaves_m) > 0.3f) {
                beam(mesh, {x, c0[0], F + h.eaves_m}, {x, c0[0], c0[1]}, 0.06f, 0.07f, darkTimber);
            }
            if (j % 2 == 1) {
                const auto& low = chord[std::size_t(j < segments / 2 ? j + 1 : j - 1)];
                if (c0[1] - (F + h.eaves_m) > 0.3f) {
                    beam(mesh, {x, c0[0], c0[1]}, {x, low[0], F + h.eaves_m}, 0.05f, 0.06f, darkTimber);
                }
            }
        }
    }
    for (int j = 1; j < 2 * segments; j += 3) {
        const float y = -hw + 2 * hw * float(j) / float(2 * segments);
        const float z = F + h.roofHeight_m(y) - 0.03f;
        beam(mesh, {h.aft_m - 0.3f, y, z}, {h.fore_m + 0.3f, y, z}, 0.07f, 0.09f, darkTimber);
    }
    // Girts along the walls behind each row of plates.
    for (const float side : {-1.0f, 1.0f}) {
        for (int row = 1; row <= 3; ++row) {
            const float z = F + h.eaves_m * float(row) / 3 - 0.1f;
            beam(mesh, {h.aft_m, side * (hw + 0.1f), z}, {h.fore_m, side * (hw + 0.1f), z}, 0.05f, 0.08f, darkTimber);
        }
    }
    save("Frame");
    // The roof: sheets of corrugated iron over every bay, with skylights of wired glass in alternate bays.
    constexpr int sheets = 28;
    for (int b = 0; b < bays; ++b) {
        const float x0 = h.aft_m + (h.fore_m - h.aft_m) * float(b) / float(bays) - (b == 0 ? 0.4f : 0.0f);
        const float x1 = h.aft_m + (h.fore_m - h.aft_m) * float(b + 1) / float(bays) + (b + 1 == bays ? 0.4f : 0.0f);
        for (int m = 0; m < sheets; ++m) {
            const float y0 = -hw - 0.3f + (2 * hw + 0.6f) * float(m) / sheets;
            const float y1 = -hw - 0.3f + (2 * hw + 0.6f) * float(m + 1) / sheets;
            const float z0 = F + h.roofHeight_m(y0) + 0.09f, z1 = F + h.roofHeight_m(y1) + 0.09f;
            const bool skylight = b % 2 == 1 && (m == 7 || m == 8 || m == 19 || m == 20);
            const float tone = hash01(std::uint32_t(b * 97 + m));
            const Vector4 material = skylight ? Vector4{0.86f, 0.91f, 0.95f, 0.85f}
                                              : paint(Vector3Lerp({0.36f, 0.35f, 0.33f}, {0.44f, 0.31f, 0.22f}, tone * tone));
            twoSidedQuad(mesh, meters(x0, y0, z0), meters(x1, y0, z0), meters(x1, y1, z1), meters(x0, y1, z1), material);
        }
    }
    // The gables' boarding above the plates, up under the arch.
    const int gableColumns = int(std::round(2 * hw / 2.5f));
    const float gableWidth = 2 * hw / float(gableColumns);
    for (const float end : {h.aft_m, h.fore_m}) {
        for (int column = 0; column < gableColumns; ++column) {
            const float y0 = -hw + float(column) * gableWidth, y1 = y0 + gableWidth;
            float top = std::min(h.roofHeight_m(y0), h.roofHeight_m(y1));
            if (top - h.eaves_m < 0.3f) {
                top = h.eaves_m;
            }
            if (h.roofHeight_m(y0) - top > 0.01f || h.roofHeight_m(y1) - top > 0.01f) {
                twoSidedQuad(mesh, meters(end, y0, F + top - 0.02f), meters(end, y1, F + top - 0.02f),
                             meters(end, y1, F + h.roofHeight_m(y1) + 0.1f), meters(end, y0, F + h.roofHeight_m(y0) + 0.1f),
                             darkTimber);
            }
        }
    }
    save("Roof");
    // The doors, slid back outside the walls on their overhead tracks.
    for (const float end : {-1.0f, 1.0f}) {
        const float x = (end > 0 ? h.fore_m : h.aft_m) + end * 0.5f;
        beam(mesh, {x, -hw - 8, F + h.eaves_m + 0.25f}, {x, hw + 8, F + h.eaves_m + 0.25f}, 0.08f, 0.1f, ironwork);
        for (const float side : {-1.0f, 1.0f}) {
            beam(mesh, {x, side * (hw + 8), F}, {x, side * (hw + 8), F + h.eaves_m + 0.35f}, 0.12f, 0.12f, timber);
            for (int leaf = 0; leaf < 2; ++leaf) {
                const auto [p,r]=h.doorLeaf(end,side,leaf);
                block(mesh, p, r,
                      leaf ? Vector4{0.40f, 0.42f, 0.40f, 0} : Vector4{0.38f, 0.29f, 0.20f, 0});
            }
        }
    }
    save("Doors");
    const std::array<float,3> anchor{0,0,h.eaves_m-.45f};
    const float runwayZ = F + h.eaves_m - 0.27f;
    beam(mesh, {h.aft_m, anchor[1], runwayZ}, {h.fore_m, anchor[1], runwayZ}, 0.012f, 0.13f, ironwork);
    beam(mesh, {h.aft_m, anchor[1], runwayZ + 0.12f}, {h.fore_m, anchor[1], runwayZ + 0.12f}, 0.09f, 0.012f, ironwork);
    beam(mesh, {h.aft_m, anchor[1], runwayZ - 0.12f}, {h.fore_m, anchor[1], runwayZ - 0.12f}, 0.09f, 0.012f, ironwork);
    save("Runway");
    rod(mesh, {anchor[0], anchor[1], runwayZ - 0.13f}, {anchor[0], anchor[1], anchor[2] + 0.05f}, 0.012f, ironwork);
    save("Hook");
    const auto cart = workshop::cartSpot(stand);
    // The ground power cart: an olive converter cabinet on four wheels, with its tow bar, dial and socket.
    const Vector4 olive{0.30f, 0.34f, 0.22f, 0};
    castBox(mesh, meters(cart[0],cart[1],F+.55f), meters(.6f,.35f,.3f), olive);
    block(mesh, {cart[0],cart[1],F+.26f}, {.61f,.355f,.035f}, ironwork);
    block(mesh, {cart[0], cart[1], F + 0.87f}, {0.62f, 0.37f, 0.02f}, darkTimber);
    // Cart-top isolation transformer, four stud diodes and finned regulator.
    const float cx = cart[0], cy = cart[1], deck = F + .89f;
    const Vector4 steel{.24f,.27f,.29f,0}, copper{.68f,.29f,.08f,0};
    // Louvered access covers, quarter-turn catches and recessed wheel hubs.
    for (float side : {-1.f,1.f}) {
        const float y = cy + side*.356f;
        block(mesh, {cx-.24f,y,F+.56f}, {.30f,.009f,.216f}, dark);
        block(mesh, {cx-.24f,y+side*.006f,F+.56f}, {.29f,.009f,.206f}, olive);
        for (int i = 0; i < 7; ++i) {
            const float z = F+.42f+i*.045f;
            block(mesh,{cx-.27f,y+side*.017f,z},{.19f,.005f,.011f},dark);
            block(mesh,{cx-.27f,y+side*.023f,z+.009f},{.192f,.009f,.006f},ironwork);
        }
        for (float z : {.39f,.73f})
            rod(mesh,{cx+.01f,y,F+z},{cx+.01f,y+side*.023f,F+z},.016f,brass);
        for (float x : {cx-.42f,cx+.42f}) {
            rod(mesh,{x,cy+side*.43f,F+.2f},{x,cy+side*.45f,F+.2f},.12f,steel);
            rod(mesh,{x,cy+side*.45f,F+.2f},{x,cy+side*.465f,F+.2f},.048f,brass);
        }
    }
    block(mesh, {cx-.37f,cy,deck+.16f}, {.18f,.09f,.16f}, steel);
    for (float x : {cx-.46f,cx-.28f}) {
        for (int i=0; i<10; ++i) {
            block(mesh, {x,cy,deck+.062f+i*.022f}, {.078f,.115f,.009f}, copper);
        }
    }
    block(mesh, {cx,cy,deck+.04f}, {.13f,.13f,.04f}, steel);
    for (float x : {cx-.065f,cx+.065f}) {
        for (float y : {cy-.065f,cy+.065f})
            rod(mesh, {x,y,deck+.08f}, {x,y,deck+.15f}, .036f, copper);
    }
    block(mesh, {cx+.37f,cy,deck+.09f}, {.16f,.12f,.09f}, olive);
    for (int i=0; i<10; ++i)
        block(mesh, {cx+.235f+.03f*i,cy,deck+.21f}, {.007f,.12f,.04f}, steel);
    save("PowerCart");
    block(mesh, {cx,-hw+.06f,F+.95f}, {.12f,.06f,.16f}, steel);
    save("Mains");
    for (const float wx : {-0.42f, 0.42f}) {
        for (const float wy : {-0.4f, 0.4f}) {
            rod(mesh, {cart[0] + wx, cart[1] + wy - 0.04f, F + 0.2f}, {cart[0] + wx, cart[1] + wy + 0.04f, F + 0.2f},
                0.2f, {0.08f, 0.08f, 0.08f, 0});
        }
    }
    rod(mesh, {cart[0] - 0.6f, cart[1], F + 0.5f}, {cart[0] - 1.3f, cart[1], F + 0.3f}, 0.02f, ironwork);
    rod(mesh, {cart[0] + 0.2f, cart[1] + 0.35f, F + 0.65f}, {cart[0] + 0.2f, cart[1] + 0.37f, F + 0.65f}, 0.07f,
        {0.92f, 0.90f, 0.82f, 0.3f});
    rod(mesh, {cart[0], cart[1] + 0.34f, F + 0.55f}, {cart[0], cart[1] + 0.39f, F + 0.55f}, 0.035f, {0.1f, 0.1f, 0.1f, 0});

    save("CartFittings");
    // The flush panel surface is also the hit plane. Keep all trim outside it.
    const auto bezel = [&](const workshop::Surface& panel, Vector4 trim) {
        const auto place = [&](float x,float z,float depth) {
            return Vector3Add(panel.center,Vector3Transform({x,depth,z},panel.rotation));
        };
        const float w = panel.width/2, h = panel.height/2, u = unitsPerMeter;
        for (float side : {-1.f,1.f}) {
            box(mesh,place(0,side*(h+.012f*u),0),{w+.022f*u,.005f*u,.009f*u},trim,panel.rotation);
            box(mesh,place(side*(w+.012f*u),0,0),{.009f*u,.005f*u,h},trim,panel.rotation);
            for (float z : {-h,h}) {
                const float x = side*(w+.04f*u);
                tube(mesh,place(x,z,0),place(x,z,-.006f*u),.010f*u,.008f*u,brass,true,8);
            }
        }
    };
    // The console and the tilting drawing board carry the Vulkan panel surfaces.
    for (const auto station : {workshop::Station::console, workshop::Station::desk}) {
        const auto panel = workshop::surface(station, stand, F);
        const bool drawing = station == workshop::Station::desk;
        const float x = panel.center.x / unitsPerMeter, y = panel.center.y / unitsPerMeter;
        const float halfWidth = panel.width / (2 * unitsPerMeter);
        bezel(panel, drawing ? darkTimber : brass);
        castBox(mesh, panel.boardCenter(), {panel.width * 0.5f + workshop::boardSide, panel.boardHalfDepth,
                                       panel.height * 0.5f + workshop::boardEnd},
            drawing ? timber : ironwork, panel.rotation);
        castBox(mesh, panel.tableCenter(), {panel.width * 0.5f + workshop::tableOverhang,
                                       workshop::tableHalfDepth, workshop::tableHalfThickness},
            drawing ? timber : ironwork);
        for (const float lx : {-halfWidth + 0.06f, halfWidth - 0.06f}) {
            for (const float ly : {-0.2f, 0.48f}) {
                block(mesh, {x + lx, y + ly, F + 0.36f}, {0.047f, 0.047f, 0.36f}, drawing ? darkTimber : ironwork);
            }
            block(mesh, {x + lx, y + 0.37f, F + 0.94f}, {0.055f, 0.08f, 0.2f}, drawing ? darkTimber : ironwork);
        }
        block(mesh,{x,y+.47f,F+.20f},{halfWidth-.06f,.024f,.04f},darkTimber);
        // Splayed legs and stretchers on a round workshop stool.
        const float seatY = y-.86f;
        tube(mesh,meters(x,seatY,F+.47f),meters(x,seatY,F+.52f),.2f*unitsPerMeter,.19f*unitsPerMeter,timber,true,24);
        for (float dx : {-1.f,1.f}) {
            for (float dy : {-1.f,1.f})
                rod(mesh,{x+dx*.155f,seatY+dy*.155f,F},{x+dx*.1f,seatY+dy*.1f,F+.47f},.022f,darkTimber);
            rod(mesh,{x-.135f,seatY+dx*.135f,F+.17f},{x+.135f,seatY+dx*.135f,F+.17f},.012f,ironwork);
            rod(mesh,{x+dx*.135f,seatY-.135f,F+.16f},{x+dx*.135f,seatY+.135f,F+.16f},.012f,ironwork);
        }
        save(drawing ? "Desk" : "Console");
    }

    {
        const auto radio = workshop::surface(workshop::Station::radio, stand, F);
        const Vector4 cabinet{0.28f, 0.15f, 0.09f, 0};
        bezel(radio, brass);
        castBox(mesh, radio.boardCenter(), {radio.width / 2 + workshop::boardSide, radio.boardHalfDepth,
                                       radio.height / 2 + workshop::boardEnd}, cabinet);
        castBox(mesh, radio.tableCenter(), {radio.width / 2 + workshop::tableOverhang, workshop::tableHalfDepth,
                                       workshop::tableHalfThickness}, timber);
        const float x = radio.tableCenter().x / unitsPerMeter, y = radio.tableCenter().y / unitsPerMeter;
        for (const float lx : {-0.50f, 0.50f}) {
            for (const float ly : {-0.34f, 0.34f}) {
                block(mesh, {x + lx, y + ly, F + 0.35f}, {0.048f, 0.048f, 0.35f}, darkTimber);
            }
        }
        const auto back = radio.boardCenter();
        for (float side : {-1.f,1.f}) {
            const float edge = x+side*(radio.width/2+workshop::boardSide)/unitsPerMeter;
            for (int i=0; i<8; ++i)
                block(mesh,{edge,back.y/unitsPerMeter,F+.96f+.047f*i},{.003f,.085f,.009f},dark);
            block(mesh,{x+side*.14f,back.y/unitsPerMeter,F+1.50f},{.018f,.026f,.035f},brass);
        }
        rod(mesh,{x-.15f,back.y/unitsPerMeter,F+1.535f},{x+.15f,back.y/unitsPerMeter,F+1.535f},.022f,darkTimber);
        tube(mesh, Vector3Add(back, {0.40f * unitsPerMeter, 0, radio.height / 2}),
             Vector3Add(back, {0.55f * unitsPerMeter, 0, radio.height / 2 + 0.52f * unitsPerMeter}),
             0.008f * unitsPerMeter, 0.004f * unitsPerMeter, bright);
        save("Radio");
    }
    // Forged jaws and a narrower shank, usable both on the pegboard and on the floor.
    const auto spanner = [&](Vector3 centre, Vector3 along, Vector3 across, float length) {
        const auto at = [&](float u, float v) {
            return Vector3Scale(Vector3Add(centre,Vector3Add(Vector3Scale(along,length*u),
                                                           Vector3Scale(across,length*v))),unitsPerMeter);
        };
        const float r = length*.032f*unitsPerMeter;
        tube(mesh,at(-.38f,0),at(.38f,0),r,r,bright,true,6);
        for (float end : {-1.f,1.f}) for (float side : {-1.f,1.f}) {
            tube(mesh,at(end*.34f,0),at(end*.41f,side*.075f),r*1.35f,r,bright,true,6);
            tube(mesh,at(end*.41f,side*.075f),at(end*.5f,side*.075f),r,r*.75f,bright,true,6);
        }
    };
    // The workbench against the left wall, its vice, and spanners hung on a board behind it.
    const float benchX = -8, benchY = -(hw - 0.7f);
    block(mesh, {benchX, benchY, F + 0.9f}, {1.3f, 0.42f, 0.04f}, timber);
    block(mesh, {benchX, benchY, F + 0.25f}, {1.2f, 0.38f, 0.02f}, darkTimber);
    for (const float lx : {-1.2f, 1.2f}) {
        for (const float ly : {-0.35f, 0.35f}) {
            block(mesh, {benchX + lx, benchY + ly, F + 0.43f}, {0.05f, 0.05f, 0.43f}, darkTimber);
        }
    }
    castBox(mesh,meters(benchX+.9f,benchY+.25f,F+1.f),meters(.12f,.08f,.07f),{.18f,.255f,.24f,0});
    for (float dy : {.19f,.32f}) {
        block(mesh,{benchX+.9f,benchY+dy,F+1.10f},{.09f,.024f,.055f},ironwork);
        block(mesh,{benchX+.9f,benchY+dy,F+1.16f},{.10f,.027f,.009f},bright);
    }
    rod(mesh,{benchX+.9f,benchY+.50f,F+.97f},{benchX+.9f,benchY+.50f,F+1.14f},.009f,bright);
    rod(mesh, {benchX + 0.9f, benchY + 0.33f, F + 1.05f}, {benchX + 0.9f, benchY + 0.52f, F + 1.05f}, 0.012f, ironwork);
    block(mesh, {benchX, -(hw - 0.22f), F + 1.55f}, {1.25f, 0.02f, 0.5f}, {0.55f, 0.48f, 0.36f, 0});
    for (int i = 0; i < 8; ++i) {
        const float length = 0.16f + 0.035f * float(i);
        const float x = benchX-1.f+.27f*i;
        rod(mesh,{x,-hw+.22f,F+1.75f},{x,-hw+.31f,F+1.75f},.008f,ironwork);
        spanner({x,-hw+.275f,F+1.75f-.44f*length},{0,0,1},{1,0,0},length);
    }
    block(mesh, {benchX - 0.5f, benchY - 0.1f, F + 0.97f}, {0.18f, 0.03f, 0.03f}, {0.55f, 0.32f, 0.16f, 0}, 0.4f);
    block(mesh, {benchX - 0.3f, benchY + 0.05f, F + 0.95f}, {0.12f, 0.015f, 0.008f}, bright, -0.3f);

    save("Workbench");
    // A red toolbox beside the deck, its lid open, and spanners dropped by it.
    const float boxX = stand.deckX_m[0] + 0.6f, boxY = -(stand.deckHalfWidth_m + 0.55f);
    const float boxFloor=F;
    const Vector4 red{0.62f, 0.10f, 0.07f, 0};
    block(mesh,{boxX,boxY,boxFloor+.045f},{.28f,.13f,.045f},red);
    for (float side : {-1.f,1.f}) {
        block(mesh,{boxX+side*.27f,boxY,boxFloor+.17f},{.01f,.13f,.09f},red);
        block(mesh,{boxX,boxY+side*.12f,boxFloor+.17f},{.26f,.01f,.09f},red);
        block(mesh,{boxX+side*.17f,boxY-.134f,boxFloor+.22f},{.024f,.007f,.033f},brass);
        block(mesh,{boxX,boxY+side*.045f,boxFloor+.15f},{.255f,.005f,.06f},ironwork);
        rod(mesh,{boxX-.21f,boxY+side*.075f,boxFloor+.15f},{boxX+.15f,boxY+side*.075f,boxFloor+.15f},.019f,bright);
        rod(mesh,{boxX+side*.12f,boxY,boxFloor+.09f},{boxX+side*.12f,boxY,boxFloor+.29f},.009f,ironwork);
    }
    box(mesh,meters(boxX,boxY+.163f,boxFloor+.374f),meters(.28f,.008f,.12f),red,MatrixRotateX(-.35f));
    rod(mesh,{boxX-.12f,boxY,boxFloor+.29f},{boxX+.12f,boxY,boxFloor+.29f},.014f,darkTimber);
    for (int i = 0; i < 3; ++i) {
        const float a = .7f*i-.5f;
        spanner({boxX+.5f+.15f*i,boxY-.25f+.1f*i,boxFloor+.014f},
                {std::cos(a),std::sin(a),0},{-std::sin(a),std::cos(a),0},.22f+.06f*i);
    }
    save("Toolbox");
    // Oil drums: three standing, one on its side.
    const std::array<Vector4, 4> drums{Vector4{0.55f, 0.12f, 0.08f, 0}, Vector4{0.18f, 0.30f, 0.20f, 0},
                                       Vector4{0.25f, 0.33f, 0.48f, 0}, Vector4{0.55f, 0.45f, 0.15f, 0}};
    const float drumX = -14, drumY = hw - 1.2f;
    for (int i = 0; i < 3; ++i) {
        const float x = drumX + 0.62f * float(i), y = drumY + (i == 1 ? -0.45f : 0.0f);
        tube(mesh,meters(x,y,F),meters(x,y,F+.88f),.29f*unitsPerMeter,.29f*unitsPerMeter,drums[i],true,24);
        for (float z : {.01f,.86f})
            rod(mesh,{x,y,F+z},{x,y,F+z+.02f},.295f,ironwork);
        rod(mesh,{x+.18f,y,F+.88f},{x+.18f,y,F+.91f},.038f,brass);
        block(mesh,{x,y-.287f,F+.45f},{.085f,.007f,.063f},{.84f,.72f,.48f,0});
        block(mesh,{x,y-.296f,F+.475f},{.06f,.003f,.009f},red);
        rod(mesh, {x, y, F + 0.3f}, {x, y, F + 0.33f}, 0.3f, drums[std::size_t(i)]);
        rod(mesh, {x, y, F + 0.58f}, {x, y, F + 0.61f}, 0.3f, drums[std::size_t(i)]);
    }
    rod(mesh, {drumX - 1.5f, drumY - 1.3f, F + 0.29f}, {drumX - 0.62f, drumY - 1.6f, F + 0.29f}, 0.29f, drums[3]);
    save("OilDrums");
    // Crates stacked at the back of the hall.
    const Vector4 crate{0.55f, 0.43f, 0.28f, 0};
    const auto packingCase = [&](Vector3 c, Vector3 h, float yaw) {
        const auto rotation = MatrixRotateZ(yaw);
        const auto at = [&](float x,float y,float z) {
            const auto v = Vector3Add(c,Vector3Transform({x,y,z},rotation));
            return std::array<float,3>{v.x,v.y,v.z};
        };
        block(mesh,at(0,0,0),{h.x,h.y,h.z},crate,yaw);
        for (float side : {-1.f,1.f}) {
            const float y = side*(h.y+.018f), x = side*(h.x+.018f);
            for (float z : {h.z-.04f,.04f-h.z}) {
                block(mesh,at(0,y,z),{h.x,.018f,.04f},darkTimber,yaw);
                block(mesh,at(x,0,z),{.018f,h.y,.04f},darkTimber,yaw);
            }
            beam(mesh,at(-h.x,y,.08f-h.z),at(h.x,y,h.z-.08f),.019f,.04f,timber);
            beam(mesh,at(x,-h.y,.08f-h.z),at(x,h.y,h.z-.08f),.019f,.04f,timber);
            for (int j = 1; j < 6; ++j) {
                block(mesh,at(h.x*(j/3.f-1),side*h.y,0),{.004f,.003f,h.z-.08f},timber,yaw);
                block(mesh,at(side*h.x,h.y*(j/3.f-1),0),{.003f,.004f,h.z-.08f},timber,yaw);
            }
        }
    };
    packingCase({-19,-hw+1.4f,F+.5f},{.6f,.6f,.5f},0);
    packingCase({-17.7f,-hw+1.2f,F+.4f},{.5f,.45f,.4f},.2f);
    packingCase({-18.9f,-hw+1.4f,F+1.3f},{.45f,.4f,.3f},-.15f);
    save("Crates");
    // A ladder leaning on the right wall.
    for (const float dx : {-0.24f, 0.24f}) {
        rod(mesh, {4 + dx, hw - 1.5f, F}, {4 + dx, hw - 0.3f, F + 4.6f}, 0.03f, timber);
    }
    for (int i = 1; i < 15; ++i) {
        const float t = float(i) / 15;
        rod(mesh, {3.76f, hw - 1.5f + 1.2f * t, F + 4.6f * t}, {4.24f, hw - 1.5f + 1.2f * t, F + 4.6f * t}, 0.018f, timber);
    }
    save("Ladder");
    // A spare wooden propeller standing against the wall, one blade up.
    const float propX = -4, propY = hw - 0.35f;
    const auto hub = meters(propX,propY,F+1.5f);
    for (float angle : {0.f,tau/2}) {
        blade(mesh,hub,MatrixMultiply(MatrixRotateX(angle),MatrixRotateZ(tau/4)),1.49f*unitsPerMeter,
              .72f,0,{.58f,.36f,.17f,0},brass,1.f,BladeType::wooden,propellerHub(2, BladeType::wooden, 1, BladeMaterial::wood, false));
    }
    rod(mesh,{propX,propY-.09f,F+1.5f},{propX,propY+.09f,F+1.5f},.17f,darkTimber);
    rod(mesh,{propX,propY-.10f,F+1.5f},{propX,propY-.09f,F+1.5f},.11f,brass);
    for (int i=0; i<6; ++i) {
        const float x = propX+.078f*std::cos(i*tau/6), z = F+1.5f+.078f*std::sin(i*tau/6);
        rod(mesh,{x,propY-.11f,z},{x,propY-.10f,z},.014f,ironwork);
    }
    save("Propeller");
}
void lampParts(Parts& parts) {
    Mesh mesh;
    const auto u=unitsPerMeter;
    const Vector3 bulb{},axis{0,0,-1},top{0,0,.13f*u},rim{0,0,-.05f*u};
    constexpr float light=1;
    tube(mesh, Vector3Subtract(top, Vector3Scale(axis, 0.03f * u)), Vector3Add(top, Vector3Scale(axis, 0.02f * u)),
         0.022f * u, 0.028f * u, {0.30f, 0.27f, 0.22f, 0});
    mesh.swap(parts["Holder"]);
    const float lit = 0.45f + 0.55f * std::min(light, 1.0f);
    shade(mesh, top, rim, 0.03f * u, 0.22f * u, {0.13f, 0.27f, 0.20f, 0},
          {0.92f * lit, 0.90f * lit, 0.82f * lit, 0.25f + 0.6f * std::min(light, 1.0f)});
    tube(mesh, Vector3Add(top, Vector3Scale(axis, 0.02f * u)), Vector3Add(top, Vector3Scale(axis, 0.07f * u)),
         0.018f * u, 0.018f * u, {0.70f, 0.55f, 0.28f, 0});
    mesh.swap(parts["Shade"]);
    const float glow = std::clamp(0.15f + 0.85f * light, 0.0f, 1.0f);
    sphere(mesh, Vector3Add(bulb, Vector3Scale(axis, 0.01f * u)), 0.045f * u,
           {glow, 0.86f * glow + 0.04f, 0.58f * glow + 0.04f, 1}, 12, 8);
    mesh.swap(parts["Bulb"]);
}
void wallParts(Parts& parts) {
    auto hall=hangar::hall({},2.1f);
    hall.floor_m=0;
    const auto plates=hangar::wallPlates(hall);
    auto& mesh=parts["WallPlates"];
    const std::array<Vector3, 5> irons{Vector3{0.52f, 0.54f, 0.52f}, Vector3{0.45f, 0.44f, 0.40f},
                                       Vector3{0.50f, 0.36f, 0.25f}, Vector3{0.40f, 0.42f, 0.40f},
                                       Vector3{0.33f, 0.42f, 0.35f}};
    for (std::size_t index = 0; index < plates.size(); ++index) {
        const auto& p = plates[index];
        const auto first=mesh.size();
        const float c = std::cos(p.angle_rad), s = std::sin(p.angle_rad);
        const Vector3 along{p.along[0], p.along[1], p.along[2]};
        const Vector3 inward{p.inward[0], p.inward[1], p.inward[2]};
        const Vector3 down = Vector3Add(Vector3Scale(inward, s), {0, 0, -c});
        const Vector3 out = Vector3Add(Vector3Scale(inward, c), {0, 0, s});
        const Vector3 hinge = toScene(p.hinge_m);
        const float tone = hash01(std::uint32_t(index) * 7919u + 17u);
        const Vector3 color = Vector3Scale(irons[std::size_t(hash01(std::uint32_t(index) * 104729u + 3u) * 4.99f)],
                                           0.85f + 0.3f * tone);
        const Vector4 material = paint(color);
        constexpr int strips = 16;
        const float w = p.width_m * unitsPerMeter, h = p.height_m * unitsPerMeter;
        const float depth = 0.018f * unitsPerMeter;
        for (int i = 0; i < strips; ++i) {
            const float u0 = -0.5f * w + w * float(i) / strips, u1 = -0.5f * w + w * float(i + 1) / strips;
            const float o0 = (i % 2 ? depth : -depth), o1 = -o0;
            const Vector3 t0 = Vector3Add(hinge, Vector3Add(Vector3Scale(along, u0), Vector3Scale(out, o0)));
            const Vector3 t1 = Vector3Add(hinge, Vector3Add(Vector3Scale(along, u1), Vector3Scale(out, o1)));
            twoSidedQuad(mesh, t0, t1, Vector3Add(t1, Vector3Scale(down, h)), Vector3Add(t0, Vector3Scale(down, h)),
                         material);
        }
        for(size_t j=first;j<mesh.size();++j) mesh[j].part=uint32_t(index);
    }
}

void fuelParts(Parts& parts) {
    // Reference tank is one cubic metre. Live capacity scales its envelope.
    const auto half=meters(.8f,.5f,.3125f);
    constexpr Vector4 rubber{.10f,.13f,.105f,0};
    castBox(parts["Tank"],{},half,{.30f,.37f,.24f,0});
    box(parts["CutawayTank"],{},half,{.12f,.41f,.20f,0});
    for(float side:{-.65f,.65f}) {
        box(parts["Straps"],{side*half.x,0,0},{.038f*half.x,half.y*1.018f,half.z*1.025f},steel);
        box(parts["Feet"],{side*half.x,0,.05f*unitsPerMeter},{.16f*half.x,.92f*half.y,.05f*unitsPerMeter},rubber);
    }
    const Vector3 cap{-.55f*half.x,0,half.z};
    tube(parts["Filler"],cap,Vector3Add(cap,{0,0,.17f*half.z}),.24f*half.y,.22f*half.y,steel);
    tube(parts["Outlet"],{0,-1,0},{0,1,0},1.6f,1.4f,steel);
    const Vector3 gauge{.62f*half.x,-1.02f*half.y,0};
    box(parts["Gauge"],gauge,{.045f*half.x,.025f*half.y,.81f*half.z},rubber);
    const auto level=.78f*half.z;
    box(parts["Level"],{gauge.x,gauge.y-.02f*half.y,0},{.032f*half.x,.015f*half.y,level},{.52f,1,.38f,.5f});
}

void standParts(Parts& parts) {
    for(auto design:{EngineSceneModel::v8,EngineSceneModel::v12,EngineSceneModel::singleTwoStroke,
                     EngineSceneModel::inlineSix,EngineSceneModel::inlineFour}) {
        auto& mesh=parts["StandDeck"+std::to_string(int(design))];
        const auto stand=test_stand::layout(design);
        constexpr float deckTop=0;
        const float deckX0 = stand.deckX_m[0] * unitsPerMeter, deckX1 = stand.deckX_m[1] * unitsPerMeter;
        castBox(mesh, {0.5f * (deckX0 + deckX1), 0, deckTop - 0.08f},
            {0.5f * (deckX1 - deckX0), stand.deckHalfWidth_m * unitsPerMeter, 0.08f}, {0.19f, 0.23f, 0.26f, 0});
        const float width = stand.deckHalfWidth_m * unitsPerMeter;
        for (float side : {-1.f,1.f}) {
            const float edge = side*(width-.10f);
            box(mesh,{.5f*(deckX0+deckX1),edge,deckTop+.002f},
                {.5f*(deckX1-deckX0)-.08f,.026f,.003f},{.70f,.45f,.13f,0});
            for (int i=0; i<=8; ++i) {
                const float x = std::lerp(deckX0+.15f,deckX1-.15f,i/8.f);
                tube(mesh,{x,edge,deckTop+.005f},{x,edge,deckTop+.013f},.018f,.018f,dark,true,6);
            }
        }
    }
    {
        auto& mesh=parts["StandFoot"];
        const Vector3 foot{};
        constexpr float t=1;
        box(mesh, foot, {0.18f * t, 0.15f * t, 0.025f * t}, dark);
        for (float dx : {-.12f,.12f}) for (float dy : {-.095f,.095f}) {
            tube(mesh, Vector3Add(foot,{dx*t,dy*t,.025f*t}), Vector3Add(foot,{dx*t,dy*t,.052f*t}),
                 .022f*t,.022f*t,steel,true,6);
        }
    }
    constexpr Vector4 standPaint{.30f,.34f,.30f,0};
    box(parts["Bearer"],{},{1,.06f,.06f},standPaint);
    tube(parts["StandPost"],{},{0,0,1},.075f,.06f,standPaint);
    tube(parts["StandBrace"],{},{0,0,1},.035f,.035f,standPaint);
    box(parts["MountPad"],{},{.10f,.07f,.05f},dark);
    tube(parts["Lug"],{},{0,0,1},.08f,.05f,casting);
    tube(parts["Isolator"],{},{0,0,1},.06f,.05f,dark);
    {
        constexpr float r=1, radius=1.19f;
        constexpr Vector3 centre{};
        const auto radial=[](float angle){return Vector3{0,std::sin(angle),std::cos(angle)};};
        // A tubular mounting ring leaves the rear accessory drive open.
        const auto section = [&](float angle) {
            Vector3 normal{1, 0, 0};
            const auto p = Vector3Add(centre, Vector3Scale(radial(angle), radius));
            return pipeLoop({p, radial(angle + tau/4), .06f*r}, normal, 1);
        };
        auto previous = section(0);
        for (int i = 1; i <= 40; ++i) {
            const auto next = section(tau * i / 40);
            pipeSpan(parts["MountRing"], previous, next, standPaint);
            previous = next;
        }
    }
    box(parts["CrankcaseEar"],{},{.048f,.095f,.19f},casting);
    tube(parts["MountBush"],{},{0,0,1},.085f,.075f,dark);
    tube(parts["EarBolt"],{},{0,0,1},.054f,.054f,steel,true,6);
    tube(parts["RingBolt"],{-.09f,0,0},{},.052f,.052f,steel,true,6);
    box(parts["Crossbeam"],{},{.14f,1.17f,.15f},standPaint);
    tube(parts["MountStrut"],{},{0,0,1},.085f,.105f,standPaint);
    box(parts["MountSkid"],{},{2.55f,.10f,.10f},standPaint);
    tube(parts["MountLeg"],{},{0,0,1},.155f,.125f,standPaint);
    box(parts["Tray"],{},{1,1,.045f},standPaint);
    tube(parts["TrayBrace"],{},{0,0,1},.062f,.06f,standPaint);
    constexpr Vector4 pipe{0.55f, 0.57f, 0.58f, 0};
    const float radius = test_stand::rakeRadius_m * unitsPerMeter;
    tube(parts["RakePipe"],{},{0,0,1},radius,radius,pipe);
    box(parts["RakeFoot"],{0,0,.5f*radius},{4*radius,4*radius,.5f*radius},dark);
    tube(parts["RakeNozzle"],{},{0,0,1},.4f*radius,.3f*radius,brass);
}
