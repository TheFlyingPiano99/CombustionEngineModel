// Chrome coordinates are the inverse of pointerRay(), not framebuffer pixels.
    struct LineMarker { Vector2 pixel; Winch::Anchor anchor; float depth; };
    std::vector<LineMarker> lineMarkers;
    bool selectingLine=false;
    int winding=0;
    int mouseWinding=0;
    unsigned seenBreaks=0;
    float breakNotice=0;
    ui::Document hud{"vehicle.rml"};
    struct RopeRow {
        std::string id;
        int inKey, outKey;
    };
    const RopeRow moorRow{"moor", GLFW_KEY_1, GLFW_KEY_2}, anchorRow{"anchor", GLFW_KEY_3, GLFW_KEY_4};

    void updateVehicleHud(bool dock) {
        const bool boat = scene.boat.aboard;
        const bool winch = boat || (scene.truck.hasWinch() && scene.truck.crane.secured && !scene.truck.trailer);
        const bool attached = winch && scene.activeWinch().connected();
        hud.show("dock", dock);
        hud.show("winch", winch);
        hud.show("haul", attached);
        hud.show("payout", attached);
        hud.show("load", attached);
        hud.show("hint", !attached && (selectingLine || breakNotice > 0));
        hud.show("deck", boat);
        hud.show("mooring", boat && scene.boat.rig.mooring.deployed());
        hud.show("anchoring", boat && scene.boat.rig.anchor.deployed());
        hud.style("instructions", "boat", boat);
        hud.style("instructions", "testing", profiling);
        hud.show("fishing", boat && scene.fishing.state != workshop::FishingGame::State::stowed);
        hud.show("engine", !boat);
        hud.show("delay", !boat && drivingClock.skipped_s >= .01);
        hud.update(chromeWidth, chromeHeight, chromeMouse());
    }
    int mouseRopeKey=0;
    int ropeTrim(const RopeRow& row) const {
        const auto down=[&](int key){return uiInput.keys[key] || mouseRopeKey==key;};
        return int(down(row.inKey))-int(down(row.outKey));
    }
    float lineHint=0;
    std::string lineMessage;

    const LineMarker* closestMarker(Vector2 mouse) const {
        const LineMarker* best=nullptr;
        float distance=15*15;
        for(const auto& marker:lineMarkers) {
            const float d=Vector2DistanceSqr(mouse,marker.pixel);
            if(d<distance || (d==distance && best && marker.depth<best->depth)) {
                best=&marker;
                distance=d;
            }
        }
        return best;
    }

    // Rings take priority over vehicle surfaces. Even a miss in selection
    // mode must not fall through to boarding or fishing.
    bool lineInput(Vector2 mouse,bool click,bool held) {
        const auto target = hud.action();
        bool overDeck=false;
        if(scene.boat.aboard) {
            const bool anchorHit=target == "anchor";
            const bool moorHit=target == "moor";
            const bool lampHit=target == "lamp";
            const auto trimHit=[&](const RopeRow& row) {
                if(target == row.id+"-in") return row.inKey;
                if(target == row.id+"-out") return row.outKey;
                return 0;
            };
            const auto& rig=scene.boat.rig;
            const int moorKey=rig.mooring.deployed() ? trimHit(moorRow) : 0;
            const int anchorKey=rig.anchor.deployed() ? trimHit(anchorRow) : 0;
            const int key=moorKey && rig.mooring.adjustable() ? moorKey :
                          anchorKey && rig.anchor.adjustable() ? anchorKey : 0;
            if(click) mouseRopeKey=key;
            if(!held || mouseRopeKey!=key) mouseRopeKey=0;
            // Dimmed controls still cover the scene: don't fish or switch
            // vehicles through a rope button while the hook is in flight.
            overDeck=anchorHit || moorHit || lampHit || moorKey || anchorKey;
            if(anchorHit || moorHit || lampHit || key) uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
            if((click && anchorHit) || uiInput.pressed[GLFW_KEY_J]) {
                lineHint=scene.toggleAnchor() ? 0.f : 2.f;
                lineMessage="NO WATER UNDER BOW";
            }
            if((click && moorHit) || uiInput.pressed[GLFW_KEY_H]) {
                lineHint=scene.toggleMooring() ? 0.f : 2.f;
                lineMessage="NO POST IN THROWING RANGE (8 M)";
            }
            if(click && lampHit) scene.boat.lantern=!scene.boat.lantern;
        }
        const bool attached=scene.activeWinch().connected();
        if(uiInput.pressed[GLFW_KEY_X] || (!attached && uiInput.pressed[GLFW_KEY_B])) {
            if(attached) scene.disconnectWinch();
            selectingLine=!uiInput.pressed[GLFW_KEY_X] && !selectingLine;
            lineMarkers.clear();
            winding=mouseWinding=0;
            return true;
        }
        const bool primary=target == "line";
        const int request=!attached ? 0 : target == "haul" ? 1 :
                          target == "payout" ? -1 : 0;
        const auto* marker=attached || selectingLine ? closestMarker(mouse) : nullptr;
        if(!held || !attached || request!=mouseWinding) mouseWinding=0;
        if(primary || request || marker) uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
        const bool consumes=overDeck || selectingLine || primary || request || marker;
        if(click && !overDeck) {
            if(primary || (attached && marker)) {
                if(attached) scene.disconnectWinch();
                else selectingLine=!selectingLine;
                lineMarkers.clear();
                mouseWinding=0;
            } else if(request) mouseWinding=request;
            else if(selectingLine) {
                std::optional<Winch::Anchor> hook;
                if(marker) hook=marker->anchor;
                else {
                    const auto ray=pointerRay(windowMouse);
                    hook=scene.pickWinchAnchor(ray.position,ray.direction);
                }
                if(hook && scene.connectWinch(*hook)) {
                    selectingLine=false;
                    lineMarkers.clear();
                }
            }
        }
        const bool reel=uiInput.keys[GLFW_KEY_I] || mouseWinding>0;
        const bool pay=uiInput.keys[GLFW_KEY_O] || mouseWinding<0;
        winding=scene.activeWinch().connected() ? int(reel)-int(pay) : 0;
        return consumes;
    }

    void drawWinch() {
        using namespace workshop_ui;
        const auto& w=scene.activeWinch();
        const bool attached=w.connected();
        constexpr Color shadow{18,30,31,230},cream{255,244,209,255},amber{255,189,76,255},red{255,108,76,255};
        lineMarkers.clear();
        const auto project=[&](Vector3 point,Winch::Anchor a) {
            const auto v=Vector3Subtract(point,rayEye);
            const float z=Vector3DotProduct(v,rayForward);
            if(z<=.1f) return;
            const float scale=.5f*chromeHeight/(z*std::tan(halfFov));
            const Vector2 p{.5f*chromeWidth+scale*Vector3DotProduct(v,rayRight),
                            .5f*chromeHeight-scale*Vector3DotProduct(v,rayUp)};
            if(p.x>=0 && p.x<=chromeWidth && p.y>=0 && p.y<=chromeHeight)
                lineMarkers.push_back({p,a,z});
        };
        if(attached) project(scene.winchEnd(),w.target);
        else if(selectingLine) for(const auto& t:scene.winchTargets()) project(t.position,t.anchor);
        const auto* hover=closestMarker(chromeMouse());
        for(const auto& m:lineMarkers) {
            const auto p=m.pixel;
            const bool hot=&m==hover;
            if(attached) {
                for(float s:{-7.f,7.f}) line({p.x-7,p.y-s},{p.x+7,p.y+s},5,shadow);
                for(float s:{-7.f,7.f}) line({p.x-7,p.y-s},{p.x+7,p.y+s},3,hot?cream:red);
            } else {
                ring(p,6,12,0,360,24,shadow);
                const Color tint=Winch::vehicle(m.anchor.kind) ? Color{125,233,255,255} : cream;
                ring(p,8,hot?12.f:10.f,0,360,24,hot?amber:tint);
            }
        }
        const auto button = [&](const std::string& id, const char* text, bool selected) {
            hud.text(id, text);
            hud.style(id, "selected", selected);
        };
        button("line", attached ? "DETACH [X]" : selectingLine ? "CANCEL [B]" : "WINCH [B]", attached || selectingLine);
        if(scene.boat.aboard) {
            using State=workshop::BoatRig::Rope::State;
            const auto& rig=scene.boat.rig;
            const auto& a=rig.anchor;
            const auto& m=rig.mooring;
            button("anchor",a.deployed() ? "RAISE ANCHOR [J]" : "DROP ANCHOR [J]",a.deployed());
            button("moor",m.deployed() ? "CAST OFF [H]" : "MOOR [H]",scene.canMoor());
            button("lamp",scene.boat.lantern ? "LAMP ON [L]" : "LAMP OFF [L]",scene.boat.lantern);
            const auto label=[](State state) {
                switch(state) {
                case State::casting: return "OUT";
                case State::hauling: return "HAULING";
                case State::holding: return "SET";
                case State::raising: return "RAISING";
                default: return "STOWED";
                }
            };
            const auto drawRope=[&](const RopeRow& row,const char* name,const workshop::BoatRig::Rope& rope,float limit) {
                char info[64];
                std::snprintf(info,sizeof(info),"%-7s %4.1f / %.0f M",name,rope.line.paid,limit);
                hud.text(row.id+"-length", info);
                const int trim=ropeTrim(row);
                hud.style(row.id+"-in", "selected", trim > 0);
                hud.style(row.id+"-out", "selected", trim < 0);
                hud.style(row.id == "moor" ? "mooring" : "anchoring", "disabled", !rope.adjustable());
                const bool full=rope.adjustable() && rope.line.paid>=limit;
                const char* status=label(rope.state);
                if(rope.adjustable() && trim) status=trim>0 ? "HAUL IN" : "LET OUT";
                hud.text(row.id+"-state", full ? "LIMIT" : status);
                hud.style(row.id+"-state", "selected", full);
            };
            if(m.deployed()) drawRope(moorRow,"MOORING",m,workshop::BoatRig::throwRange);
            if(a.deployed()) drawRope(anchorRow,"ANCHOR",a,workshop::BoatRig::anchorLength);
            hud.text("notice", lineHint > 0 ? lineMessage : "");
        }
        if(attached) {
            hud.style("haul", "selected", winding > 0);
            hud.style("payout", "selected", winding < 0);
            char status[96];
            std::snprintf(status,sizeof(status),"%.1f / %.0f M     %.1f KN     %.0f A%s",
                w.paid,Winch::limit,.001f*w.tension,w.current,
                w.paid>=Winch::limit ? "    LIMIT" : winding && w.current<.1f ? "    STOPPED" : "");
            hud.text("load", status);
            hud.style("load", "danger", w.tension > .7f*Winch::breakingLoad);
        } else if(selectingLine || breakNotice>0) {
            char hint[64];
            if(selectingLine) {
                const char* target=hover && hover->anchor.kind==Winch::Kind::crate ? "CRATE EYE" :
                                   hover && hover->anchor.kind==Winch::Kind::trailer ? "TRAILER EYE" :
                                   hover && hover->anchor.kind==Winch::Kind::boat ? "BOAT CLEAT" :
                                   hover && hover->anchor.kind==Winch::Kind::truck ? "TRUCK TOW POINT" :
                                   "RING OR VEHICLE";
                std::snprintf(hint,sizeof(hint),"CLICK %s  /  %.0f M  -  RMB LOOK",target,Winch::limit);
            }
            hud.text("hint", selectingLine ? hint : "CABLE SNAPPED");
            hud.style("hint", "danger", !selectingLine);
        }
    }
