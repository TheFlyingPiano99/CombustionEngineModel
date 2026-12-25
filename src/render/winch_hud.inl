// Chrome coordinates are the inverse of pointerRay(), not framebuffer pixels.
    struct LineMarker { Vector2 pixel; Winch::Anchor anchor; float depth; };
    std::vector<LineMarker> lineMarkers;
    bool selectingLine=false;
    int winding=0;
    int mouseWinding=0;
    unsigned seenBreaks=0;
    float breakNotice=0;
    static constexpr Rectangle lineButton{18,118,138,39}, haul{165,118,116,39}, payout{290,118,116,39};
    static constexpr Rectangle anchorButton{18,190,154,38}, moorButton{177,190,165,38}, lanternButton{347,190,153,38};
    float lineHint=0;
    const char* lineMessage="";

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

    // Hit-test what was actually shown. In selection mode a missed circle
    // must not fall through to boarding the vehicle behind it.
    bool lineInput(Vector2 mouse,bool click,bool held) {
        if(scene.boat.aboard) {
            const bool anchorHit=CheckCollisionPointRec(mouse,anchorButton);
            const bool moorHit=CheckCollisionPointRec(mouse,moorButton);
            const bool lampHit=CheckCollisionPointRec(mouse,lanternButton);
            if(anchorHit || moorHit || lampHit) uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
            if((click && anchorHit) || uiInput.pressed[GLFW_KEY_J]) {
                lineHint=scene.toggleAnchor() ? 0.f : 2.f;
                lineMessage="NO WATER UNDER BOW";
            }
            if((click && moorHit) || uiInput.pressed[GLFW_KEY_H]) {
                lineHint=scene.toggleMooring() ? 0.f : 2.f;
                lineMessage="NO POST IN THROWING RANGE (8 M)";
            }
            if(click && lampHit) scene.boat.lantern=!scene.boat.lantern;
            if(anchorHit || moorHit || lampHit) { mouseWinding=winding=0; return true; }
        }
        const bool attached=scene.activeWinch().connected();
        if(uiInput.pressed[GLFW_KEY_X] || (!attached && uiInput.pressed[GLFW_KEY_B])) {
            if(attached) scene.disconnectWinch();
            selectingLine=!uiInput.pressed[GLFW_KEY_X] && !selectingLine;
            lineMarkers.clear();
            winding=mouseWinding=0;
            return true;
        }
        const bool primary=CheckCollisionPointRec(mouse,lineButton);
        const int request=!attached ? 0 : CheckCollisionPointRec(mouse,haul) ? 1 :
                          CheckCollisionPointRec(mouse,payout) ? -1 : 0;
        const auto* marker=attached || selectingLine ? closestMarker(mouse) : nullptr;
        if(!held || !attached || request!=mouseWinding) mouseWinding=0;
        if(primary || request || marker) uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
        const bool consumes=selectingLine || primary || request || marker;
        if(click) {
            if(primary || (attached && marker)) {
                if(attached) scene.disconnectWinch();
                else selectingLine=!selectingLine;
                lineMarkers.clear();
                mouseWinding=0;
            } else if(request) mouseWinding=request;
            else if(marker && scene.connectWinch(marker->anchor)) {
                selectingLine=false;
                lineMarkers.clear();
            }
        }
        const bool reel=uiInput.keys[GLFW_KEY_I] || mouseWinding>0;
        const bool pay=uiInput.keys[GLFW_KEY_O] || mouseWinding<0;
        winding=scene.activeWinch().connected() ? int(reel)-int(pay) : 0;
        return consumes;
    }

    void drawWinch(const auto& button) {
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
                ring(p,8,hot?12.f:10.f,0,360,24,hot?amber:cream);
            }
        }
        button(lineButton,attached?"DETACH [X]":selectingLine?"CANCEL [B]":"WINCH [B]",attached || selectingLine,16);
        if(scene.boat.aboard) {
            using State=workshop::BoatRig::Rope::State;
            const auto& rig=scene.boat.rig;
            const auto& a=rig.anchor;
            const auto& m=rig.mooring;
            button(anchorButton,a.deployed() ? "WEIGH [J]" : "ANCHOR [J]",a.deployed(),15);
            button(moorButton,m.deployed() ? "CAST OFF [H]" : "MOOR [H]",scene.canMoor(),15);
            button(lanternButton,scene.boat.lantern ? "LAMP ON [L]" : "LAMP OFF [L]",scene.boat.lantern,15);
            const auto label=[](State state) {
                switch(state) {
                case State::casting: return "OUT";
                case State::hauling: return "HAULING";
                case State::holding: return "SET";
                case State::raising: return "RAISING";
                default: return "STOWED";
                }
            };
            char info[112];
            std::snprintf(info,sizeof(info),"ANCHOR %s %.1f / %.0f M     HOOK %s %.1f M",
                label(a.state),a.line.paid,workshop::BoatRig::anchorLength,label(m.state),m.line.paid);
            hudText(lineHint>0 ? lineMessage : info,{30,233},14,lineHint>0 ? amber : cream);
        }
        if(attached) {
            button(haul,"REEL IN [I]",winding>0,15);
            button(payout,"PAY OUT [O]",winding<0,15);
            char status[96];
            std::snprintf(status,sizeof(status),"%.1f / %.0f M     %.1f KN     %.0f A%s",
                w.paid,Winch::limit,.001f*w.tension,w.current,
                w.paid>=Winch::limit ? "    LIMIT" : winding && w.current<.1f ? "    STOPPED" : "");
            hudText(status,{30,169},14,w.tension>.7f*Winch::breakingLoad ? red : cream);
        } else if(selectingLine || breakNotice>0) {
            char hint[64];
            if(selectingLine)
                std::snprintf(hint,sizeof(hint),"SELECT AN ANCHOR  /  %.0f M   -   RMB TO LOOK",Winch::limit);
            hudText(selectingLine ? hint : "CABLE SNAPPED",{174,130},14,selectingLine ? cream : red);
        }
    }
