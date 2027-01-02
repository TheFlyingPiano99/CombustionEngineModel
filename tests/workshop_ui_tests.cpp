#include "common/image.hpp"
#include <fstream>
#include "ui/workshop_ui.hpp"
#include "ui/navigation_map.hpp"
#include "ui/dialogue_ui.hpp"
#include "render/camera_motion.hpp"
#include "render/railway_map.hpp"
#include "render/train_inspection.hpp"
#include "render/inventory_compass.hpp"
#include "render/inventory.hpp"
#include "render/contracts.hpp"
#include "render/sky_lighting.hpp"
#include "world/star_catalog.hpp"
#include "world/celestial.hpp"
#include "render/shutter_sampling.hpp"
#include "audio/dialogue_voice.hpp"
#include "workshop/workshop_layout.hpp"
#include "workshop/component_comments.hpp"
#include "audio/workshop_radio.hpp"
#include "ui/gui.hpp"
#include "layout/propeller_geometry.hpp"
#include "workshop/view_settings.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <stdexcept>

using namespace SimulatorSandbox;

namespace {
    void require(bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    }

    void trainInspection() {
        constexpr float u=test_stand::unitsPerMeter;
        trains::Atlas atlas;
        atlas.train=trains::Atlas::Locomotive{7,{110,0,2},0};
        auto& engine=*atlas.train;
        const Vector3 eye{1,-2,3};
        workshop::TrainInspection camera(7,eye,{1,0,0});
        workshop::CameraPose pose;
        require(camera.advance(atlas,0,pose) && Vector3Distance(eye,pose.eye)<.001f,"inspection cut");
        for(int i=0;i<180;++i) {
            engine.position.x+=.1f;
            require(camera.advance(atlas,1.f/60,pose),"lost moving target");
            if(i==30) require(pose.eye.x>eye.x && pose.eye.x<engine.position.x*u,"no moving glide");
        }
        auto attached=[&] {
            auto goal=Vector3Scale(Vector3Add(engine.position,{0,0,2.1f}),u);
            require(Vector3Distance(pose.focus,goal)<.001f,"inspection failed to follow current pose");
            return Vector3Subtract(pose.eye,pose.focus);
        };
        auto arm=attached();
        engine.position.x-=3;
        require(camera.advance(atlas,.05f,pose) && Vector3Distance(arm,attached())<.001f,
                "reversing swapped the inspection anchor");
        engine.heading=PI*.5f;
        require(camera.advance(atlas,.05f,pose) && Vector3Distance(arm,attached())>10,"curve ignored");
        auto last=pose;
        require(camera.advance({},.05f,pose) && Vector3Distance(pose.eye,last.eye)<.001f,"revision gap");
        engine.service=8;
        require(!camera.advance(atlas,.05f,pose) && Vector3Distance(pose.eye,last.eye)<.001f,
                "inspection jumped to another service");
        atlas.train.reset();
        require(!camera.advance(atlas,.05f,pose),"lost train remained selected");
    }

    void railwayMap() {
        inventory::RailwayMap symbols;
        trains::Atlas atlas;
        atlas.train=trains::Atlas::Locomotive{42,{0,0,0},0};
        atlas.stations=std::make_shared<std::vector<trains::Atlas::Stop>>(
            std::initializer_list<trains::Atlas::Stop>{{{},"South"}});
        workshop_ui::Canvas canvas;
        workshop_ui::Input input;
        workshop_ui::Frame frame(canvas,input);
        world::chart::View view{world::chart::project({}),12,1440,900};
        auto draw=[&] {
            canvas.start(1440,900);
            symbols.draw(view,atlas,false,[](Vector3){return world::Geodetic{};});
        };
        auto click=[&](Vector2 point,float drag=0.f) {
            input.buttons[0]=input.clicked[0]=true;
            require(!symbols.controls(input,point,point),"train selected on press");
            input.clicked[0]=false;
            symbols.controls(input,point,{point.x+drag,point.y});
            input.buttons[0]=false;
            return symbols.controls(input,point,point);
        };
        draw();
        require(!canvas.vertices.empty() && click({720,420})==42,"train at station not selectable");
        require(!click({720,480}) && !click({720,420},12),"station or drag started inspection");
        view.move(80,0);
        view.zoomAt(1,720,450);
        draw();
        require(!click({720,420}) && click({880,420})==42,"rail pin pan and zoom");
        input.buttons[0]=input.clicked[0]=true;
        symbols.controls(input,Vector2{880,420},{880,420});
        view.move(35,0);
        draw();
        input.buttons[0]=input.clicked[0]=false;
        require(symbols.controls(input,Vector2{880,420},{880,420})==42,"lost moving pin during click");
        atlas.train.reset();
        draw();
        require(!canvas.vertices.empty() && !click({915,420}),"stale train selectable");
        view.move(2000,0);
        draw();
        require(canvas.vertices.empty(),"rail pin outside viewport");
    }

    void catalogSky() {
        using namespace std::chrono;
        using namespace world::stars;
        constexpr double deg=180/std::numbers::pi;
        const auto epoch=sys_days{year{2000}/1/1}+hours{12};
        const auto catalog=load("truncated",ENGINE_SKY_DIR "/yale-v50.tsv",epoch);
        const auto find=[&](int hr) {
            const auto it=std::ranges::find(catalog,hr,&Star::hr);
            require(it!=catalog.end(),"Missing navigation star");
            return *it;
        };
        const auto sirius=find(2491),polaris=find(424);
        require(std::abs(sirius.ra*deg-101.287)<.001 && std::abs(sirius.dec*deg+16.716)<.001 &&
                sirius.magnitude<polaris.magnitude && color(sirius.bv)[2]>color(polaris.bv)[2],
                "Parse sexagesimal J2000 positions, magnitude and B-V colour");
        const auto shifted=parseCatalog("2491\t06 45 08.9\t-16 42 58\t-1.46\t0.00\t-0.553\t-1.205\n",epoch+days{36525});
        require(shifted.size()==1 && std::abs((shifted.front().dec-sirius.dec)*deg*3600+120.5)<.05,
                "Proper motion advances on the fixed catalogue axes");
        const auto sky=world::skyAt({47.4318,19.0686,0},sys_days{year{2026}/12/22}+hours{22});
        const auto local=[&](Star star,int axis) {
            return std::cos(star.dec)*(std::cos(star.ra)*sky.equatorX[axis]+std::sin(star.ra)*sky.equatorY[axis])
                   +std::sin(star.dec)*sky.pole[axis];
        };
        require(std::abs(std::atan2(local(polaris,0),local(polaris,1))*deg)<1 &&
                std::abs(std::asin(local(polaris,2))*deg-47.4318)<.7 &&
                local(sirius,0)>0 && local(sirius,1)<0 && local(sirius,2)>0,
                "Polaris marks north at observer latitude; winter Sirius rises southeast");
        const auto south=world::skyAt({-35,151,0},epoch);
        const auto turn=world::skyAt({-35,151,0},epoch+seconds{21541});
        const auto east=world::skyAt({-35,-119,0},epoch);
        require(south.pole[2]<-.57 && std::abs(south.equatorX[2]-turn.equatorX[2])>.25,
                "The north celestial pole is below the southern horizon and the sky rotates with time");
        for(int i=0;i<3;++i)
            require(std::abs(turn.equatorX[i]-east.equatorX[i])<.0001,
                    "One quarter sidereal day matches travelling 90 degrees east across the date line");
        const Panorama map({sirius,Star{1,std::numbers::pi,0,1,1}});
        const int row=map.width*(map.height/2);
        const int x=int((.5-sirius.ra/(2*std::numbers::pi))*map.width);
        const int y=int((.5-sirius.dec/std::numbers::pi)*map.height);
        require((map.pixels[y*map.width+x]&255)>128 && (map.pixels[row]&255)>0 &&
                map.pixels[row]==map.pixels[row+map.width-1],"Subpixel star placement wraps at the RA seam");
    }

    void workshopDestinations() {
        using namespace workshop_ui;
        GUI gui;
        Canvas canvas;
        Input input;
        canvas.start(width,height);
        Frame frame(canvas,input);
        DashboardData data;
        data.world.locationIndex=2;
        gui.update(data,0);
        auto click=[&](float x,float y) {
            ControlInput change;
            input.mouse={x,y};
            input.clicked[0]=input.buttons[0]=true;
            require(gui.readWorkshopMenus(change),"Workshop destination button must capture the click");
            input={};
            return change;
        };
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        require(click(870,218).showWorkshops,"World menu opens named workshop list");
        gui.drawWorkshopMenus(data);
        require(click(801,190+28*5).workshopLocationChange==3,"Travel directly to a named hangar");
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        require(click(965,190+28*13).workshopLocationChange==-1,"Previous works on its right half too");
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        require(click(820,190+28*14).workshopLocationChange==1,"Next works on its left half too");
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        require(click(870,218).showWorkshops && click(801,190+28*2).returnToWorkshop,
                "Selecting the current hangar requests a return");
        const auto last=world::workshopLocations.size()-1;
        require(world::workshopDestination(0,-1)==last && world::workshopDestination(last,1)==0 &&
                world::workshopDestination(2,-2)==0,"Resolve named hangars and wrap in both directions");
    }

    void worldTimeControls() {
        using namespace workshop_ui;
        GUI gui;
        Canvas canvas;
        Input input;
        canvas.start(width,height);
        Frame frame(canvas,input);
        DashboardData data;
        using namespace std::chrono;
        data.world.clock={{2024y/January/31,15*60+27},3600,false,false};
        gui.update(data,0);
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        auto click=[&](int row,float x=881.f) {
            ControlInput change,release;
            input.mouse={x,190.f+28*row};
            input.clicked[0]=input.buttons[0]=true;
            require(gui.readWorkshopMenus(change),"Clock controls must capture the pointer");
            input={};
            gui.readWorkshopMenus(release);
            gui.drawWorkshopMenus(data);
            return change;
        };
        click(5);
        require(!click(2,833).localTime && !click(4,822).localTime && !click(5,940).localTime,
                "Dragging date and time sliders must not trigger intermediate lighting jumps");
        const auto leap=click(6).localTime;
        require(leap && leap->date==2024y/February/29 && leap->minuteOfDay==59,
                "Clamp January 31 to leap day and apply the selected 00:59");
        data.world.freeCamera=true;
        data.world.clock={{2025y/January/31,15*60+27},3600,true,false};
        gui.update(data,0);
        click(3);
        click(2,940);
        click(3,822);
        const auto back=click(8);
        require(!back.useRealTime && !back.localTime,"Back cancels the draft without resetting the clock");
        click(3);
        click(2,833);
        const auto feb=click(6).localTime;
        require(feb && feb->date==2025y/February/28 && feb->minuteOfDay==15*60+27,
                "A date-only edit preserves the time and respects a non-leap February");
        click(3);
        click(2,940);
        click(3,822);
        const auto dec=click(6).localTime;
        require(dec && dec->date==2025y/December/1,"Month and day sliders reach December and the first day");
        click(3);
        const auto live=click(7);
        require(live.useRealTime && !live.localTime,"Return to real date and time in free flight");
    }

    void worldSearch() {
        using namespace workshop_ui;
        GUI gui;
        Canvas canvas;
        Input input;
        canvas.start(width,height);
        Frame frame(canvas,input);
        const auto caller=std::this_thread::get_id();
        gui.placeSearch.fetch=[caller](const std::string& url,std::string& body) {
            if (caller==std::this_thread::get_id() || !url.ends_with("Budapset%20%26%20%C3%A9")) return false;
            body=R"({"features":[{},{"properties":{"name":"Invalid"},"geometry":{"coordinates":[20,91]}},
                {"properties":{"name":"Budapest","country":"Hungary"},"geometry":{"coordinates":[19.04,47.49]}},
                {"properties":{"name":"Station","city":"Budapest"},"geometry":{"coordinates":[19.08,47.5]}}]})";
            return true;
        };
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        auto step=[&] {
            ControlInput change;
            gui.readWorkshopMenus(change);
            input={};
            return change;
        };
        input.mouse={881,190};
        input.clicked[0]=input.buttons[0]=true;
        require(step().openPlaceSearch && gui.placeSearch.active,"World menu opens the search field");
        input.characters={'B','u','d','a','p','s','e','t',' ','&',' ',0xe9};
        input.pressed[GLFW_KEY_ENTER]=true;
        require(!step().flyTo,"Submitting a query must not automatically teleport");
        std::optional<navigation::Place> selected;
        for (int i=0;i<200 && !selected;++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            input.mouse={860,293};
            input.clicked[0]=true;
            selected=step().flyTo;
        }
        require(selected && selected->name=="Station" && selected->location.latitude_deg==47.5 &&
                selected->location.longitude_deg==19.08 && !gui.placeSearch.active &&
                !gui.workshopMenuOpen(GUI::WorkshopMenu::world),"Choose the second valid geocoder result");
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        gui.placeSearch.active=true;
        input.pressed[GLFW_KEY_ESCAPE]=true;
        require(!step().flyTo && !gui.placeSearch.active,"Escape cancels search");
        gui.placeSearch.fetch={};
        gui.placeSearch.active=true;
        input.characters={'-','3','3','.','8',',',' ','1','5','1','.','2'};
        input.seconds=1;
        step();
        selected.reset();
        for (int i=0;i<200 && !selected;++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            gui.drawWorkshopMenus({});
            input.pressed[GLFW_KEY_ENTER]=true;
            selected=step().flyTo;
        }
        require(selected && selected->location.latitude_deg==-33.8 && selected->location.longitude_deg==151.2,
                "A new search must accept offline coordinates and keyboard selection");
    }

    void pocketCompass() {
        workshop::PocketCompass compass;
        const Vector3 north{0,1,0}, east{1,0,0};
        auto advance=[&](int frames,Vector3 direction) {
            for(int i=0;i<frames;++i) compass.advance(1.f/60,direction);
        };
        require(!compass.visible() && compass.lid()==0,"Compass starts stowed with its cover closed");
        compass.toggle();
        float peakSwing=0, peakRock=0;
        for(int i=0;i<25;++i) {
            advance(1,north);
            peakSwing=std::max(peakSwing,std::abs(compass.azimuth()));
            peakRock=std::max(peakRock,std::hypot(compass.rock(),compass.roll()));
        }
        const float lift=compass.lift(),lid=compass.lid();
        require(lift>0 && lift<1 && lid>0 && lid<PI/2 && peakSwing>.05f && peakRock>.02f,
                "Picking up the compass excites the needle on its pin");
        compass.toggle();
        advance(5,north);
        require(compass.lift()<lift && compass.lid()<lid,"Toggle reverses the lift and hinge in flight");
        compass.toggle();
        advance(300,north);
        require(compass.lift()==1 && compass.lid()>PI/2 && std::abs(compass.azimuth())<.005f,
                "The raised needle must settle pointing forward at north");

        using Model=inventory::Compass;
        const Model mesh;
        const auto transforms=Model::transforms(compass);
        const Vector3 hinge{0,Model::hingeY,Model::hingeZ};
        require(Vector3Distance(Vector3Transform(hinge,transforms[Model::lid]),
                                Vector3Transform(hinge,transforms[Model::casework]))<1e-5f,
                "The open lid remains attached at the hinge");
        const auto cover=mesh.parts[Model::lid];
        for(auto i=cover.first;i<cover.first+cover.size;++i) {
            const auto v=mesh.vertices[i].position;
            if(std::hypot(v.x,v.y)<.79f) require(v.z>=.22f,"No relief on the inside of the lid");
        }
        const auto blade=mesh.parts[Model::needle];
        bool redTip=false;
        for(std::size_t i=0;i<mesh.vertices.size();i+=3) {
            bool north=false;
            if(i>=blade.first && i<blade.first+blade.size)
                for(int j=0;j<3;++j) north|=mesh.vertices[i+j].position.y>Model::capRadius;
            for(int j=0;j<3;++j) {
                const auto paint=mesh.vertices[i+j].paint;
                if(north) require(paint.r>3*std::max(paint.g,paint.b),"North blade is red");
                else require(paint.r==paint.g && paint.r==paint.b,"Only the north blade is coloured");
            }
            redTip|=north;
        }
        require(redTip,"Compass has a red north tip");
        std::size_t next=0;
        for(int i=0;i<Model::count;++i) {
            const auto part=mesh.parts[i];
            require(part.first==next && part.size && part.size%3==0,"Inventory mesh uses complete triangle ranges");
            next+=part.size;
        }
        require(next==mesh.vertices.size(),"Each part is drawn once");
        advance(6,east);
        require(compass.azimuth()<PI/2-.15f && std::abs(compass.roll())>.001f,
                "Pivot drag and rocking respond to a camera turn");
        const auto turning=Model::transforms(compass);
        const auto transform=[](Vector3 p,Matrix m) {return Vector3Transform(p,m);};
        for(auto part:{Model::casework,Model::lid,Model::card})
            require(Vector3Distance(transform(north,turning[part]),transform(north,transforms[part]))<1e-6f,
                    "The case and scale must not follow the needle");
        require(Vector3Distance(transform({},turning[Model::needle]),
                                transform({0,0,Model::pivotZ},turning[Model::card]))<1e-6f,
                "The moving needle stays on the pin");
        world::CelestialSky sky{};
        sky.sun={.8,0,.6};
        const auto sun=sky_light::evaluate(sky,0);
        const Vector3 up{0,0,1},south{0,-1,0},west{-1,0,0};
        const auto facingNorth=inventory::viewLight(sun.direction,sun.direct,east,up,north);
        const auto facingEast=inventory::viewLight(sun.direction,sun.direct,south,up,east);
        const auto pitched=inventory::viewLight(sun.direction,sun.direct,east,{0,-.6f,.8f},{0,.8f,.6f});
        require(facingNorth.x>.79f && facingNorth.y>.59f && facingEast.z<-.79f &&
                std::abs(pitched.y-.48f)<1e-5f && std::abs(pitched.z+.36f)<1e-5f,
                "The world sun moves across the inventory as the camera turns and pitches");
        sky.sun={0,0,-1};
        sky.moon={-.8,0,.6};
        sky.angularRadius=.0045;
        sky.illuminated=1;
        const auto moon=sky_light::evaluate(sky,0);
        const auto night=inventory::viewLight(moon.direction,moon.direct,south,up,east);
        require(night.z>.79f && night.w>0 && night.w<facingEast.w &&
                inventory::viewLight(moon.direction,{},south,up,east).w==0,
                "Moonlight comes from the scene moon, with no beam on a dark night");
        // Trace parallel rays through each tip to the backplate. The shadow
        // transform must recover the tip even during a rocking turn.
        const auto pointerPose=turning[Model::needle];
        const auto inverse=Model::toBlade(pointerPose);
        const auto pivot=transform({},pointerPose);
        const auto local=[&](Vector3 p){return Vector3RotateByQuaternion(Vector3Subtract(p,pivot),inverse);};
        const auto day=inventory::viewLight(sun.direction,sun.direct,north,up,west);
        const auto normal=transform({0,0,1},turning[Model::card]);
        for(auto light:{day,facingNorth}) for(float sign:{-1.f,1.f}) {
            const Vector3 tip{0,sign*Model::bladeLength,0};
            const auto end=transform(tip,pointerPose);
            const Vector3 dir{light.x,light.y,light.z};
            const auto hit=Vector3Subtract(end,Vector3Scale(dir,Vector3DotProduct(end,normal)/Vector3DotProduct(dir,normal)));
            const auto p=local(hit),ray=Vector3RotateByQuaternion(dir,inverse);
            require(Vector3Distance(Vector3Subtract(p,Vector3Scale(ray,p.z/ray.z)),tip)<1e-5f,
                    "The projected shadow follows both tilting tips");
        }
        advance(30,east);
        require(compass.azimuth()>PI/2,"The underdamped needle should cross north before settling");
        advance(240,east);
        const auto pointer=Model::transforms(compass)[Model::needle];
        require(Vector3Transform({0,.5f,0},pointer).x<-.499f,"North is left when looking east");
        advance(3,{0,0,1});
        require(std::abs(compass.azimuth()-PI/2)<.005f,"Vertical view must retain the last heading");
        advance(300,{.001f,-1,0});
        advance(6,{-.001f,-1,0});
        require(std::abs(std::abs(compass.azimuth())-PI)<.01f,"Crossing south must not impart a full turn");
        compass.toggle();
        advance(50,north);
        require(!compass.visible() && compass.lift()==0 && compass.lid()==0,"Closing stows the entire item");
    }

    void noticeBoard() {
        using namespace inventory;
        auto surface=workshop::surface(workshop::Station::deliveries,{},0);
        auto eye=Vector3Add(surface.center,Vector3Scale(surface.normal(),2*workshop::unit));
        require(workshop::stationHit(surface,eye,{0,1,0}).has_value() &&
                !workshop::stationHit(surface,Vector3Add(eye,{surface.width,0,0}),{0,1,0}),"Wall panel picking");
        delivery::State s;
        for(unsigned i=0;i<12;++i) {
            auto& job=s.jobs[i+1]; job.id=i+1;job.slot=i;
            require(Contracts::hit(s,0,Contracts::center(i))==i+1,"Accessible notice");
        }
        Carousel ring;
        s.next=15;
        s.accept(4);s.accept(6);
        ring.papers(s.papers());
        ring.open=true;
        workshop_ui::Input input;
        input.seconds=.1f;
        input.clicked[0]=true;
        Item card{Item::contract,6};
        auto used=ring.controls(input,false,card);
        input.clicked[0]=false;
        for(int i=0;i<50 && !used;++i) used=ring.controls(input);
        require(used==card && ring.contains({Item::contract,4}),"Select individual contracts");
        ring.papers({4});
        require(!ring.contains(card) && ring.contains(Item::map),"Remove just the selected paper");
    }

    void rotatingInventory() {
        using namespace inventory;
        Carousel ring;
        ring.open=true;
        workshop_ui::Input keys;
        keys.seconds=1.f/60;
        const auto turn=[&](int key) {
            keys.pressed[key]=true;
            ring.controls(keys);
            keys.pressed[key]=false;
        };
        require(ring.nearest()==Item::compass && ring.pose(Item::compass,1280,800).depth>
                ring.pose(Item::map,1280,800).depth,"The nearest item starts selected");
        turn(GLFW_KEY_D);
        const float side=ring.pose(Item::map,1280,800).center.x;
        require(side>640,"Scroll should move the map along the ring");
        turn(GLFW_KEY_A);
        for(int i=0;i<30;++i) ring.controls(keys);
        turn(GLFW_KEY_LEFT);
        require(ring.pose(Item::bible,1280,800).center.x<640,"Left brings the Bible forward from the other side");
        turn(GLFW_KEY_RIGHT);
        for(int i=0;i<30;++i) ring.controls(keys);
        turn(GLFW_KEY_D);
        turn(GLFW_KEY_ENTER);
        std::optional<Item> used;
        for(int i=0;i<45 && !used;++i) used=ring.controls(keys);
        require(!ring.open && used==Item::map && ring.nearest()==Item::map,
                "Enter during a turn uses the new item at the front");
        const auto thumbnail=ring.pose(Item::map,1280,800);
        const ChartView start({},1280,800,ring);
        require(Vector2Distance(thumbnail.center,start.pose.center)<.001f && thumbnail.scale==start.pose.scale,
                "Opening the map starts at the selected thumbnail");
        ring.open=true;
        const auto offCentre=ring.pose(Item::compass,1280,800);
        keys.pressed[GLFW_KEY_N]=true;
        require(ring.controls(keys,true)==Item::compass,"Select the off-centre compass");
        keys.pressed[GLFW_KEY_N]=false;
        const Pose held{{640,590},116};
        const auto first=ring.present(Item::compass,1280,800,0,held);
        const auto middle=ring.present(Item::compass,1280,800,.5f,held);
        require(Vector2Distance(first.center,offCentre.center)<.001f && first.scale==offCentre.scale &&
                Vector2Distance(middle.center,Vector2Lerp(first.center,held.center,.5f))<.001f &&
                middle.scale>first.scale && middle.scale<held.scale,"Shortcut expands from its current slot");
        ring.open=true;
        turn(GLFW_KEY_TAB);
        require(!ring.open,"Tab dismisses the ring without using anything");
        ring.open=true;
        const auto click=[&](std::optional<Item> hovered) {
            keys.clicked[GLFW_MOUSE_BUTTON_LEFT]=true;
            const auto used=ring.controls(keys,false,hovered);
            keys.clicked[GLFW_MOUSE_BUTTON_LEFT]=false;
            return used;
        };
        require(!click({}) && ring.open,"A click off the items leaves the inventory open");
        const auto rear=ring.pose(Item::map,1280,800);
        Picker pick{rear.center};
        std::vector<workshop_ui::Vertex> paper;
        ChartView::mesh({},paper);
        pick.test(Item::map,rear,MatrixRotateZ(-.13f),std::span<const workshop_ui::Vertex>(paper));
        require(pick.hit==Item::map && !click(pick.hit) && ring.open &&
                ring.pose(Item::map,1280,800).depth>rear.depth,"Clicking the folded paper starts the shortest turn");
        for(int i=0;i<45 && ring.open;++i) used=ring.controls(keys);
        const auto startPose=ring.present(Item::map,1280,800,0,held);
        require(used==Item::map && !ring.open && startPose.depth==thumbnail.depth &&
                Vector2Distance(startPose.center,thumbnail.center)<.001f,"Click expands only after reaching the front");
        ring.open=true;
        require(click(Item::map)==Item::map && !ring.open,"Click the front item without another turn");
        ring.open=true;
        click(Item::bible);
        click(Item::compass);
        for(int i=0;i<45 && ring.open;++i) used=ring.controls(keys);
        require(used==Item::compass && !ring.open,"Retarget an in-flight turn to the last clicked item");
    }

    void inventoryShortcuts() {
        using namespace inventory;
        Carousel ring;
        workshop_ui::Input input;
        input.seconds=1.f/60;
        const auto press=[&](int key,bool navigation=true) {
            input.pressed[key]=true;
            const auto used=ring.controls(input,navigation);
            input.pressed[key]=false;
            return used;
        };
        require(!press(GLFW_KEY_M,false) && !press(GLFW_KEY_N,false),"Workshop engine keys are not navigation shortcuts");
        input.escapeReserved=true;
        require(!press(GLFW_KEY_M) && !press(GLFW_KEY_N),"Text entry must not activate tools");
        input.escapeReserved=false;
        require(press(GLFW_KEY_M)==Item::map && !ring.open && ring.nearest()==Item::map &&
                press(GLFW_KEY_N)==Item::compass,"Direct keys select the carried tools without opening the ring");
        ring.open=true;
        press(GLFW_KEY_RIGHT);
        press(GLFW_KEY_ENTER);
        ring.setAvailable(Item::map,false);
        for(int i=0;i<30;++i)
            require(!ring.controls(input),"Removing a pending selection must cancel it, not use a different tool");
        require(!press(GLFW_KEY_M) && ring.open && !std::string_view(ring.navigationHint()).contains("M MAP"),
                "Missing map has no shortcut or hint");
        ring.setAvailable(Item::bible,false);
        press(GLFW_KEY_LEFT);
        require(ring.nearest()==Item::compass && press(GLFW_KEY_ENTER)==Item::compass && !ring.open,
                "One carried item is always at the front");
        ring.setAvailable(Item::compass,false);
        require(!press(GLFW_KEY_M) && !press(GLFW_KEY_N) && !ring.nearest(),"An empty inventory has no shortcuts");
        ring.open=true;
        require(!press(GLFW_KEY_D) && !press(GLFW_KEY_ENTER) && ring.open,"An empty ring cannot use an item");
        ring.setAvailable(Item::map,true);
        require(!press(GLFW_KEY_N) && ring.nearest()==Item::map && ring.pose(Item::map,1280,800).depth>0 &&
                press(GLFW_KEY_M)==Item::map && !ring.open,"The map alone works on the ring and by shortcut");
        ring.setAvailable(Item::compass,true);
        require(press(GLFW_KEY_N)==Item::compass,"Returning the compass restores its binding");
    }

    void foldingMap() {
        using Paper=workshop::PaperChart;
        Paper calm,windy;
        const auto span=[](const Paper& p) {
            return p.point(Paper::index(Paper::cols,7)).x-p.point(Paper::index(0,7)).x;
        };
        const float closed=span(calm);
        require(!calm.visible() && closed<.4f*Paper::width,"The stowed chart folds into a narrow packet");
        calm.raised=windy.raised=true;
        for(int i=0;i<120;++i) {
            calm.advance(1.f/60,{});
            windy.advance(1.f/60,{2,0,6});
            if(i==32) require(span(calm)>closed && span(calm)<.99f*Paper::width,
                              "The map must unfold progressively");
        }
        require(calm.lift()==1 && span(calm)>.96f*Paper::width,"Chart opens to a readable width");
        require(std::abs(calm.point(4).z-calm.point(8).z)>.002f,"The crease relief survives opening");
        require(Vector3Distance(calm.point(12),windy.point(12))>.005f,
                "Wind pressure must deflect the sheet");
        const inventory::ChartView view(windy,1280,800);
        std::vector<workshop_ui::Vertex> mesh;
        view.mesh(windy,mesh);
        require(mesh.size()==6*Paper::cols*Paper::rows && !view.pick(windy,{0,0}),
                "Shared sheet mesh covers the chart but not the outside");
        const int node=Paper::index(10,6);
        const auto p=windy.point(node);
        const auto hit=view.pick(windy,{view.pose.center.x+p.x*view.pose.scale,view.pose.center.y-p.y*view.pose.scale});
        require(hit && std::abs(hit->x-view.width*Paper::uv(node).x)<.05f &&
                std::abs(hit->y-view.height*Paper::uv(node).y)<.05f,"Pick the ink through the deformed cloth");
        windy.raised=false;
        for(int i=0;i<12;++i) windy.advance(.1f,{-15,0,-12});
        require(!windy.visible() && span(windy)==closed && !windy.lift(),"Closing restores the folded preview");
    }

    void navigationChart() {
        using namespace world::chart;
        View view{project({0,179.999,0}),12};
        const auto cursor=Point{view.center.x+200/view.scale(),view.center.y-100/view.scale()};
        view.zoomAt(2,840,300);
        const auto p=view.screen(cursor);
        require(std::hypot(p.x-840,p.y-300)<.0001,"Cursor zoom must preserve the target across the dateline");
        view.move(-100,0);
        require(view.center.x>=0 && view.center.x<.01,"Pan must wrap at the antimeridian");
        view.zoomAt(30,640,400);
        require(view.zoom==18 && view.tiles().front().key.zoom==14,"Overzoom must use the last native vector level");
        auto field=[](char tag,std::string bytes) { return std::string{tag,char(bytes.size())}+bytes; };
        auto named=[&](std::string layer,std::string kind,std::string name,int x) {
            auto feature=field(18,std::string{0,0,1,1})+std::string{24,1}
                        +field(34,std::string{17,char(2*x+32),16,31,0}); // buffered copy first
            return field(26,field(10,layer)+field(18,feature)+field(26,"class")+field(26,"name")
                       +field(34,field(10,kind))+field(34,field(10,name))+std::string{40,16,120,2});
        };
        auto bytes=named("place","country","Hungary",3)+named("place","city","Budapest",8)
                  +named("transportation_name","minor","Fo utca",13);
        auto data=decode(bytes);
        require(data && data->features.size()==3 && data->features[0].minZoom==0 &&
                data->features[1].minZoom>=5 && data->features[2].minZoom>=13,
                "Only country labels at world scale; minor roads at street scale");
        require(!decode(bytes.substr(0,bytes.size()-1)),"Reject truncated chart tiles");
        require(boundaryZoom(2)==0 && boundaryZoom(6)<boundaryZoom(10),"Border detail follows map scale");
        navigation::Renderer renderer([&](auto,std::string& body){body=bytes;return true;});
        for(int z:{0,6,14}) {
            renderer.request(View{project(world::tileCenter({z,0,0})),double(z),512,512});
            int labels=0;
            for(int i=0;i<200 && !labels;++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                if(auto sheet=renderer.take(); sheet && sheet->loaded && sheet->view.zoom==z)
                    labels=sheet->names;
            }
            require(labels==(z==0?1:z==6?2:3),"Worker must draw only the names appropriate to this zoom");
        }
        navigation::Map map;
        const auto site=world::workshopLocations[0].coordinate;
        map.toggle(site);
        workshop_ui::Input input;
        input.buttons[0]=input.clicked[0]=true;
        map.controls(input,{600,400},{},site);
        input.clicked[0]=false;
        map.controls(input,{660,400},{60,0},site);
        require(map.open && !map.following && std::abs(map.view.screen(project(site)).x-700)<.001,
                "Drag pans the chart without changing the observer");
        input={};
        input.pressed[GLFW_KEY_HOME]=true;
        map.controls(input,{},{},site);
        require(map.following && map.view.center.x==project(site).x,"Home resumes tracking");
        input={};
        input.wheel=1;
        const auto initial=map.view.zoom;
        map.controls(input,{-1,-1},{},site);
        require(map.view.zoom==initial,"Scrolling off the paper must not zoom it");
        map.controls(input,{360,241},{},site);
        require(map.view.zoom>initial && !map.following,"Wheel still zooms around the point on the unfolded map");
        map.toggle(site);
        require(!map.open,"Toggle closes navigation");

        // No draw, user input or simulation ticks while the menu is up.
        // Centre a small sheet inside one tile to make reuse unambiguous.
        std::atomic<int> downloads=0;
        navigation::Map warm;
        const auto centre=world::tileCenter(world::tileFor(site,12));
        warm.fetch=[&](auto,std::string& body) { body=bytes; ++downloads; return true; };
        for(int i=0;i<200 && !downloads;++i) {
            warm.preload(320,300,centre);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(!warm.open && downloads==1,"Menu should fetch the chart before it opens");
        warm.toggle(centre);
        workshop_ui::Canvas canvas;
        workshop_ui::Frame frame(canvas,input);
        bool uploaded=false;
        for(int i=0;i<200 && !uploaded;++i) {
            canvas.start(320,300);
            warm.draw(canvas,320,300,centre,[&](const navigation::Sheet& sheet) {
                uploaded=sheet.loaded==1 && sheet.total==1 && !sheet.pixels.empty();
            });
            if(!uploaded) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(uploaded && downloads==1,"Opening the preloaded chart should reuse the worker's sheet");

        // Icons are an overlay, independent of tile availability or zoom.
        navigation::Map offline;
        offline.fetch=[](auto,std::string&){return false;};
        offline.toggle(site);
        const auto badges=[&](double zoom) {
            offline.view.zoom=zoom;
            canvas.start(1280,800);
            offline.draw(canvas,1280,800,site,[](const auto&){});
            return std::ranges::count_if(canvas.vertices,[](const auto& v) {
                return v.position.y<800-54 && v.color.r==176 && v.color.g==68 && v.color.b==33;
            })/3; // one roof triangle per hangar, excluding the printed legend
        };
        require(badges(0)==world::workshopLocations.size() && badges(16)==1,
                "All hangars appear at world scale; the local one remains visible under the player marker");
    }

    void chartWeather() {
        using namespace navigation;
        using namespace workshop_ui;
        int requests=0,locations=0;
        const auto batch=[&](const std::string& url,std::string& body) {
            ++requests;
            require(url.find("cloud_cover")!=url.npos && url.find("wind_speed_unit=ms")!=url.npos &&
                    url.find("precipitation")!=url.npos,
                    "One chart request must cover all weather modes in simulation units");
            locations=1+int(std::count(url.begin(),url.begin()+url.find("&longitude="),','));
            body="[";
            for(int i=0;i<locations;++i) {
                if(i) body+=',';
                body+=R"({"current":{"surface_pressure":1004,"relative_humidity_2m":60,"wind_speed_10m":10,)";
                body+=i%2 ? R"("temperature_2m":20,"cloud_cover":80,"wind_direction_10m":10,"interval":900,"precipitation":2}})"
                          : R"("temperature_2m":10,"cloud_cover":20,"wind_direction_10m":350,"interval":3600,"precipitation":0}})";
            }
            body+=']';
            return true;
        };
        WeatherGrid::Region region{32,31,10};
        const auto grid=WeatherGrid::download(region,batch,{});
        require(grid.fresh() && locations==63,"Bound the map weather batch");
        const auto v=grid.at({-.5/32,10./32});
        require(v && std::abs(v->temperature-15)<.001f && std::abs(v->clouds-.5f)<.001f &&
                std::abs(v->east)<.001f && v->north<-9.8f && std::abs(v->precipitation-4)<.001f,
                "Date-line interpolation must blend hourly precipitation, temperature, cloud fraction and ENU wind");
        require(!grid.at({.5,.4}),"Never copy weather onto a distant longitude");
        region.left=0;
        const auto shifted=WeatherGrid::download(region,batch,grid);
        require(shifted.fresh() && requests==2 && locations==7,"Pan reuses all but one weather column");
        const auto broken=WeatherGrid::download(region,[](auto&,auto& out){out="[{}]";return true;},{});
        require(!broken.fresh(),"Reject partial observations rather than showing clear skies");
        {
            const auto globe=CloudForecast::region({},true);
            const auto weather=WeatherGrid::download(globe,batch,{});
            const auto east=weather.at({1,.5}),west=weather.at({0,.5});
            require(weather.fresh() && locations==63 && east && west && east->clouds==west->clouds &&
                    weather.at({.5,0}) && weather.at({.5,1}),"Orbital forecast covers both poles and wraps at 180 degrees");
            CloudForecast forecast;
            const auto now=std::chrono::steady_clock::now();
            auto field=forecast.update(globe,batch,now);
            for(int i=0;i<500 && !field.grid.x;++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                field=forecast.update(globe,batch,now);
            }
            require(field.grid.x==9 && field.grid.w==0 && field.cover[0]==weather.samples.front().cloudCover &&
                    field.cover[62]==weather.samples.back().cloudCover &&
                    forecast.update(globe,batch,now+std::chrono::seconds(4)).grid.w==.5f,
                    "The worker publishes a packed forecast that fades in rather than popping");
            require(requests==4,"The forecast cache must not redownload on each rendered frame");
        }
        const int beforeMap=requests;

        Map map;
        const world::Geodetic site{47.5,19,0};
        map.toggle(site);
        Input input;
        const auto press=[&](int key) {
            input.pressed[key]=true;
            map.controls(input,{100,100},{},site);
            input.pressed[key]=false;
        };
        input.clicked[0]=true;
        map.controls(input,{1190,22},{},site);
        input.clicked[0]=false;
        require(!map.weather.enabled,"No weather button remains on the paper");
        press(GLFW_KEY_W);
        require(map.weather.enabled && map.following && map.weather.layer==MapWeather::Layer::clouds,
                "The weather toggle opens clouds without starting a drag");
        Canvas canvas;
        Frame frame(canvas,input);
        world::WeatherSample live;
        live.valid=true;
        live.cloudCover=.72f;
        live.temperature_C=26;
        live.windNorth_m_s=7;
        live.precipitation_mm_h=4;
        const auto draw=[&] {
            canvas.start(width,height);
            auto reading=map.weather.drawField(canvas,map.view,{640,400},map.view.center,live);
            require(!map.weather.enabled || std::ranges::any_of(canvas.vertices,[](const auto& v){return v.color.a==191;}),
                    "Every weather mode must draw the heatmap at 75 percent opacity");
            return reading;
        };
        const auto current=draw();
        require(current && current->clouds==live.cloudCover && !canvas.vertices.empty(),
                "Chart must preserve the live sky reading before the regional batch arrives");
        const auto cloudCount=canvas.vertices.size();
        const auto tint=[&] {
            for(const auto& v:canvas.vertices) if(v.color.a) return v.color.r;
            return static_cast<unsigned char>(0);
        };
        const auto cloudRed=tint();
        press(GLFW_KEY_2);
        const auto wind=draw();
        require(map.weather.layer==MapWeather::Layer::wind && wind && wind->north==7 &&
                canvas.vertices.size()>cloudCount,"Wind mode must add arrow geometry");
        press(GLFW_KEY_3);
        const auto temp=draw();
        require(map.weather.layer==MapWeather::Layer::temperature && temp && temp->temperature==26 &&
                tint()!=cloudRed,"Temperature uses its own heatmap");
        map.weather.fetch=[&,main=std::this_thread::get_id()](const auto& url,auto& out) {
            return std::this_thread::get_id()!=main && batch(url,out);
        };
        std::optional<Conditions> regional;
        for(int i=0;i<200 && !regional;++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            canvas.start(width,height);
            regional=map.weather.drawField(canvas,map.view,{100,400},map.view.center,live);
        }
        require(regional && regional->temperature<=20 && requests==beforeMap+1,
                "Regional readings must arrive off-thread without extending the local sample");
        require(draw()->temperature==26,"Loaded grid must still match simulation at the player");
        press(GLFW_KEY_4);
        const auto precip=draw();
        require(map.weather.layer==MapWeather::Layer::precipitation && precip &&
                precip->precipitation==4 && tint()!=cloudRed && requests==beforeMap+1,
                "Precipitation uses the live rate and the shared weather batch");
        press(GLFW_KEY_1);
        require(map.weather.layer==MapWeather::Layer::clouds,"1 returns to the cloud layer");
        press(GLFW_KEY_W);
        require(!map.weather.enabled && !draw() && canvas.vertices.empty(),"Disabled overlay emits no field");
    }

    void frameCounterTracksPresentations() {
        using namespace std::chrono_literals;
        GUI gui;
        auto& monitor = gui.frameMonitor;
        const auto start = performance::FrameMonitor::Clock::time_point{};
        // An exact ten-second window, including rates with fractional frame periods.
        const auto firstScale=[&](int fps,float target=40) {
            performance::AdaptiveRange range;
            for(int i=0;i<=fps*10;++i)
                range.presented(target,start+std::chrono::milliseconds(1000*i/fps));
            return range.quality();
        };
        require(std::abs(firstScale(39)-.998f)<.0001f && std::abs(firstScale(35)-.99f)<.0001f &&
                std::abs(firstScale(35,50)-.976f)<.0001f,"Scale cuts follow the relative FPS deficit");
        require(firstScale(40)==1 && firstScale(60)==1,"Both edges of the neutral band hold detail");
        require(std::abs(firstScale(75)-1.01f)<.0001f && std::abs(firstScale(90)-1.02f)<.0001f,
                "Faster recovery with more FPS headroom");
        require(std::abs(firstScale(5)-.95f)<.0001f && std::abs(firstScale(180)-1.025f)<.0001f,
                "Bound the response to extreme frame rates");

        require(view_settings::Scenery{}.minimumFps==70 &&
                firstScale(65,70)<1 && firstScale(70,70)==1 && firstScale(72,70)==1 &&
                firstScale(80,70)>1,"Adaptive scenery must recover only above the 70 FPS target");

        performance::AdaptiveRange adaptive;
        auto tick=start;
        adaptive.presented(40,tick);
        for(int i=1;i<200;++i) adaptive.presented(40,tick+=std::chrono::milliseconds(50));
        require(adaptive.quality()==1,"Wait for ten full seconds of presentation data");
        adaptive.presented(40,tick+=std::chrono::milliseconds(50));
        require(std::abs(adaptive.quality()-.96f)<.001f,"A 50 percent deficit reduces the scale by four percentage points");
        for(int i=0;i<249;++i) adaptive.presented(40,tick+=20ms);
        require(std::abs(adaptive.quality()-.96f)<.001f,"Hold LOD for five seconds between adjustments");
        adaptive.presented(40,tick+=20ms);
        require(std::abs(adaptive.quality()-.95f)<.001f,"At 15 s use the rolling ten seconds (35 FPS)");
        for(int i=0;i<250;++i) adaptive.presented(40,tick+=20ms);
        const auto recovered=adaptive.quality();
        for(int i=0;i<100;++i) adaptive.presented(40,tick+=std::chrono::milliseconds(20));
        require(adaptive.quality()==recovered,"Steady 50 FPS holds range");
        for(int i=0;i<1000;++i) adaptive.presented(40,tick+=std::chrono::milliseconds(10));
        require(adaptive.quality()>recovered && adaptive.quality()<=performance::AdaptiveRange::maxScale,
                "Sustained high FPS restores detail");
        for(int i=0;i<2000;++i) adaptive.presented(40,tick+=std::chrono::milliseconds(10));
        require(adaptive.quality()>1 && adaptive.quality()<=performance::AdaptiveRange::maxScale,
                "High FPS can exceed nominal ranges within the preloaded envelope");
        view_settings::Scenery ranges;
        ranges.quality=.2f;
        require(ranges.buildingTransition()==250 && ranges.treeTransition()==250 &&
                ranges.grassTransition()==200 && ranges.buildingReach()==28800 &&
                ranges.treeReach()==9600 && ranges.grassReach()==6000,
                "Low FPS shortens mesh distances without shrinking billboard coverage");
        ranges.quality=.75f;
        require(ranges.grassTransition()==225 && ranges.treeTransition()==250,
                "Only grass can switch to billboards between 200 and 250 m");
        ranges.quality=1;
        require(ranges.treeTransition()==300 && ranges.grassTransition()==300,
                "Normal tree and grass mesh distances stay unchanged");
        ranges.minimumMesh_m=0;
        ranges.treeMesh_m=50;
        require(ranges.treeTransition()==250,"Tree billboards cannot start below 250 m");
        ranges.trees_m=0;
        require(ranges.treeReach()==0,"Disabled vegetation stays off");
        require(!monitor.presented(start) && !monitor.presented(start), "First presentation only sets the baseline");
        for (int i = 1; i <= 20; ++i)
            require(!monitor.presented(start + i*20ms), "Do not poll memory or update the display every frame");
        monitor.debug = true;
        require(monitor.presented(start + 500ms), "Publish a half-second sample");
        const auto stats = monitor.stats();
        require(stats.fps == 42 && std::abs(stats.meanMs - 500./21) < 1e-6 && stats.worstMs == 100,
                "A slow frame must count for its full duration");
#if defined(_WIN32) || defined(__linux__) || defined(__APPLE__)
        require(stats.residentMiB && *stats.residentMiB > 0, "Expected current process RAM");
#endif
        for (int i = 1; i <= 25; ++i) monitor.presented(start + 500ms + i*20ms);
        require(monitor.stats().fps == 50 && monitor.stats().worstMs == 20 &&
                monitor.stats().peakSampledMiB >= stats.peakSampledMiB, "Keep peak RAM but reset frame timings");

        workshop_ui::Canvas canvas;
        canvas.start(1110, 800);
        workshop_ui::Input input;
        workshop_ui::Frame scope(canvas, input);
        gui.drawFrameStats();
        require(canvas.vertices.size() > 6, "The FPS readout must include text");
        for (const auto& v : canvas.vertices)
            require(v.position.x >= 880 && v.position.y < 18, "Counter must stay above the top-right controls");
    }

    void nestedFrameRestoresConsole() {
        using namespace workshop_ui;
        Canvas console, menu;
        console.start(width, height);
        menu.start(500, 300);
        Input controls, pointer;
        controls.seconds = 0.02f;
        pointer.seconds = 0.01f;
        Frame outer(console, controls);
        {
            Frame inner(menu, pointer);
            require(screenWidth() == 500 && frameTime() == pointer.seconds, "Menu must use its own frame");
        }
        require(screenWidth() == width && frameTime() == controls.seconds,
                "Leaving the menu must restore the console canvas and input");
    }

    void pickingMatchesMountedDrawing() {
        using namespace workshop_ui;
        const auto stand = test_stand::layout(SceneModel::v8);
        for (auto station : {workshop::Station::console, workshop::Station::desk, workshop::Station::radio}) {
            const auto surface = workshop::surface(station, stand, -2.0f);
            const auto transform = surface.canvasToWorld(width, height);
            const auto eye = Vector3Add(surface.center, Vector3Scale(surface.normal(), 8));
            for (const auto target : {Vector3{0, 0, 0}, Vector3{410, 640, 0}, Vector3{1350, 840, 0}}) {
                const auto world = Vector3Transform(target, transform);
                const auto ray = Vector3Normalize(Vector3Subtract(world, eye));
                const auto hit = surface.intersect(eye, ray, width, height);
                require(hit && std::abs(hit->x - target.x) < 0.01f && std::abs(hit->y - target.y) < 0.01f,
                        "Mounted controls must pick at their drawn coordinates, including drags past the edge");
            }
            require(!surface.intersect(eye, surface.normal(), width, height),
                    "Pointer rays that face away from the surface must miss");
        }
    }

    void schematicScissorClipsGeometry() {
        using namespace workshop_ui;
        Canvas canvas;
        Input input;
        canvas.start(100, 80);
        Frame frame(canvas, input);
        scissor(20, 30, 40, 20);
        rectangle({-40, 10, 130, 90}, WHITE);
        require(!canvas.vertices.empty() && canvas.vertices.size() % 3 == 0,
                "Visible schematic geometry must survive clipping as complete triangles");
        for (const auto& vertex : canvas.vertices) {
            const auto [x, y, z] = vertex.position;
            require(x >= 19.999f && x <= 60.001f && y >= 29.999f && y <= 50.001f,
                    "Schematic geometry must stay within its drawing area");
        }
        const auto before = canvas.vertices.size();
        rectangle({10, 55, 20, 10}, WHITE);
        require(canvas.vertices.size() == before, "An offscreen component must not emit vertices");
    }

    void stationSelectionUsesPhysicalFurniture() {
        const auto stand = test_stand::layout(SceneModel::v8);
        for (auto station : {workshop::Station::console, workshop::Station::desk, workshop::Station::radio}) {
            const auto surface = workshop::surface(station, stand, -2.0f);
            const auto back = Vector3Subtract(surface.boardCenter(), Vector3Scale(surface.normal(), 0.5f));
            const auto facing = surface.normal();
            const auto hit = workshop::stationHit(surface, back, facing);
            require(hit && std::abs(*hit - (0.5f - surface.boardHalfDepth)) < 0.01f,
                    "Clicking the back of a station must hit its physical board");
            const auto beyondEdge = Vector3Add(back, {surface.width, 0, 0});
            require(!workshop::stationHit(surface, beyondEdge, facing),
                    "Clicking past the side of the furniture must not switch cameras");
            const auto table = surface.tableCenter();
            const auto tableFront = Vector3Add(table, {0, -8, 0});
            require(workshop::stationHit(surface, tableFront, {0, 1, 0}).has_value(),
                    "Clicking the tabletop must also select its station");
        }
    }

    void floorDraggingUsesSharedWorkshopArea() {
        const auto hit = workshop::floorPoint({1, 2, 4}, {0.5f, -0.5f, -1}, 0);
        require(hit && hit->x == 3 && hit->y == 0, "Dragging must project the pointer onto the deck");
        require(!workshop::floorPoint({0, 0, 4}, {1, 0, 0}, 0) &&
                !workshop::floorPoint({0, 0, 4}, {0, 0, 1}, 0), "Parallel and skyward rays must not move equipment");
        constexpr auto model = SceneModel::v8;
        EngineLayout<float> block;
        block.shell.push_back(ShellPart<float>::box({2, 1, 3}, {1, 2, 1}));
        block.shell.push_back(ShellPart<float>::cylinder({3, 1, 3}, {5, 1, 3}, .5f, .5f));
        block.shell.push_back(ShellPart<float>::box({20, 0, 0}, {1, 1, 1}));
        block.shell.back().mount = ShellMount::starter;
        require(test_stand::blockCentre_m(block) == LayoutPoint<float>{3, 1, 3}, "Focus on the block envelope, not accessories");
        for (bool level : {false, true}) {
            const auto low = test_stand::smokeRake(model, 2.1f, 1.2f, level, 1, {.2f, -.3f});
            const auto high = test_stand::smokeRake(model, 2.1f, 2.2f, level, 1, {.2f, -.3f});
            for (int i = 0; i < low.count; ++i)
                require(low.nozzle(i)[0] == high.nozzle(i)[0] && std::abs(high.nozzle(i)[1] - low.nozzle(i)[1] - 1) < 1e-5f,
                        "Height must move every nozzle without lateral drift");
        }
        const auto base = test_stand::smokeRake(model, 2.1f, 1.35f, true, 1, {});
        const auto moved = test_stand::smokeRake(model, 2.1f, 1.35f, true, 1, {0.3f, 0.5f});
        require(std::abs(moved.x_m - base.x_m - 0.3f) < 1e-5f &&
                std::abs(moved.first_m[0] - base.first_m[0] - 0.5f) < 1e-5f &&
                moved.first_m[1] == base.first_m[1], "Dragging a horizontal rake must not change nozzle height");
        using namespace test_stand;
        for (auto engine : {SceneModel::v8, SceneModel::v12, SceneModel::singleTwoStroke}) {
            const float diameter = engine == SceneModel::v12 ? 3.4f : engine == model ? 2.1f : .45f;
            const auto limits = flowObstacleOffsetRange(engine, diameter);
            for (int i : {0, 1}) {
                const float far = i ? 100.f : -100.f;
                const auto feet = clampToWorkshop({far, far});
                const auto rake = smokeRake(engine, diameter, 0, true, 2.5f, {far, far});
                const auto post = smokeRake(engine, diameter, 1.35f, false, 1, {far, far});
                FlowObstaclePose pose;
                pose.offset_m = {limits[0][i], limits[1][i], 0};
                const auto centre = flowObstacle(engine, diameter, pose).centre_m;
                require(std::abs(centre[0] - feet[0]) < 1e-5f && std::abs(centre[1] - feet[1]) < 1e-5f &&
                        post.x_m == feet[0] && post.first_m[0] == feet[1] && rake.x_m == feet[0] &&
                        std::abs((rake.first_m[0] + rake.last_m[0]) / 2 - feet[1]) < 1e-5f,
                        "Engineer, obstacle and both rake orientations must share the same floor limits");
                require(i ? feet[0] > layout(engine).propellerHubX_m : feet[0] < layout(engine).deckX_m[0],
                        "Shared travel must reach ahead of the propeller and behind the stand");
            }
        }
    }

    void radioCableClearsStand() {
        for (auto model : {SceneModel::v8, SceneModel::v12, SceneModel::singleTwoStroke}) {
            const auto stand = test_stand::layout(model);
            const auto route = workshop::radioCableRoute(stand, -2.f);
            const auto cart = workshop::cartSpot(stand);
            require(route.front()[0] == workshop::surface(workshop::Station::radio, stand, -2.f).center.x /
                                            workshop::unit &&
                    route.back()[0] == cart[0] - .60f, "Radio pair must run from receiver to cart");
            // Both ends of every straight run must clear the same edge, including the insulation.
            constexpr float gap = .02f;
            for (std::size_t i = 1; i < route.size(); ++i) {
                const auto& a = route[i - 1];
                const auto& b = route[i];
                require(std::min(a[1], b[1]) > stand.deckHalfWidth_m + gap ||
                        std::max(a[0], b[0]) < stand.deckX_m[0] - gap,
                        "Radio cable must pass behind the benches and around the engine deck");
            }
        }
    }

    void workshopEquipmentAcrossEngines() {
        using namespace test_stand;
        for (const auto model : {SceneModel::v8, SceneModel::v12, SceneModel::singleTwoStroke}) {
            const float diameter = model == SceneModel::v12 ? 3.4f :
                model == SceneModel::v8 ? 2.1f : .45f;
            for (const bool level : {false, true}) {
                const auto reference = smokeRake(SceneModel::v8, 2.1f, .4f, level, 1.5f, {.3f, .45f});
                const auto rake = smokeRake(model, diameter, .4f, level, 1.5f, {.3f, .45f});
                require(rake.x_m == reference.x_m && rake.count == reference.count, "Rake must keep its position");
                for (int i = 0; i < rake.count; ++i) {
                    const auto a = rake.nozzle(i), b = reference.nozzle(i);
                    require(a[0] == b[0] && std::abs((a[1] - floorHeight_m(model, diameter)) -
                            (b[1] - floorHeight_m(SceneModel::v8, 2.1f))) < 1e-5f,
                            "Nozzles must retain their spacing and height above the workshop floor");
                }
            }
            const auto stand = layout(model);
            const auto area = movementArea;
            require(area.x_m[0] < stand.deckX_m[0] && area.y_m[1] > stand.deckHalfWidth_m &&
                    area.y_m[0] < -stand.deckHalfWidth_m, "Engineer must be able to leave the stand");
            auto engineer = makeEngineer(model, diameter, std::array<float, 2>{-3.f, 4.f});
            require(engineer.getFeet_m()[2] == floorHeight_m(model, diameter),
                    "Engineer must stand on the hangar floor beyond the deck");
        }
    }

    void fluidServiceUsesInstrumentPlates() {
        using namespace workshop_ui;
        Canvas canvas;
        canvas.start(width, height);
        Input pointer;
        pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = true;
        Frame frame(canvas, pointer);
        GUI gui;
        DashboardData data;
        data.hasCoolingSystem = data.hasLubricationSystem = true;
        data.oilTank = {.82, .012};
        data.coolantTank = {.64, 0};
        gui.update(data, 0);
        gui.draw(data, false);
        const auto click = [&](float x) {
            pointer.mouse = {x, 637};
            return gui.readInput(0, true, false, false, true);
        };
        auto oil = click(944);
        auto water = click(1160);
        require(oil.replenishOil && !oil.replenishCoolant && water.replenishCoolant && !water.replenishOil,
                "The two instrument plates must service independent tanks");
        data.oilTank = data.coolantTank = {};
        gui.draw(data, false);
        require(!click(944).replenishOil && !click(1160).replenishCoolant,
                "Full tanks must not retain stale refill targets");
    }

    void switchboardOwnsConsoleInputOnlyWhenOpen() {
        using namespace workshop_ui;
        Canvas canvas;
        canvas.start(width, height);
        Input pointer;
        pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = true;
        Frame frame(canvas, pointer);
        GUI gui;
        DashboardData data;
        data.electrics.emplace();
        gui.update(data, 0);
        const Vector2 electricButton{67, 64}, batteryTile{66, 193};
        const auto click = [&](Vector2 at, bool console) {
            pointer.mouse = at;
            return gui.readInput(0, false, !console, false, console);
        };
        click(electricButton, false);
        require(!click(batteryTile, true).toggleBatteryMaster, "The desk cannot open the console switchboard");
        click(electricButton, true);
        data.electrics->gridPower_W = 630.f;
        gui.draw(data, false);
        using Supply = ControlInput::SupplyControl;
        const Vector2 tapUp{600, 710};
        require(click({95, 710}, true).supplyControl == Supply::lamp, "Lamp belongs to the electric page");
        const auto up = click(tapUp, true);
        const auto down = click({360, 710}, true);
        require(up.supplyControl == Supply::tap && !up.decreaseSupply &&
                down.supplyControl == Supply::tap && down.decreaseSupply, "Tap arrows must adjust in opposite directions");
        require(click({900, 710}, true).supplyControl == Supply::diode &&
                click({1210, 710}, true).supplyControl == Supply::regulator, "Converter controls must be reachable");
        require(click(batteryTile, true).toggleBatteryMaster, "The open switchboard must route breaker clicks to the engine");
        require(!click(batteryTile, false).toggleBatteryMaster, "A console breaker is not active on the desk");
        click(electricButton, true);
        require(!click(batteryTile, true).toggleBatteryMaster, "Return must restore the instrument face and its input");
        require(click(tapUp, true).supplyControl == Supply::none, "Hidden supply controls cannot be clicked");
        click({143, 64}, true);
        gui.draw(data, false);
        pointer.escapeReserved = true;
        require(click({175,65},true).startProfile, "Plot page starts a performance run");
        require(!pointer.escapeReserved, "Run Profile must release Escape before leaving the input frame");
        data.capture = {0, 15, {}, "STARTING"};
        gui.update(data, 0);
        gui.draw(data, false);
        const auto cancel = click({175,65}, true);
        require(cancel.cancelProfile && !cancel.startProfile, "Active profile must offer cancellation, not restart");
        data.capture = {};
        performance::Archive archive("nonexistent-test-archive");
        archive.records.push_back({"BENCH", "TEST", 15, .8f, performance::grid({},1000,3000,true)});
        data.profiles = &archive;
        gui.update(data,0);
        click({300,65},true);
        gui.draw(data,false);
        click({95,105},true);
        click({width/2+221,105},true);
        gui.draw(data,false);
        require(click({160,65},true).profileStep == 1, "Browse older profiles");
        require(!click({width-70,65},true).deleteProfile, "Deletion must wait for confirmation");
        gui.draw(data,false);
        require(!click({width/2-60,height/2+20},true).deleteProfile, "Cancel deletion");
        click({width-70,65},true);
        require(click({width/2+60,height/2+20},true).deleteProfile, "Confirm deletion");
        click(electricButton, true);
        click(electricButton, true);
        require(!click(batteryTile, true).toggleBatteryMaster, "Return from plots must restore the instruments");
        click(electricButton, true);
        require(click(batteryTile, true).toggleBatteryMaster, "Electric must reopen after leaving plots");
    }

    void recorderFollowsSimulationTime() {
        using namespace workshop_ui;
        Canvas canvas;
        canvas.start(width, height);
        Input input;
        Frame frame(canvas, input);
        GUI gui;
        DashboardData data;
        data.engineBlockPose.emplace();
        data.exhaustPressureWave_kPa.assign(5000, 100.f);
        data.exhaustPressureWave_kPa[321] = 120.f;
        gui.update(data, 0);
        input.mouse = {143, 64};
        input.clicked[GLFW_MOUSE_BUTTON_LEFT] = input.buttons[GLFW_MOUSE_BUTTON_LEFT] = true;
        gui.readInput(0, false, false, false, true);
        const auto record = [&] {
            canvas.start(width, height);
            gui.update(data, .02f);
            gui.draw(data, false);
            std::vector<float> positions;
            for (const auto& vertex : canvas.vertices) {
                const auto p = vertex.position;
                require(std::isfinite(p.x) && std::isfinite(p.y), "Recorder geometry must be finite");
                if (p.y > 90) {
                    positions.push_back(p.x);
                    positions.push_back(p.y);
                }
            }
            return positions;
        };
        const auto initial = record();
        data.simulatedTime_s = 1;
        data.crankshaftRPM = 1200;
        const auto moving = record();
        data.paused = true;
        require(!moving.empty() && record() == moving, "Paper and pens must freeze with simulation time");
        data.paused = false;
        data.simulatedTime_s += .021;
        require(record() != moving, "Advancing time must feed paper even at constant speed");
        data.simulatedTime_s = 0;
        data.crankshaftRPM = 0;
        require(record() == initial, "Reset must discard the previous ink history");
    }

    void engineerDialogue() {
        using Dialogue = workshop::Dialogue;
        Dialogue line;
        line.atmosphere(62, -10);
        require(line.event() == Dialogue::Event::thinAir, "Low pressure warning");
        line.dismiss();
        line.atmosphere(62, -10);
        require(line.event() == Dialogue::Event::freezing, "Cold warning after pressure");
        line.dismiss();
        line.atmosphere(101, 42);
        require(line.event() == Dialogue::Event::heat, "Heat warning");
        line.dismiss();
        line.trigger(Dialogue::Event::welcome);
        line.advance(.1f);
        require(line.shown().first == "Welc" && line.shown().second.empty(), "Welcome must reveal letters over time");
        const auto cue = line.speech();
        require(cue.letter && cue.serial, "Revealed letters must start the voice");
        DialogueVoice voice(24000);
        voice.setCue(cue);
        float peak = 0;
        for (int i = 0; i < 2200; ++i) {
            voice.setCue(cue);
            peak = std::max(peak, std::abs(voice.sample()));
        }
        require(peak > .04f && peak < .2f && voice.sample() == 0, "One serial must produce one short voiced note");
        line.finish();
        require(line.complete() && !line.shown().second.empty() && !line.speech().letter,
                "Reveal should show the rest immediately without a burst of voice sounds");
        line.finish();
        require(!line.active(), "Second press must dismiss");
        const auto blow = [&](int steps, float speed, bool loaded = true) {
            for (int i = 0; i < steps; ++i) {
                line.wind(.1f, speed, loaded);
                line.advance(.1f);
            }
        };
        blow(60, 25, false);
        blow(60, 2);
        blow(4, 25);
        blow(20, 2);
        require(!line.active() && line.speech().serial == cue.serial, "No reaction to throttle, idle air or brief spikes alone");
        blow(11, 10);
        require(line.active() && line.event() == Dialogue::Event::gust, "Sustained local flow must trigger a reaction");
        line.dismiss();
        blow(45, 20);
        require(!line.active(), "Dismissing a line must not bypass the cooldown");
        blow(50, 20);
        require(line.active() && line.event() == Dialogue::Event::gale, "Stronger wind needs a distinct reaction");
        blow(130, 20);
        require(line.active() && line.event() == Dialogue::Event::sustained, "Long exposure must not repeat the same line");
        blow(130, 20);
        require(!line.active(), "Reactions should finish automatically in steady wind");
        blow(21, 0);
        require(line.active() && line.event() == Dialogue::Event::easing, "Calm after a gale should rearm wind dialogue");
        line.resetWind();
        require(!line.active(), "A disabled engineer must not keep speaking about wind");
    }

    void componentDialogue() {
        using namespace engine_editor;
        using workshop::componentComment;
        using Event = workshop::Dialogue::Event;
        EngineLayout<float> custom;
        auto& c = custom.cylinders.emplace_back();
        c.number = 71;
        c.bore_m = .0825f;
        c.stroke_m = .064f;
        custom.valves.emplace_back().maxLift_m = .007f;
        custom.valves.emplace_back().exhaust = true;
        custom.pipes.emplace_back().role = PipeRole::oil;
        custom.pipes.emplace_back().role = PipeRole::exhaust;
        custom.shafts.emplace_back().role = ShaftRole::accessory;
        custom.bearings.emplace_back();
        custom.vessels.emplace_back().role = VesselRole::headerTank;
        custom.gears.emplace_back().teeth = 43;
        custom.starter.emplace();
        custom.reductionGear.emplace();
        custom.supercharger.emplace();
        custom.governor.emplace();
        custom.electricDevices.emplace_back().role = ElectricDeviceRole::primingPump;
        custom.wires.emplace_back();

        for (auto kind : partKinds) {
            require(count(custom, kind) > 0, "Test layout needs every selectable part kind");
            for (std::size_t i = 0; i < count(custom, kind); ++i) {
                const auto words = componentComment(custom, {kind, i});
                require(!words.first.empty() && !words.second.empty(), "Every component needs a comment");
                require(workshop_ui::textWidth(words.first.c_str(), 22) <= 710 &&
                        workshop_ui::textWidth(words.second.c_str(), 22) <= 710, "Comment must fit the dialogue panel");
            }
            require(componentComment(custom, {kind, count(custom, kind)}).first.empty(), "Ignore stale picks");
        }
        require(componentComment(custom, {}).first.empty(), "Empty space is not a part");
        require(componentComment(custom, {PartKind::valve, 0}).first.contains("intake") &&
                componentComment(custom, {PartKind::valve, 1}).first.contains("exhaust") &&
                componentComment(custom, {PartKind::electricDevice, 0}).first.contains("oil priming"),
                "Describe the selected role, not just the broad part kind");
        std::swap(custom.pipes[0], custom.pipes[1]);
        require(componentComment(custom, {PartKind::pipe, 1}).first.contains("oil line"),
                "Reordering custom plumbing must not change its meaning");

        workshop::Dialogue line;
        line.trigger(Event::inspection, componentComment(custom, {PartKind::cylinder, 0}));
        custom.cylinders.clear();
        line.resetWind();
        line.advance(.1f);
        require(line.active() && !line.complete() && line.speech().letter, "Inspection speaks without CFD");
        line.finish();
        require(line.shown().first.contains("71") && line.shown().second.contains("82.5 mm") &&
                line.shown().second.contains("64 mm"), "Use this cylinder's stamp and dimensions");
        line.trigger(Event::inspection, componentComment(custom, {PartKind::gear, 0}));
        require(line.shown().first.empty(), "A different part starts a fresh line");
        line.finish();
        require(line.shown().first.contains("43"), "Use the actual gear tooth count");
        line.endInspection();
        require(!line.active(), "Leaving X-ray closes the comment");
        line.trigger(Event::heat);
        line.endInspection();
        require(line.active(), "Clearing a selection must not dismiss other events");
    }

    void xrayShutterBudget() {
        const auto standard = shutter::samples(30000, 0);
        const auto mixed = shutter::samples(30000, 70000);
        const auto heavy = shutter::samples(30000, 300000);
        const auto slow = shutter::samples(0, 70000);
        require(standard.rotor == 256 && !standard.internals && mixed.rotor == 120 && heavy.rotor == 48,
                "Propeller must retain the original vertex budget and sample limits");
        require(mixed.internals == 12 && heavy.internals == 12 && slow.internals == 12 && !slow.rotor,
                "X-ray internals need a separate budget even when blades use opaque depth");
        require(slow.exposureGrid == shutter::samples(30000, 40000).exposureGrid,
                "Resolving the rotor must not stretch the shutter span for the same moving vertex count");
        require(shutter::internalHalfWidth(.001f) * .8f > 1.f / (slow.internals - 1) &&
                shutter::internalHalfWidth(.25f) == .25f,
                "Narrow shutter windows must not miss the coarser internal poses");
    }

    void slowBladesOccludeSmoke() {
        view_settings::Camera shutter;
        const float width = bladeSection(BladeType::standard, .75f).chordFraction / .75f;
        require(shutter.resolvesBlade(0, width) && shutter.resolvesBlade(10, width) && shutter.resolvesBlade(-10, width),
                "Stationary and slowly turning blades must write scene depth in either direction");
        require(!shutter.resolvesBlade(150, width), "Fast blades must retain motion blur");
        shutter.exposure_s = 0;
        require(!shutter.resolvesBlade(150, width), "Rolling shutter alone can still bend fast blades");
        shutter.readout_s = 0;
        require(shutter.resolvesBlade(150, width), "An instantaneous shutter must always draw solid blades");
    }

    void audioMenuOwnsPlaybackControls() {
        using namespace workshop_ui;
        Canvas canvas;
        Input pointer;
        canvas.start(width, height);
        Frame frame(canvas, pointer);
        GUI gui;
        DashboardData data;
        data.viewSettings.emplace();
        data.editor.emplace();
        gui.update(data, 0);
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::audio);
        const auto click = [&](int row, float x) {
            pointer.mouse = {x, 280.f + 28 * row};
            pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = true;
            ControlInput input;
            require(gui.readWorkshopMenus(input), "Audio controls must capture the pointer above the stations");
            pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = false;
            ControlInput released;
            gui.readWorkshopMenus(released);
            return input;
        };
        const auto volume = click(0, 971).volumePosition;
        require(volume && std::abs(*volume - .5f) < .02f, "Audio slider must set master volume");
        const auto ambient = click(1, 971);
        require(ambient.ambiencePosition && std::abs(*ambient.ambiencePosition - .5f) < .02f && !ambient.volumePosition,
                "Ambience must adjust the workshop and harbor without changing master volume");
        require(click(2, 960).toggleMute && click(3, 960).toggleTipVortexSound && click(4, 960).togglePropwashSound,
                "The Audio window must own the mute and propeller switches");
        require(click(5, 930).audioBufferChange == -1 && click(6, 1090).audioSampleRateChange == 1,
                "Audio steppers must route buffer and sample-rate changes");
        const auto source = click(7, 960);
        require(source.toggleLiveRadio && source.switchClicked && !data.audio.liveRadio,
                "The radio source switch must opt into live reception independently of mute");
        data.audio.liveRadio = true;
        gui.update(data, 0);
        require(click(8, 971).radioLatitude && click(9, 971).radioLongitude,
                "Live radio must expose both receiver coordinates");
        gui.drawWorkshopMenus(data);
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::world);
        pointer.mouse={881,190+28*15};
        pointer.buttons[GLFW_MOUSE_BUTTON_LEFT]=pointer.clicked[GLFW_MOUSE_BUTTON_LEFT]=true;
        ControlInput fps,release;
        require(gui.readWorkshopMenus(fps) && fps.viewSettings &&
                std::abs(fps.viewSettings->scenery.minimumFps-42)<2,
                "World keeps only the FPS slider after the workshop controls");
        pointer.buttons[GLFW_MOUSE_BUTTON_LEFT]=pointer.clicked[GLFW_MOUSE_BUTTON_LEFT]=false;
        gui.readWorkshopMenus(release);
        data.world.freeCamera=true;
        gui.update(data,0);
        for (int row : {1,13,14,0}) {
            pointer.mouse={881.f,190.f+28*row};
            pointer.buttons[GLFW_MOUSE_BUTTON_LEFT]=pointer.clicked[GLFW_MOUSE_BUTTON_LEFT]=true;
            ControlInput action;
            gui.readWorkshopMenus(action);
            require(!action.showWorkshops && !action.workshopLocationChange && !action.planetViewToggle &&
                    (!action.viewSettings || action.viewSettings->scenery==data.viewSettings->scenery) &&
                    action.openPlaceSearch==(row==0),
                    "Free flight keeps place search but hides workshop destinations and their hit targets");
            pointer.buttons[GLFW_MOUSE_BUTTON_LEFT]=pointer.clicked[GLFW_MOUSE_BUTTON_LEFT]=false;
            ControlInput release;
            gui.readWorkshopMenus(release);
        }
        data.world.freeCamera=false;
        gui.update(data,0);
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::camera);
        require(!gui.workshopMenuOpen(GUI::WorkshopMenu::audio), "Another menu must close Audio");
        gui.toggleWorkshopMenu(GUI::WorkshopMenu::atmosphere);
        pointer.mouse = {941,310};
        pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = true;
        ControlInput air;
        require(gui.readWorkshopMenus(air) && air.atmosphere && air.atmosphere->pressure_kPa < 70 &&
                air.atmosphere->temperature_C < 0, "Altitude slider sets both pressure and temperature");
        gui.drawWorkshopMenus(data);
    }

    void draftingDeskUsesSpaceBelowProperties() {
        using namespace workshop_ui;
        Canvas canvas;
        Input pointer;
        canvas.start(width, height);
        Frame frame(canvas, pointer);
        GUI gui;
        SceneState<float> scene;
        scene.layout = std::make_shared<EngineLayout<float>>();
        DashboardData data;
        data.viewSettings.emplace();
        data.editor.emplace();
        data.schematicScene = &scene;
        gui.update(data, 0);
        gui.draw(data, true);
        pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = true;
        pointer.mouse = {1140, 720};
        require(gui.readInput(0, false, true, true).schematicSelection.has_value(),
                "The exposed right side must accept drawing clicks");
    }

    void mechanicalGovernor() {
        Propeller<float> hub({.diameter_m = 2.1f});
        hub.setCommandedPitchOffset_rad(.2f);
        hub.advance(1);
        require(hub.getPitchOffset_rad() == 0 && hub.ramFlow_m3_s() == 0,
                "Manual control must not move stopped blades");
        hub.setPitchMode(PropellerPitchMode::constantSpeed);
        hub.setGovernorSpeed_rad_s(70);
        hub.setGovernorSupply(.001f);
        hub.advance(.1f);
        require(hub.getPitchOffset_rad() == 0, "Priming oil alone must not power a stationary governor");
        hub.calculateLoads(120);
        hub.setGovernorSupply(0.f);
        hub.advance(.1f);
        require(hub.getPitchOffset_rad() == 0, "No actuator motion with a starved gallery");
        hub.setGovernorSupply(.001f);
        hub.advance(.1f);
        require(hub.getPitchOffset_rad() > 0 && hub.governorTorque_Nm() > 0,
                "A powered governor must move the blades and load the shaft");
        const auto angle = hub.getPitchOffset_rad();
        hub.calculateLoads(0);
        hub.advance(.1f);
        require(hub.getPitchOffset_rad() == angle, "Loss of shaft drive must hold the actual blade angle");
    }

    void smoothStationChanges() {
        workshop::FlightSpeed speed;
        require(speed.effective(true,false)==175,"Shift still boosts low flight speeds");
        speed.scroll(40);
        require(speed.effective(false,false)>10000 && speed.effective(true,false)==100000,
                "Only the boosted speed is capped partway through the flight range");
        speed.scroll(10);
        require(speed.effective(false,false)==100000 && speed.effective(true,false)==100000 &&
                speed.effective(false,true)==25000,"Cap boosted and normal flight at 100000 m/s");
        speed.scroll(-80);
        require(speed.effective(false,false)==3,"Keep the slow end of the flight speed range");
        workshop::ChaseCamera chase{9.4f};
        chase.advance(.016f,8,true,{210,80},-1);
        const auto orbit=chase.yaw, pitch=chase.pitch, zoom=chase.zoom;
        require(orbit!=0 && std::abs(zoom-9.4f*std::exp(.1f))<.001f,
                "Right drag should preserve the wheel response");
        for(float speed:{0.f,-10.f,1.f,5.f/3.6f}) {
            chase.advance(.75f,8,false,{},0);
            chase.advance(2,speed,false,{},0);
            require(chase.yaw==orbit && chase.pitch==pitch,
                    "Stopping, reversing or slowing to 5 km/h must reset the continuous forward interval");
        }
        chase.advance(.8f,8,false,{},0);
        chase.advance(.5f,8,true,{},0);
        chase.advance(1,8,false,{},0);
        require(chase.yaw==orbit && chase.pitch==pitch,"Releasing orbit needs a fresh second of forward travel");
        chase.advance(.1f,8,false,{},0);
        require(std::abs(chase.yaw-orbit*std::exp(-.3f))<1e-5f,"Ease back only after the threshold");
        const auto partial=chase.yaw;
        chase.advance(.1f,-8,false,{},0);
        chase.advance(.75f,8,false,{},0);
        require(chase.yaw==partial,"Reversing interrupts an ongoing recenter");
        chase.advance(.5f,8,false,{},0);
        require(std::abs(chase.yaw-partial*std::exp(-.75f))<1e-5f,"Only ease for time past one second");
        for(int i=0;i<300;++i) chase.advance(.016f,8,false,{},0);
        const auto arm=chase.arm(1.57079633f);
        require(std::abs(arm.x)<.001f && arm.y<-.9f && arm.z-chase.focusLift()<.2f && chase.zoom==zoom,
                "Chase camera must face ahead from behind without resetting zoom");
        chase.advance(.016f,0,false,{},-40);
        require(chase.zoom==40,"Extended chase zoom limit");
        const auto hall=hangar::hall(SceneModel::v8,2.1f);
        const auto distance=[&](float x,float y,float height) {
            return workshop::hangarSurfaceDistance(hall,{x,y,hall.floor_m+height});
        };
        for(float end:{hall.aft_m,hall.fore_m}) {
            for(float offset:{-1.f,0.f,1.f})
                require(distance(end+offset,0,2)>1.5f,"Leave the open doorway visible during fly-through");
            require(distance(end,0,hall.eaves_m+1)<.01f,"Mask the gable above an open doorway");
        }
        for(float side:{-1.f,1.f}) {
            const float y=side*hall.halfWidth_m*.5f;
            require(distance(0,side*hall.halfWidth_m,2)<.01f &&
                    distance(0,y,hall.roofHeight_m(y))<.01f,"Mask side wall and curved roof crossings");
            require(std::abs(distance(0,y,hall.roofHeight_m(y)+side)-1)<.01f,
                    "Fade on both sides of the roof");
        }
        workshop::CameraMotion motion;
        const workshop::CameraPose a{{5,0,1},{0,0,1}}, b{{-5,0,1},{0,0,1}};
        motion.advance(a, 0);
        motion.redirect();
        auto pose = motion.advance(b, .016f);
        require(motion.moving() && Vector3Distance(a.eye, pose.eye) < .1f, "No camera cut on station selection");
        for (int i = 0; i < 19; ++i) pose = motion.advance(b, .016f);
        require(std::abs(pose.eye.y) > 4.9f && Vector3Distance(pose.eye, pose.focus) > 4.9f,
                "An opposite-facing transition must orbit, not pass through the target");
        motion.redirect();
        const auto next = motion.advance(a, .016f);
        require(Vector3Distance(next.eye, pose.eye) < .1f, "Retarget in flight from the displayed pose");
        for (int i = 0; i < 70; ++i) motion.advance(a, .016f);
        require(!motion.moving() && Vector3Distance(motion.listener().eye, a.eye) < .001f,
                "Camera and listener must converge");
        motion.advance(b, .016f);
        require(Vector3Distance(motion.listener().eye, a.eye) < 4 &&
                Vector3Distance(motion.listener().eye, motion.listener().focus) > 4,
                "Rapid orbit input must not teleport the listener or collapse its orientation");

        workshop::CameraMotion transfer;
        const workshop::CameraPose stand{{-12,3,2},{0,0,0}}, quay{{112,-27,4},{98,-2,-7}};
        auto last = transfer.advance(stand, 0);
        for (auto goal : {quay, stand}) {
            using Focus = workshop::CameraMotion::Focus;
            transfer.redirect(2.2f, 7.f, goal.eye.x > 0 ? Focus::arrival : Focus::departure);
            for (int i = 1; i <= 180; ++i) {
                const auto view = transfer.advance(goal, 1.f/60);
                const auto ears = transfer.listener();
                require(Vector3Distance(ears.eye, last.eye) < 3 && Vector3Distance(ears.eye, ears.focus) > 1,
                        "The listener must travel continuously between the launch and the stand");
                if (i == 66)
                    require(transfer.moving() && view.eye.z > 7 && view.focus.x > 90 && ears.eye.x > 10 && ears.eye.x < 100,
                            "The transfer should clear the stand with the listener in flight");
                last = ears;
            }
            require(!transfer.moving() && Vector3Distance(last.eye, goal.eye) < .001f,
                    "The listener must settle at both ends of a boat transfer");
        }
    }

    void governorInterlocks() {
        using namespace workshop_ui;
        Canvas canvas;
        canvas.start(width, height);
        Input pointer;
        pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = true;
        Frame frame(canvas, pointer);
        GUI gui;
        DashboardData data;
        const auto press = [&](float x) {
            gui.update(data, 0);
            pointer.mouse = {x, 578};
            return gui.readInput(0, false, false, false, true);
        };
        require(!press(58).toggleGovernor, "Fixed hubs have no governor");
        data.propellerPitch.emplace();
        data.propellerPitch->governorRPM = 2850;
        require(press(58).toggleGovernor && press(262).pitchChange_deg < 0 && press(361).pitchChange_deg > 0
                && press(220).governorRPMChange == 0, "Only manual pitch buttons should operate");
        data.propellerPitch->governorEnabled = true;
        require(press(58).toggleGovernor && press(121).governorRPMChange == -10 && press(220).governorRPMChange == 10
                && press(262).pitchChange_deg == 0 && press(361).pitchChange_deg == 0,
                "The governor must interlock the pitch buttons");
    }

    void deskControlsAndDrawing() {
        using namespace workshop_ui;
        GUI gui;
        gui.restoreDrawing("Test", {});  // performed outside a UI Frame on load
        Canvas canvas;
        Input pointer;
        canvas.start(width, height);
        Frame frame(canvas, pointer);
        SceneState<float> scene;
        auto layout = std::make_shared<EngineLayout<float>>();
        layout->shafts.push_back({ShaftRole::crankshaft});
        layout->shafts.push_back({ShaftRole::propeller});
        scene.layout = layout;
        DashboardData data;
        data.engineName = "Test";
        data.viewSettings.emplace();
        data.editor.emplace();
        data.propellerDesign = PropellerParameters<float>{.diameter_m = 2.1f};
        data.schematicScene = &scene;
        const auto graph = engine_schematic::makeGraph(scene);
        gui.restoreDrawing("Test", {{graph.nodes.at(0), engine_schematic::Point{30, 50}, {}},
                                    {graph.nodes.at(1), engine_schematic::Point{1600, 50}, {}}});
        gui.update(data, 0);
        gui.draw(data, true);
        const auto read = [&] { return gui.readInput(0, false, true, true, false); };
        const auto click = [&](float x, float y, int button = GLFW_MOUSE_BUTTON_LEFT) {
            pointer.mouse = {x, y};
            pointer.buttons[button] = pointer.clicked[button] = true;
            const auto action = read();
            pointer.buttons[button] = pointer.clicked[button] = false;
            read();
            return action;
        };
        require(click(57, 32).engineChange == -1 && click(347, 32).engineChange == 1,
                "The desk must offer both engine selector arrows");
        pointer.mouse = {347, 32};
        pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = true;
        require(gui.readInput(0, false, false, false, true).engineChange == 0,
                "The console nameplate must not switch engines");
        pointer.clicked[GLFW_MOUSE_BUTTON_LEFT] = pointer.buttons[GLFW_MOUSE_BUTTON_LEFT] = false;
        pointer.pressed[GLFW_KEY_E] = true;
        require(gui.readInput(0, false, false, false, true).engineChange == 0 && read().engineChange == 1,
                "Only the desk may cycle engines with E");
        pointer.keys[GLFW_KEY_LEFT_SHIFT] = true;
        require(read().engineChange == -1, "Shift+E must select the previous design on the desk");
        pointer = {};
        require(!click(1160, 138).historyStep && !click(1230, 138).historyStep, "No history on a fresh desk");
        data.canUndo = data.canRedo = true;
        gui.update(data, 0);
        require(click(1100, 138).deleteSelection && click(1160, 138).historyStep == -1 &&
                click(1230, 138).historyStep == 1, "Desk delete, undo and redo must be reachable");
        pointer.keys[GLFW_KEY_LEFT_CONTROL] = pointer.pressed[GLFW_KEY_Z] = true;
        require(read().historyStep == -1, "Ctrl+Z undoes an edit");
        pointer.keys[GLFW_KEY_LEFT_SHIFT] = true;
        require(read().historyStep == 1, "Ctrl+Shift+Z redoes an edit");
        pointer = {};
        require(click(805, 138).saveEngine && click(966, 138).loadEngine, "Desk file buttons");
        click(669, 138);
        gui.draw(data, true);
        require(click(1200, 607).switchClicked, "Variable hub must offer a governor ceiling");
        require(!click(900, 650).applyPropeller, "Cancel must discard a governor edit");
        click(669, 138);
        gui.draw(data, true);
        click(1200, 607);
        pointer.keys[GLFW_KEY_LEFT_SHIFT] = true;
        click(890, 607);
        pointer.keys[GLFW_KEY_LEFT_SHIFT] = false;
        const auto limit = click(1120, 650);
        require(limit.applyPropeller && limit.appliedGovernorMaximum_rpm == 5090,
                "Desk must apply coarse and fine governor changes, excluding cancelled edits");
        for (bool variable : {true, false}) {
            click(669, 138);
            if (!variable) click(1200, 409);
            // Wrap backwards from ogive or advance through rounded and tapered.
            if (variable) click(890, 475);
            else for (int i = 0; i < 3; ++i) click(1200, 475);
            gui.draw(data, true);
            const auto bare = click(1120, 650).applyPropeller;
            require(bare && bare->spinner == SpinnerShape::none && bare->variablePitch == variable,
                    "Removing the spinner must preserve the selected hub control");
        }
        click(669, 138);
        click(890, 277);
        click(890, 277); // NACA
        click(890, 277); // VE-7 D'
        click(1200, 409);
        click(1020, 601);
        const auto sockets = click(1120, 650).applyPropeller;
        require(sockets && sockets->material == BladeMaterial::wood && sockets->socketedWood &&
                !sockets->hubGeometry().integralWood && !sockets->variablePitch, "Separate fixed wooden blades");
        click(669, 138);
        click(890, 277); // water screw
        click(890, 277); // NACA drawing
        click(1200, 211);
        click(1200, 409);
        click(890, 475);
        gui.draw(data, true);
        click(707, 142);
        const auto reference = click(1120, 650).applyPropeller;
        require(reference && reference->bladeType == BladeType::naca10 && reference->bladeCount == 4 &&
                reference->material == BladeMaterial::dural && std::abs(reference->diameter_m - 3.048f) < .0001f &&
                !reference->variablePitch && reference->spinner == SpinnerShape::none, "Interchangeable drawing and hub");
        click(669, 138);
        gui.draw(data, true);
        for (int i = 0; i < 6; ++i) require(click(1200, 211.f + 66*i).switchClicked, "Propeller stepper");
        require(!click(1200, 607).switchClicked, "Fixed pitch must hide the governor limit");
        require(click(805, 711).switchClicked, "Material selector must respond");
        const auto appliedInput = click(1120, 650);
        require(std::abs(appliedInput.appliedRatio - 1.05f) < .001f, "Desk adjusts the reduction");
        auto applied = appliedInput.applyPropeller;
        require(applied && applied->bladeCount == 4 && applied->spinner == SpinnerShape::rounded
                && applied->bladeType == BladeType::paddle && applied->material == BladeMaterial::composite && !applied->variablePitch
                && applied->pitchToDiameter > .8f, "All five propeller controls must reach the simulation");
        gui.draw(data, true);
        data.independentIgnition = true;
        gui.update(data,0);
        gui.draw(data,true);
        click(669,138);
        click(890,277);
        click(1200,722);
        gui.draw(data,true);
        const auto launch = click(707,142);
        require(launch.fitToBoat && launch.applyPropeller && launch.applyPropeller->bladeType == BladeType::marine &&
                std::abs(launch.appliedHubX_m-1.91f)<.0001f, "Fit marine drive with edited shaft");
        gui.draw(data,true);
        require(click(80, 236).schematicSelection == graph.nodes[0].part, "Left click selects");
        click(80, 236);
        require(pointer.escapeReserved, "Double click must begin editing");
        pointer.characters = {'F', 'A', 'N'};
        pointer.pressed[GLFW_KEY_ENTER] = true;
        const auto renamed = read();
        require(renamed.drawingBefore && renamed.drawingBefore->front().label.empty(), "Remember the old label");
        pointer.pressed[GLFW_KEY_ENTER] = false;
        require(gui.drawing().front().label == "FAN" && !pointer.escapeReserved, "Rename should persist");
        pointer.buttons[GLFW_MOUSE_BUTTON_RIGHT] = pointer.clicked[GLFW_MOUSE_BUTTON_RIGHT] = true;
        require(!read().schematicSelection && !pointer.escapeReserved, "Right press must not select or rename");
        pointer.clicked[GLFW_MOUSE_BUTTON_RIGHT] = false;
        pointer.delta = {-150, 0};
        read();
        pointer.buttons[GLFW_MOUSE_BUTTON_RIGHT] = false;
        pointer.delta = {};
        read();
        require(click(80, 236).schematicSelection == engine_editor::PartRef{}, "Right drag must pan the drawing");
    }

    void radioReceptionRespondsToTuningAndSupply() {
        using namespace workshop_radio;
        spatial::Listener listener;
        listener.eye=listener.radio={30,10,1};
        require(listener.radioReach()==1,"Nearby radio should keep its local gain");
        listener.eye[0]+=70;
        require(listener.radioReach()>0 && listener.radioReach()<1,"Radio must fade with camera distance");
        listener.eye[2]+=130;
        require(listener.radioReach()==0,"Distant listeners must not hear the radio, including in flight");
        const auto tuned = reception(950);
        const auto nearby = reception(965);
        require(reception(97500, true).strength == 1 && reception(950, true).strength == 0 &&
                reception(97500, false).strength == 0, "AM and FM playlists must be separate");
        require(tuned.strength == 1 && tuned.station == nearby.station && nearby.strength > 0 && nearby.strength < 1
                && reception(1100).strength == 0, "The AM dial must model full, partial and out-of-band reception");
        const auto rms = [](float strength, float supply) {
            Receiver receiver;
            float sum = 0;
            for (unsigned i = 0; i < Receiver::sampleRate; ++i) {
                const auto signal = receiver.process(0, strength, supply);
                if (i >= Receiver::sampleRate / 2) sum += signal * signal;
            }
            return std::sqrt(sum / (Receiver::sampleRate / 2));
        };
        const auto clean = rms(tuned.strength, 1);
        require(rms(tuned.strength, 0) == 0 && clean > 0 && clean < rms(nearby.strength, 1)
                && clean < rms(tuned.strength, 0.75f),
                "Noise must remain at perfect tuning, rise with detuning or voltage sag, and vanish with no power");
        const auto tone = [](float strength, float frequency) {
            Receiver receiver;
            float inPhase = 0, quadrature = 0;
            for (unsigned i = 0; i < Receiver::sampleRate; ++i) {
                const float phase = float(i) * 2 * PI * frequency / Receiver::sampleRate;
                const float output = receiver.process(0.5f * std::sin(phase), strength, 1);
                if (i >= Receiver::sampleRate / 2) {
                    inPhase += output * std::sin(phase);
                    quadrature += output * std::cos(phase);
                }
            }
            return 4 * std::hypot(inPhase, quadrature) / Receiver::sampleRate;
        };
        const auto centered = tone(tuned.strength, 600);
        const auto detuned = tone(nearby.strength, 600);
        require(centered > detuned && detuned > 0.02f && centered > 1.5f * tone(tuned.strength, 8000),
                "Nearby stations must carry music, and the AM filter must remove treble even on station");
    }
}

int main() {
    try {
        catalogSky();
        railwayMap();
        trainInspection();
        {
            std::ifstream input(ENGINE_SKY_DIR "/lroc_color_2k.jpg", std::ios::binary);
            const std::vector<unsigned char> bytes(std::istreambuf_iterator<char>{input}, {});
            auto image = media::decodeImage(bytes);
            require(image.pixels && image.width==image.height*2 && image.width>=2048,
                    "Sky maps must decode as equirectangular textures");
        }
        pocketCompass();
        noticeBoard();
        rotatingInventory();
        inventoryShortcuts();
        foldingMap();
        navigationChart();
        chartWeather();
        worldSearch();
        worldTimeControls();
        workshopDestinations();
        frameCounterTracksPresentations();
        nestedFrameRestoresConsole();
        pickingMatchesMountedDrawing();
        schematicScissorClipsGeometry();
        stationSelectionUsesPhysicalFurniture();
        floorDraggingUsesSharedWorkshopArea();
        radioReceptionRespondsToTuningAndSupply();
        radioCableClearsStand();
        workshopEquipmentAcrossEngines();
        fluidServiceUsesInstrumentPlates();
        switchboardOwnsConsoleInputOnlyWhenOpen();
        recorderFollowsSimulationTime();
        engineerDialogue();
        componentDialogue();
        xrayShutterBudget();
        slowBladesOccludeSmoke();
        audioMenuOwnsPlaybackControls();
        draftingDeskUsesSpaceBelowProperties();
        mechanicalGovernor();
        smoothStationChanges();
        governorInterlocks();
        deskControlsAndDrawing();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
