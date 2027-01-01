#include "render/inventory_book.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace SimulatorSandbox;

namespace {
using namespace scripture;
namespace fs=std::filesystem;
void check(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}

// Full record count and end points, without network dependence in CI.
std::string fixture() {
    std::string csv="Book,Chapter,Verse,Text\r\n";
    for(int book=0;book<65;++book) {
        const auto name=book ? "Book "+std::to_string(book) : "Genesis";
        const int count=book==0 ? editions[0].rows-64*472-22*21 : 472;
        for(int i=1;i<=count;++i) {
            csv+=name+",1,"+std::to_string(i)+",";
            if(!book && i==1) csv+="\"A word, a \"\"quotation\"\".\"";
            else if(!book && i==2) csv+="Kezdetben teremt\xc3\xa9";
            else if(!book && i==3) csv+="wordless";
            else csv+="Text";
            csv+="\r\n";
        }
    }
    for(int c=1;c<=22;++c) for(int v=1;v<=21;++v)
        csv+="Revelation of John,"+std::to_string(c)+","+std::to_string(v)+",Text\r\n";
    return csv;
}

void binding() {
    inventory::Carousel ring;
    ring.open=true;
    workshop_ui::Input keys;
    keys.seconds=.05f;
    keys.pressed[GLFW_KEY_LEFT]=true;
    ring.controls(keys);
    keys.pressed[GLFW_KEY_LEFT]=false;
    for(int i=0;i<20;++i) ring.controls(keys);
    const auto selected=ring.pose(inventory::Item::bible,1280,800);
    keys.pressed[GLFW_KEY_ENTER]=true;
    check(ring.controls(keys)==inventory::Item::bible && !ring.open,"Bible not usable from inventory");
    Bible bible;
    auto& b=bible.book;
    b.raised=true;
    inventory::BookMesh start;
    std::vector<workshop_ui::Vertex> first;
    start.build(first,bible,ring,1280,800);
    check(Vector2Distance(selected.center,start.pose.center)<.001f && selected.scale==start.pose.scale,
          "The book should open from its inventory position and size");
    b.advance(.1f);
    check(b.lift()>0 && b.opening()==0,"Book should lift closed first");
    for(int i=0;i<11;++i) b.advance(.1f);
    check(b.opening()==1,"Cover did not fully open");
    for(int destination:{1,0,1800,2}) {
        const int start=b.spread;
        b.go(destination);
        bool curled=false;
        for(int step=0;step<240 && b.spread!=destination;++step) {
            b.advance(1.f/60);
            if(!b.turning()) continue;
            const auto corner=b.point(b.cols,b.rows-2);
            if(corner.z>.12f && std::abs(corner.x-b.point(b.cols,0).x)>.01f) curled=true;
            for(int y=0;y<=b.rows;++y) {
                check(std::abs(b.point(0,y).x)<1.e-6f,"Binding detached");
                for(int x=1;x<=b.cols;++x) {
                    const auto p=b.point(x,y);
                    if(p.z<-.011f || !(Vector3Distance(p,b.point(x-1,y))<.021f)) {
                        std::cerr<<destination<<" step "<<step<<" at "<<x<<","<<y<<" z "<<p.z<<" edge "
                                 <<Vector3Distance(p,b.point(x-1,y))<<"\n";
                        throw std::runtime_error("Overstretched page");
                    }
                }
            }
            inventory::BookMesh model;
            std::vector<workshop_ui::Vertex> mesh;
            model.build(mesh,bible,ring,1280,800);
            check(model.first<model.cover && model.cover<model.pages && model.pages<model.leaf &&
                  model.end-model.leaf==6*b.cols*b.rows && model.end==mesh.size(),"Missing book geometry");
        }
        check(curled && b.spread==destination && b.spread!=start,"Page turn did not reach target");
    }
    b.raised=false;
    for(int i=0;i<11;++i) b.advance(.1f);
    check(!b.visible(),"Stow failed");
    const auto cover=Volume::cover();
    int title=0;
    for(int y=157;y<300;++y) for(int x=50;x<398;++x)
        title+=cover.pixels[y*cover.width+x].r>170;
    check(title>900,"Cover lettering missing");
}

void reading(const fs::path& dir) {
    const auto sample=fixture();
    auto fetch=[&](const std::string& url,std::string& out,std::stop_token) {
        check(url.ends_with("/KJV.csv"),"Edition URL mismatch");
        out=sample;
        return true;
    };
    fs::create_directories(dir);
    std::ofstream(dir/"KJV.csv")<<"incomplete";
    const auto v=Volume::load(0,dir,fetch,{});
    check(v && v->verses.size()==31102 && v->spreads()>300,"Cache recovery or pagination failed");
    check(v->verses.front().text=="A word, a \"quotation\".","CSV quotes leaked into print");
    check(v->search("WORD")==std::vector{0} && v->search("word a quotation")==std::vector{0} &&
          v->search("teremte")==std::vector{1} && v->search("GENESIS 1:3")==std::vector{2},"Search failed");
    for(int i=0;i<4;++i) {
        const auto hit=v->pick(0,.125f+.25f*i,.08f);
        check(hit && *hit==v->lines[i*Volume::rows].verse,"Two-column picking disagrees with ink");
    }
    Library lib;
    lib.bookmarks={v->bookmark({0,2}),v->bookmark({30000,30050})};
    check(lib.write(dir) && Library::read(dir).bookmarks==lib.bookmarks,"Bookmark persistence");
    const auto mark=v->resolve(lib.bookmarks.back());
    check(mark && mark->first==30000 && mark->last==30050,"Bookmark lost its endpoints");
    Bible reader(dir);
    reader.open();
    for(int i=0;i<3000 && !reader.readable();++i) {
        reader.advance(.02f);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    check(reader.readable(),"Cannot reopen cached edition without network");
    const auto advance=[&] { for(int i=0;i<45;++i) reader.advance(.1f); };
    advance();
    check(reader.updatePrint() && !reader.updatePrint(),"Static page should not repaint");
    const auto click=[&](float x,float y) {
        workshop_ui::Input input;
        input.clicked[0]=true;
        reader.controls(input,{x,y},1280,800);
    };
    click(830,27); // marks
    click(765,172); // second bookmark
    advance();
    check(reader.book.spread==v->spreadOf(mark->first),"Bookmark did not turn to start of range");
    const Print* image=reader.updatePrint();
    check(image && std::ranges::any_of(image->pixels,[](Color p){return p.r==255 && p.g==209;}),
          "Selected verses not highlighted on the page texture");
    click(443,31);
    workshop_ui::Input search;
    for(char c:std::string("Genesis 1:3")) search.characters.push_back(c);
    search.pressed[GLFW_KEY_ENTER]=true;
    reader.controls(search,{},1280,800);
    advance();
    check(reader.book.spread==0,"Search field did not navigate");
    click(1020,28);
    check(Library::read(dir).bookmarks.front()==v->bookmark({2,2}),"Save selected verse");
    click(1150,123);
    check(Library::read(dir).bookmarks==lib.bookmarks,"Delete one bookmark");
    click(830,27); // dismiss marks
    const float s=reader.scale(1280,800);
    const float x=640-.75f*s*reader.book.width;
    const float y=400-.42f*s*reader.book.height;
    click(x,y);
    workshop_ui::Input drag;
    drag.buttons[0]=true;
    reader.controls(drag,{x,y+.12f*s*reader.book.height},1280,800);
    click(1100,770);
    advance();
    workshop_ui::Input extend;
    extend.keys[GLFW_KEY_LEFT_SHIFT]=extend.clicked[0]=true;
    reader.controls(extend,{x,y},1280,800);
    click(1020,28);
    const auto saved=Library::read(dir);
    check(saved.bookmarks.front()==v->bookmark({0,v->lines[Volume::linesPerSpread].verse}),
          "Shift-click across pages must preserve the initial verse");

    // Same numbering, different translation. Ensure a bookmark recovers
    // the original edition as well as turning to the correct opening.
    reader.fetch=[&](const std::string& url,std::string& out,std::stop_token) {
        if(!url.ends_with("/ASV.csv")) return false;
        out=sample;
        return true;
    };
    const auto finishLoad=[&] {
        for(int i=0;i<3000 && !reader.readable();++i) {
            reader.advance(.02f);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        check(reader.readable(),"Translation load failed");
        advance();
    };
    click(175,28);
    click(215,166);
    finishLoad();
    check(Library::read(dir).edition==1,"Edition menu did not persist selection");
    click(830,27);
    click(800,120);
    finishLoad();
    check(Library::read(dir).edition==0 && reader.book.spread==0,"Bookmark in another edition");
}

// Optional integration check for real database exports supplied locally.
void exports() {
    for(int i=0;i<int(std::size(editions));++i) {
        const auto name=std::string(editions[i].code)+".csv";
        if(!fs::exists(name)) continue;
        const auto v=Volume::load(i,fs::current_path(),{},{});
        check(v && v->spreads()>1000 && v->search("John 3:16").size()==1,"Invalid translation export");
        check(!v->search(i==3 ? "kezdetben" : "beginning").empty(),"No hits in real text");
        for(const auto& line:v->lines)
            check(line.count>0 && line.offset+line.count<=int(v->verses[line.verse].text.size()),"Bad line");
        std::cout<<name<<": "<<v->verses.size()<<" verses, "<<v->spreads()<<" spreads\n";
    }
}
} // namespace

int main() {
    const auto dir=fs::temp_directory_path()/("book-test-"+std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    try {
        binding();
        reading(dir);
        exports();
        fs::remove_all(dir);
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        std::error_code ec;
        fs::remove_all(dir,ec);
        return 1;
    }
}
