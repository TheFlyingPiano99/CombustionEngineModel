#include "delivery/store.hpp"
#include "delivery/routes.hpp"
#include <fstream>
#include <random>
#include <stdexcept>

using namespace SimulatorSandbox;

using namespace delivery;
static void check(bool result) {
    if(!result) throw std::runtime_error("Delivery test failed");
}
int main(int argc,char** argv) {
    const fs::path xml=argc>1?argv[1]:"assets/delivery/catalogue.xml";
    Catalogue book(xml);
    auto roads=std::make_shared<traffic::Roads>();
    roads->exits.resize(4);
    roads->add({0,1,{{{0,0}},{{900,0}}}});
    roads->add({1,2,{{{900,0}},{{900,700}}}});
    roads->add({2,3,{{{900,700}},{{0,700}}}});
    roads->add({3,0,{{{0,700}},{{0,0}}}});
    roads->connect();
    check(shortest(*roads,{0,20},{0,40}).length()==20);
    check(shortest(*roads,{0,40},{0,20}).length()==3180);
    check(shortest(*roads,{0,250},{2,650}).length()==2000);
    check(nearest(*roads,{80,0,10}).lane==-1);
    District district{roads,{},world::LocalFrame{},0,0,"Budapest","Danube"};
    Planning planner{district};
    planner.run(book,true);
    check(planner.next.jobs.size()==12);
    for(auto& [id,o]:planner.next.jobs) {
        check(o.greeting.contains(o.goods) && o.thanks.contains(o.goods));
        for(auto resident:{o.sender,o.recipient}) {
            auto stop=district.local(planner.next.residents.at(resident).home.site);
            auto access=nearest(*roads,{0,0,NAN},500);
            auto distance=shortest(*roads,access,nearest(*roads,stop)).length();
            check(distance>0 && distance<=book.range);
        }
    }
    auto sample=district.geographic({100,60,8});
    auto shifted=district;
    shifted.frame=world::LocalFrame(district.geographic({130,-100,0}));
    auto back=district.local(shifted.geographic(shifted.local(sample)));
    check(length(back-Vec3{100,60,8})<.03f && !shifted.same(district));
    auto steep=std::make_shared<traffic::Roads>();
    steep->exits.resize(2);
    steep->add({0,1,{{{0,0},0},{{400,0},80}}});
    steep->connect();
    auto invalid=district;
    invalid.roads=steep;
    Planning steepPlan{invalid};
    steepPlan.run(book,true);
    check(steepPlan.next.jobs.empty());
    // The local access road can be a tiny part of a large, disconnected map.
    // Enter midway along a one-way lane with no route back to its start.
    auto sparse=std::make_shared<traffic::Roads>();
    sparse->add({-1,-1,{{{-400,0}},{{400,0}}}});
    for(int i=0;i<4096;++i) {
        float x=50.f*(i%64)-1600, y=100.f+25*(i/64);
        sparse->add({-1,-1,{{{x,y}},{{x+40,y}}}});
    }
    sparse->connect();
    auto isolated=district;
    isolated.roads=sparse;
    Planning local{isolated};
    local.run(book,true);
    check(local.next.jobs.size()==slots);
    for(auto& [id,r]:local.next.residents) {
        auto stop=isolated.local(r.home.site);
        check(stop.x>0 && std::abs(stop.y)<.01f);
    }
    std::vector<planar_contact::Barrier> fences;
    for(int x=0;x<=900;x+=20) for(float y:{0.f,700.f})
        fences.push_back({float(x),y,1,1,0,15,3,2,0});
    for(int y=0;y<=700;y+=20) for(float x:{0.f,900.f})
        fences.push_back({x,float(y),1,0,1,15,3,2,0});
    invalid.roads=roads;
    invalid.obstacles=std::make_shared<traffic::Scenery>(fences);
    Planning blocked{invalid};
    blocked.run(book,true);
    check(blocked.next.jobs.empty());
    for(auto& [id,r]:planner.next.residents) {
        check(!r.home.street.empty() && !r.home.country.empty());
        for(auto& [other,q]:planner.next.residents) if(other!=id)
            check(length(district.local(r.home.site)-district.local(q.home.site))>14.99f);
    }
    auto first=planner.next.jobs.begin()->second;
    check(planner.next.accept(first.id));
    auto attempt=planner.next.jobs.at(first.id).attempt;
    check(planner.next.resign(first.id,attempt) && planner.next.jobs.at(first.id).pay==first.pay);
    check(planner.next.accept(first.id));
    attempt=planner.next.jobs.at(first.id).attempt;
    check(planner.next.load(first.id,attempt,{}));
    check(planner.next.deliver(first.id,attempt,planner.next.jobs.at(first.id).crate));
    planner.run(book,true);
    check(planner.next.jobs.size()==12);
    for(auto& [id,o]:planner.next.jobs) check(o.key()!=first.key() && o.pay==quote(o.metres,planner.next.residents.at(o.sender).rate));
    auto changed=std::make_shared<traffic::Roads>(*roads);
    changed->links[0].clear();
    district.roads=changed;
    check(!district.same(planner.district) && shortest(*changed,{0,250},{2,650}).points.empty());
    check(shortest(*roads,{0,250},{2,650}).length()==2000);
    std::mt19937 rng(41);
    State people;
    for(int i=0;i<100;++i) {
        auto r=book.generate(people,{},rng);
        check(!r.name().empty() && r.rate>=900 && r.rate<=1100);
        people.residents.emplace(r.id,r);
    }
    auto& a1=people.residents.at(1);
    auto& a2=people.residents.at(2);
    a2.woman=!a1.woman;
    check(book.parcel(a1,a2,rng,true).purpose=="work");
    auto sibling=book.generate(people,{},rng,&a1);
    check(sibling.last==a1.last && book.parcel(sibling,a1,rng,true).purpose=="family");
    a1.partner=a2.id;
    a2.partner=a1.id;
    check(book.parcel(a1,a2,rng,true).purpose=="love" && book.parcel(a2,a1,rng,true).purpose=="love");
    try {book.parcel(a1,a1,rng,true);check(false);} catch(const std::invalid_argument&) {}

    State s;
    s.next=6;
    for(Id i=1;i<=3;++i) s.residents[i].id=i;
    s.jobs[4]={4,1,2};
    s.jobs[5]={5,1,3};
    s.jobs[5].slot=1;
    check(s.jobs.at(4).key()!=s.jobs.at(5).key());
    check(s.accept(5) && s.accept(4) && !s.accept(4));
    auto a=s.jobs.at(4).attempt;
    check(s.papers()==std::vector<Id>{5,4} && s.track(4,a));
    check(s.resign(4,a) && !s.tracked && s.accept(4) && !s.load(4,a,{}));
    a=s.jobs.at(4).attempt;
    check(s.load(4,a,{}) && !s.load(4,a,{}) && s.resign(4,a));
    check(!s.jobs.at(4).crate && s.papers()==std::vector<Id>{5});
    check(quote(2000,950)==1900 && quote(2000,1050)==2100 && quote(2.5,1000)==3);
    check(!quote(INFINITY,1000) && !s.transact(-1));
    auto b=s.jobs.at(5).attempt;
    s.jobs.at(5).pay=2100;
    s.jobs.at(4).pay=1900;
    check(s.load(5,b,{}));
    State swap=s;
    check(swap.track(5,b) && swap.tracked==5 && swap.track(5,b) && !swap.tracked);
    check(swap.accept(4) && swap.track(4,swap.jobs.at(4).attempt) && swap.track(5,b) && swap.tracked==5);
    auto crate=s.jobs.at(5).crate;
    check(!s.deliver(5,b,crate+1) && s.deliver(5,b,crate));
    check(!s.resign(5,b) && !s.deliver(5,b,crate) && s.balance==2100);
    check(!s.transact(INT64_MAX) && s.transact(-100) && s.balance==2000);
    auto path=fs::temp_directory_path()/("pt-delivery-test-"+std::to_string(std::random_device{}()))/"state";
    check(read(path).jobs.empty());
    {
        auto mixed=swap;
        auto& rail=mixed.jobs.at(5);
        auto& load=mixed.jobs.at(4);
        rail.cargo.carrier=railTag | (Id(2)<<32) | 4;
        check(mixed.load(4,load.attempt,{{},trailerTag|12345}));
        auto test=path.parent_path()/"mixed";
        write(test,mixed);
        auto version=[&] {
            std::ifstream in(test);
            std::string json((std::istreambuf_iterator<char>(in)),{});
            return json.at(json.find("\"version\":")+10);
        };
        check(version()=='3');
        std::ofstream(test.string()+".tmp")<<"interrupted";
        auto restored=read(test);
        check(restored.jobs.at(5).cargo.carrier==rail.cargo.carrier &&
              restored.jobs.at(4).cargo.carrier==load.cargo.carrier &&
              restored.jobs.at(4).crate==load.crate && restored.jobs.at(5).crate==rail.crate);
        load.cargo.carrier=0;
        write(test,mixed);
        check(version()=='2' && read(test).jobs.at(4).cargo.carrier==0);
        rail.cargo.carrier=0;
        write(test,mixed);
        check(version()=='1');
        std::ofstream(test)<<R"({"version":4})";
        Store future(test);
        check(future.disabled && !future.commit(mixed) && version()=='4');
    }
    write(path,s);
    auto next=s;
    check(next.accept(4) && next.load(4,next.jobs.at(4).attempt,{}));
    write(path,next);
    std::ofstream(path.string()+".tmp")<<"interrupted";
    check(read(path).jobs.at(4).crate!=0);
    {
        Store store(path);
        auto job=next.jobs.at(4);
        check(next.deliver(4,job.attempt,job.crate) && store.commit(next));
        check(!store.commit(s) && store.poll(true));
        check(read(path).balance==3900 && read(path).jobs.empty());
    }
    std::ofstream(path)<<"broken";
    check(read(path).jobs.at(4).crate!=0);
    std::ofstream(path)<<R"({"version":2})";
    check(Store(path).disabled);
    auto catalogue=path.parent_path()/"sample.xml";
    std::ifstream input(xml);
    const std::string raw((std::istreambuf_iterator<char>(input)),{});
    for(auto invalid:{"<women>A</women>","<trade name=\"Missing\"/>","<trade name=\"Baker\">tea</trade>"}) {
        auto copy=raw;
        copy.insert(copy.find("</catalogue>"),invalid);
        std::ofstream(catalogue)<<copy;
        bool rejected=false;
        try { Catalogue test(catalogue); } catch(const std::runtime_error&) {rejected=true;}
        check(rejected);
    }
    for(auto key:{"{name}","900"}) {
        auto copy=raw;
        copy.replace(copy.find(key),std::string(key).size(),"0");
        std::ofstream(catalogue)<<copy;
        bool rejected=false;
        try { Catalogue test(catalogue); } catch(const std::runtime_error&) {rejected=true;}
        check(rejected);
    }
    auto copy=raw;
    copy.insert(copy.find("<trade"),R"(<trade name="Stationer">sealing wax|envelopes</trade>)");
    std::ofstream(catalogue)<<copy;
    Catalogue extended(catalogue);
    check(extended.trades.at("Stationer").size()==2);
    State spawned=s;
    check(spawned.accept(4) && spawned.load(4,spawned.jobs.at(4).attempt,{{},(Id(1)<<48)+3}));
    auto fresh=path.parent_path()/"spawned";
    write(fresh,spawned);
    auto previous=spawned.jobs.at(4).cargo.carrier;
    {Store recovered(fresh);check(recovered.state.jobs.at(4).cargo.carrier!=previous);}
    spawned.jobs.at(4).cargo.carrier=trailerTag|12345;
    write(fresh,spawned);
    {
        Store restored(fresh);
        check(!restored.disabled && restored.state.jobs.at(4).cargo.carrier==(trailerTag|12345));
        check(restored.state.jobs.at(4).crate==spawned.jobs.at(4).crate);
    }
    spawned.jobs.at(4).cargo.carrier=railTag | (Id(2)<<32) | 4;
    write(fresh,spawned);
    {Store recovered(fresh);check(recovered.state.jobs.at(4).cargo.carrier==spawned.jobs.at(4).cargo.carrier);}
    auto& order=spawned.jobs.at(4);
    auto savedCrate=order.crate;
    order.cargo.local={.7f,.36f,1.4f};
    order.cargo.orientation={0,0,.6f,.8f};
    write(fresh,spawned);
    {
        Store restored(fresh);
        auto& current=restored.state.jobs.at(4);
        check(!restored.disabled && current.crate==savedCrate && current.cargo.local.x==.7f &&
              current.cargo.orientation.z==.6f && current.cargo.carrier==order.cargo.carrier);
    }
    for(Id slot:{Id(1)<<48,(Id(1)<<48)|(Id(1)<<47)}) {
        order.cargo.carrier=slot;
        write(fresh,spawned);
        Store legacy(fresh);
        auto& job=legacy.state.jobs.at(4);
        check(!legacy.disabled && job.crate==savedCrate && job.cargo.carrier==slot);
        check(std::count_if(legacy.state.jobs.begin(),legacy.state.jobs.end(),
              [&](auto& item){return item.second.crate==savedCrate;})==1);
    }
    order.cargo.carrier=railTag|4;
    write(fresh,spawned);
    check(read(fresh).jobs.at(4).cargo.carrier==((Id(1)<<48)|(Id(1)<<47)));
    auto saved=path.parent_path()/"people";
    write(saved,people);
    auto restored=read(saved);
    check(restored.residents.at(1).face==a1.face && restored.residents.at(2).partner==1 &&
          restored.residents.at(1).home.street==a1.home.street);
    fs::remove_all(path.parent_path());
}
