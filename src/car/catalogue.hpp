#pragma once
#include <array>
#include <cstddef>

namespace SimulatorSandbox {

namespace garage {
enum class Model { truck, seven, balilla, saloon };
struct Specification {
    Model model;
    const char* name;
    const char* drawing;
    const char* description;
    float wheelbase,track,length,width,height,centre;
    float radius,tread,kerb,finalDrive,limit,clutch,drag;
    std::array<float,5> gears; // reverse, I, II, III, IV
    int body,wings;
};
// Dimensions in metres. Kerb weight includes fuel and running gear.
// Transmission losses, clutch capacities and CdA are simulation estimates.
inline constexpr std::array catalogue{
    Specification{Model::truck,"Danube T4","om352.xml","5.7 L DIESEL SIX  /  4WD + WINCH",
        3.36f,1.69f,5.94f,2.16f,2.44f,-.21f,.48f,.225f,0,5.83f,3100,396,2.2f,{},0,1},
    Specification{Model::seven,"1933  Austin Seven","seven.xml","747 CC FOUR  /  BOX SALOON",
        2.057f,1.067f,3.02f,1.295f,1.57f,-.09f,.322f,.09f,508,5.25f,3800,67,.73f,
        {-4.3f,4.37f,2.64f,1.66f,1},2,1},
    Specification{Model::balilla,"1934  Fiat 508 S","balilla.xml","995 CC FOUR  /  SPORT SPIDER",
        2.25f,1.20f,3.49f,1.40f,1.28f,-.12f,.333f,.125f,685,4.875f,4400,104,.59f,
        {-4.5f,3.95f,2.35f,1.5f,1},3,3},
    Specification{Model::saloon,"1937  Mercedes 170 V","170v.xml","1697 CC M 136  /  FOUR DOORS",
        2.845f,1.32f,4.27f,1.57f,1.56f,-.15f,.355f,.145f,1100,4.7f,3600,164,.84f,
        {-4.89f,4.32f,2.4f,1.48f,1},4,1}
};
struct Finish { const char* name; float r,g,b; };
inline constexpr std::array paints{
    Finish{"Pine",.115f,.285f,.23f}, Finish{"Black",.045f,.051f,.059f},
    Finish{"Oxford",.08f,.165f,.29f}, Finish{"Vermilion",.67f,.073f,.048f},
    Finish{"Ivory",.86f,.77f,.56f}, Finish{"Claret",.335f,.044f,.07f},
    Finish{"Mist",.38f,.54f,.56f}, Finish{"Ochre",.81f,.46f,.11f}
};
enum class Mount { timber, bare, crane };
inline constexpr std::array mountNames{"Wooden bed","Bare chassis","Crane"};
struct Livery {
    Model model=Model::truck;
    int body=0,wings=1;
    Mount mount=Mount::timber;
    const Specification& spec() const { return catalogue.at(static_cast<size_t>(model)); }
    bool commercial() const { return model==Model::truck; }
};
} // namespace garage

} // namespace SimulatorSandbox
