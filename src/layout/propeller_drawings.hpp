#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <span>

namespace SimulatorSandbox {

// XML names are stable. The original profiles remain available for saved designs.
enum class BladeType { standard, paddle, tapered, wooden, navyB, navyI, navyD, naca10, marine };
enum class BladeMaterial { aluminium, composite, wood, dural, bronze };
inline constexpr std::array bladeNames{"STANDARD", "PADDLE", "TAPERED", "THICK",
                                       "VE-7 B'", "VE-7 I", "VE-7 D'", "10-(3)(08)-03", "WATER SCREW"};
inline constexpr std::array materialNames{"ALUMINIUM", "COMPOSITE", "WOOD", "DURAL", "BRONZE"};

namespace prop_drawing {
    // See docs/propellers for the corresponding drawings and table numbers.
    struct Station {
        float radius, chord, angle, axis; // inches, inches, degrees, axis from LE / chord
        float thickness;                 // maximum thickness / chord
        float lift = 0;
    };
    struct Drawing {
        float diameter; // inches
        BladeMaterial material;
        std::span<const Station> stations;
    };

    // NACA TR 301 figs. 3-5. Last two dimensions are projected distances
    // either side of the shaft datum. The leading edge crosses it near the tip.
    constexpr Station wood(float r, float c, float beta, float leading, float trailing, float depth) {
        return {r, c, beta, leading / (leading + trailing), depth / c};
    }
    inline constexpr Station navyB[]{
        wood(11.33f,7.48f,40.67f,4.09f,1.79f,2.887f), wood(19.83f,8.40f,26.20f,5.52f,1.99f,2.050f),
        wood(28.33f,8.29f,18.98f,4.99f,2.86f,1.394f), wood(36.83f,7.03f,14.85f,3.08f,3.71f,.901f),
        wood(45.33f,4.82f,12.13f,.42f,4.30f,.513f), wood(49.57f,3.40f,11.11f,-1.09f,4.42f,.340f)};
    inline constexpr Station navyI[]{
        wood(10.89f,7.19f,45,3.65f,1.71f,2.782f), wood(19.05f,8.07f,29.78f,5.15f,1.90f,1.973f),
        wood(27.22f,7.96f,21.85f,4.65f,2.75f,1.337f), wood(35.39f,6.75f,17.11f,2.88f,3.56f,.866f),
        wood(43.55f,4.63f,14.03f,.35f,4.14f,.495f), wood(47.63f,3.27f,12.9f,-1.07f,4.25f,.327f)};
    inline constexpr Station navyD[]{
        wood(10.45f,6.89f,48.87f,3.26f,1.65f,2.660f), wood(18.28f,7.74f,33.18f,4.65f,1.83f,1.890f),
        wood(26.11f,7.64f,24.61f,4.35f,2.61f,1.285f), wood(33.94f,6.47f,19.4f,2.70f,3.42f,.830f),
        wood(41.77f,4.44f,15.97f,.30f,3.96f,.473f), wood(45.69f,3.13f,14.67f,-1.05f,4.07f,.313f)};

    // RM L8E11 table I: feet to inches; twist relative to 75% R.
    // 0.20R and 0.98R are readings from figure 2. TN 2859 table II: 30 deg setting.
    constexpr Station metal(float f, float chordFt, float twist, float tc, float cl) {
        return {60*f, 12*chordFt, 30+twist, .5f, tc, cl};
    }
    inline constexpr Station naca10[]{
        metal(.20f,.99f,27,.17f,.09f), metal(.30f,.931f,23.45f,.130f,.143f),
        metal(.45f,.829f,14.93f,.1085f,.228f), metal(.60f,.727f,6.25f,.0905f,.282f),
        metal(.70f,.657f,1.98f,.080f,.297f), metal(.75f,.623f,0,.0745f,.300f),
        metal(.80f,.589f,-1.82f,.0695f,.295f), metal(.85f,.555f,-3.52f,.0643f,.282f),
        metal(.90f,.520f,-5.12f,.0577f,.252f), metal(.95f,.473f,-6.67f,.0476f,.203f),
        metal(.98f,.42f,-7.55f,.040f,.170f)};

    inline Drawing get(BladeType type) {
        switch (type) {
        case BladeType::navyB: return {102, BladeMaterial::wood, navyB};
        case BladeType::navyI: return {98, BladeMaterial::wood, navyI};
        case BladeType::navyD: return {94, BladeMaterial::wood, navyD};
        case BladeType::naca10: return {120, BladeMaterial::dural, naca10};
        default: return {};
        }
    }

    // TR 301 table I, thousandths of an inch, from the leading edge.
    // Only the two inner sections have lower ordinates (flat face outboard).
    inline constexpr float woodX[]{0,.025f,.05f,.1f,.2f,.3f,.4f,.5f,.6f,.7f,.8f,.9f,1};
    using Row = std::array<float,13>;
    struct Sections { Row upper[6], lower[2]; };
    inline constexpr Sections b{
        {{0,745,1075,1435,1724,1806,1795,1724,1578,1343,1017,636},
         {0,792,1142,1530,1836,1928,1915,1836,1683,1432,1081,676},
         {0,571,823,1102,1326,1394,1384,1326,1214,1034,782,490},
         {0,367,530,710,854,901,891,854,782,667,503,316},
         {0,211,303,405,486,513,510,486,445,381,289,181},
         {0,139,201,269,323,340,337,323,296,252,190,119}},
        {{0,445,639,857,1030,1081,1075,1030,942,802,605,381},
         {0,51,71,95,115,122,122,115,105,92,68,44}}};
    inline constexpr Sections i{
        {{0,719,1032,1380,1661,1742,1729,1661,1522,1293,980,612},
         {0,762,1097,1470,1767,1856,1840,1767,1617,1377,1042,650},
         {0,550,789,1056,1271,1337,1326,1271,1165,991,748,468},
         {0,357,512,686,825,866,860,825,757,644,487,305},
         {0,204,291,392,471,495,490,471,430,367,278,174},
         {0,133,193,259,310,327,324,310,283,242,182,114}},
        {{0,427,615,822,991,1040,1032,991,909,771,582,365},
         {0,49,68,92,112,117,117,112,109,87,65,41}}};
    inline constexpr Sections d{
        {{0,686,987,1322,1588,1664,1654,1588,1454,1238,937,586},
         {0,730,1053,1410,1692,1777,1764,1692,1551,1319,996,623},
         {0,526,758,1015,1222,1285,1275,1222,1118,952,720,451},
         {0,338,489,655,786,830,821,786,720,614,464,291},
         {0,194,279,373,448,473,470,448,410,351,266,166},
         {0,128,185,247,298,313,310,298,272,232,175,110}},
        {{0,410,589,790,949,996,990,949,868,739,558,351},
         {0,47,66,88,106,113,113,106,97,85,63,41}}};

    // NACA 16-009 thickness, unit design-lift mean line and its slope (table I, NASA 19980228147).
    struct Ordinate { float x, half, mean, slope; };
    inline constexpr Ordinate foil[]{
        {0,0,0,.62234f},{.006f,.676f,.295f,.40665f},{.0125f,.969f,.535f,.34771f},
        {.025f,1.354f,.930f,.29155f},{.05f,1.882f,1.580f,.23432f},{.075f,2.274f,2.120f,.19993f},
        {.10f,2.593f,2.587f,.17486f},{.15f,3.101f,3.364f,.13804f},{.20f,3.498f,3.982f,.11032f},
        {.25f,3.812f,4.475f,.08743f},{.30f,4.063f,4.861f,.06743f},{.40f,4.391f,5.356f,.03227f},
        {.50f,4.500f,5.516f,0},{.60f,4.376f,5.356f,-.03227f},{.70f,3.952f,4.861f,-.06743f},
        {.80f,3.149f,3.982f,-.11032f},{.90f,1.888f,2.587f,-.17486f},{.95f,1.061f,1.580f,-.23432f},
        {1,.090f,0,-.62234f}};
}

} // namespace SimulatorSandbox
