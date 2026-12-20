#pragma once

#include "ui/workshop_ui.hpp"

// Only gui.cpp uses these replacements; the non-Vulkan dashboard keeps the raylib backend.
#define GetScreenWidth workshop_ui::screenWidth
#define GetScreenHeight workshop_ui::screenHeight
#define GetFrameTime workshop_ui::frameTime
#define GetMousePosition workshop_ui::mousePosition
#define GetMouseDelta workshop_ui::mouseDelta
#define GetMouseWheelMove workshop_ui::mouseWheel
#define IsKeyDown workshop_ui::keyDown
#define IsKeyPressed workshop_ui::keyPressed
#define IsKeyPressedRepeat workshop_ui::keyRepeated
#define IsMouseButtonDown workshop_ui::buttonDown
#define IsMouseButtonPressed workshop_ui::buttonPressed
#define GetCharPressed workshop_ui::readCharacter
#define SetExitKey workshop_ui::exitKey
#define SetMouseCursor workshop_ui::cursor
#define BeginScissorMode workshop_ui::scissor
#define EndScissorMode workshop_ui::endScissor
#define BeginBlendMode workshop_ui::blend
#define EndBlendMode workshop_ui::endBlend
#define ClearBackground workshop_ui::clear
#define DrawRectangleRec workshop_ui::rectangle
#define DrawRectangleLinesEx workshop_ui::border
#define DrawRectangleRounded workshop_ui::rounded
#define DrawRectangleGradientV workshop_ui::gradientV
#define DrawRectangleGradientH workshop_ui::gradientH
#define DrawLineEx workshop_ui::line
#define DrawLineV workshop_ui::lineV
#define DrawLine workshop_ui::lineXY
#define DrawSplineLinear workshop_ui::spline
#define DrawTriangle workshop_ui::triangle
#define DrawTriangleLines workshop_ui::triangleLines
#define DrawRing workshop_ui::ring
#define DrawCircleSector workshop_ui::sector
#define DrawCircleV workshop_ui::circle
#define DrawCircleLines workshop_ui::circleLines
#define DrawEllipse workshop_ui::ellipse
#define DrawEllipseLines workshop_ui::ellipseLines
#define DrawPoly workshop_ui::polygon
