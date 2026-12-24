@echo off
rem Standalone figure probe, not a simulator build. Run in an x64 MSVC developer prompt.
setlocal
cd /d "%~dp0"
set "B=..\..\build"
if not exist "%B%\Release\engine_scene.lib" exit /b 2
if not exist "%B%\paper" mkdir "%B%\paper"
cl /nologo /std:c++latest /MD /O2 /EHsc /DNDEBUG /I..\..\src /I%B%\_deps\raylib-src\src /Fo%B%\paper\probe.obj /Fe%B%\paper\probe.exe atlas_probe.cpp /link /LIBPATH:%B%\Release /LIBPATH:%B%\_deps\raylib-build\raylib\Release engine_scene.lib engine_document.lib engine_audio.lib engine_xml.lib engine_character.lib raylib.lib comdlg32.lib ole32.lib shell32.lib winsqlite3.lib opengl32.lib glu32.lib winmm.lib user32.lib gdi32.lib advapi32.lib uuid.lib oleaut32.lib
if errorlevel 1 exit /b 1
"%B%\paper\probe.exe" "%B%\paper\atlas.rgba"
if errorlevel 1 exit /b 1
node canopy.mjs "%B%\paper\atlas.rgba"
