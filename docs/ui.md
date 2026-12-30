# Editing the simulator interface

Edit [assets/ui](../assets/ui) and restart the simulator. No C++ rebuild is needed for document or stylesheet changes. The application reads the source directory in a development checkout. When distributing the build, keep the generated `ui` directory beside the executable. Set the environment variable `ENGINE_UI_DIR` to an absolute directory to try another complete set of assets.

| Surface | RML document | C++ responsibilities |
| --- | --- | --- |
| Start, resume, navigation, test progress | `chrome.rml` | `ui::Chrome` binds state. The Vulkan view handles station changes, pause, overlays and keyboard shortcuts. |
| Vehicle selection and paint | `bay.rml` | `ui::VehicleBay` presents the catalogue and livery. The scene handles spawning. |
| Driving, docking, fishing and winch controls | `vehicle.rml` | Vehicle controllers own driving, rope attachment and trim. The canvas projects world-space targets. |
| Radio | `radio.rml` | `ui::Radio` binds the dial, knobs, AM/FM switch and lamp. The tuner owns the selected band, stations and frequency. |
| Engine console and engine selection | `dashboard.rml` | `GUI` binds live readings, controls and gauge types. The document orders the gauges and locates the controls. |
| Console and recorder | `console.rml`, `electric.rml` | `GUI` manages page transitions, profiles and circuit changes. |
| Workshop settings and properties | `dialog.rml` | `dialogControls` provides values, ranges and callbacks. The document defines each row. |
| Drafting and assembly | `paper.rml`, `desk.rml`, `propeller.rml`, `assembly.rml` | The editors own selection, drawing operations, model changes and undo. |
| World search and dialogue | `search.rml`, `dialogue.rml` | Search handles input and geocoding. Dialogue owns timing and speech. |

## Moving a control

To reposition the vehicle bay button, edit the `#bay` rule in `chrome.rcss`. Keep the `id` used for state updates and the `action` used for input. The document calculates the pointer target after layout. Moving text into a child of the button preserves the parent action.

Use `Document::text` for a leaf's plain text, `show` for visibility, `style` for state classes, and `percent` for a progress width. The view escapes dynamic text. The application reads the hovered action when the current surface receives a click. Keyboard commands, dragging, wheel steps and modal input capture stay in the controllers.

## Repeating controls

A collection named `model` uses a container with id `model-list` and a hidden template with id `model-prototype`. Calling `repeat("model", count)` creates indexed rows such as `model0`. Descendants with `field="name"` become `name0`, and `action="model"` becomes `model0`. Rows are reused when the list shrinks and grows. Keep the template outside the list and give each field a unique name within the document.

## Editing the in-game stations

The console, drawing desk and radio each use a 1280 × 800 surface. Use the same coordinates for layout and pointer tests. The Vulkan view projects these surfaces onto the workshop furniture.

The custom RmlUi element `<instrument>` paints a procedural drawing at its place in the document. Its renderer receives the computed box, color, font size, alignment and the element's `id`, `kind` and `label`. The painter runs synchronously during `Document::render`. Keep simulation updates and input handling outside the painter.

- Reorder the gauge elements in `dashboard.rml` to change the instrument sequence. The flex layout uses four columns with eight gauges and five with the two extra blower gauges. The refill buttons follow the oil and coolant faces.
- Move the radio's `.grab` containers in `radio.rcss` to move the knobs and their circular input areas together. Caption positions are independent. The band selector inherits its action from the switch.
- Edit `desk.rcss` for the grid, frame, title and drawing viewport. The schematic uses the same computed viewport for painting, panning and card selection. The propeller front elevation has its own bounds in `propeller.rcss`.

## Rendering and tests

[Document](../src/ui/rml_document.cpp) owns a context per surface. Update it using the same logical dimensions and pointer coordinates used for drawing. The Vulkan path renders into the active `workshop_ui::Frame`, including surfaces projected onto the console and desk. The standalone build submits the same triangles to raylib.

The adapter supports solid colors, borders, clipping and the workshop stencil font. Image textures, custom fonts, transforms and filter effects are outside this adapter. Instrument elements reuse the workshop drawing routines for gauges, animated switches, schematic graphics and the radio hardware. Plots, winch targets and portraits also use native drawing. Place names use the map's Unicode typeface.

Build with testing and the Vulkan workshop enabled. The tests exercise document layout and actions without opening a window.

```sh
cmake --build build --target rml_ui_tests workshop_ui_tests
ctest --test-dir build -R '^(rml_ui|workshop_ui)$' --output-on-failure
```
