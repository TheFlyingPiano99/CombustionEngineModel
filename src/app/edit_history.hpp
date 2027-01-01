#pragma once
#include "app/propeller_controls.hpp"
#include "editor/engine_editor_panel.hpp"
#include <deque>

namespace SimulatorSandbox::engine_editor {
    // Store the editor log as well as the exact immutable layout. Reversing a
    // deletion by index alone would lose attached wires, valves and card names.
    struct Checkpoint {
        enum class Kind { drawing, layout, design, propeller };
        Kind kind;
        Panel panel;
        propeller_controls::Setup propeller;
        std::shared_ptr<const EngineLayout<float>> layout;
        std::vector<engine_schematic::CardEdit> drawing;
        bool paused;
    };

    class EditHistory {
        std::deque<Checkpoint> past, future;
    public:
        const Checkpoint* target(int direction) const {
            const auto& stack = direction < 0 ? past : future;
            return !direction || stack.empty() ? nullptr : &stack.back();
        }
        // Move the cursor only once the requested operation has succeeded.
        void commit(Checkpoint before, int direction = 0) {
            if (direction == 0) future.clear();
            else (direction < 0 ? past : future).pop_back();
            auto& destination = direction < 0 ? future : past;
            destination.push_back(std::move(before));
            if (destination.size() > 64) destination.pop_front();
        }
        void clear() { past.clear(); future.clear(); }
    };
}
