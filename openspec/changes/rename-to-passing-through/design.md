# Design

## Context

The renderer replaces the initial GLFW title on view changes. CMake uses the game target to locate adjacent resources. Both Windows launchers select specific build directories and the route preview pins a version. The Bible and terrain modules resolve their own storage roots.

## Goals / Non-Goals

Keep one visible title across all views and preserve existing data. Leave simulation terminology, gameplay, third-party credits, Git history and remote hosting settings alone.

## Decisions

- Share a C++ title constant across the GUI, editor, Vulkan metadata and model writer. Compose view-specific hints after the title so later updates cannot drop it. A literal replacement alone would miss three view branches.
- Use `PassingThrough` for the CMake target, executable and HTTP product tokens. Keep the display title in window captions, installer labels and the macOS app bundle. Quote executable paths and process names throughout. Preserve the preview suffix and release fallback order.
- Update the FBX writer and use format-aware tooling for existing files. Raw substitution can invalidate binary offsets. Compare imported model contents before and after the metadata change.
- Use a one-time migration with an explicitly supplied source directory so the retired name need never appear in application code. Document how to select the previous installation’s Bible and terrain folders. Automatic discovery by scanning unrelated application directories risks importing another program’s data.

## Risks / Trade-offs

- Stale builds can mask broken launch paths → verify in clean build directories.
- Existing shortcuts can break → document the new target and how to update shortcuts.
- Large terrain databases may exhaust disk space → check space before copying and report failures without modifying the source.

## Migration Plan

Close the game before upgrading. Resolve the destination from LOCALAPPDATA on Windows or XDG data and cache roots with HOME fallbacks on Linux. Copy the selected Bible and terrain data into temporary sibling directories, including SQLite sidecar files. Verify contents before renaming each directory into place. Skip occupied destinations with a clear message. Retain the originals for rollback. To revert, restore the prior build and point shortcuts back to it. Back up any newer bookmarks separately before reverting.
