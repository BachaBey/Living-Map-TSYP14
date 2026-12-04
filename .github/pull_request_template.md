## What

<!-- One or two sentences. Which device/tool does this touch? -->

## How I tested it

<!-- On hardware? Which boards (label/MAC)? Paste the relevant serial output or TUI observations. -->

## Checklist

- [ ] Builds locally (`pio run` in the project folder / `cargo test` for tools)
- [ ] Only touches my own area, or the owners of other areas are tagged as reviewers
- [ ] If the radio protocol changed: `docs/protocol/frame-format.md`, `firmware/shared/living_map_protocol`, `tools/roidome_tui/src/frame.rs` and `tools/lmframe.py` are all updated in this PR
- [ ] No build outputs, secrets or large binaries committed
