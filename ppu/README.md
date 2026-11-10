# ppu/

Renderer-level GBA PPU. `ppu.v` generates scan timing (228 lines x 1232 clocks)
and connects `bg_renderer.v` (text, affine and bitmap backgrounds),
`obj_renderer.v` (OAM scan and sprite line buffer) and `compositor.v` (windows,
priority and blending). IO registers and the physical VRAM/OAM/palette RAMs live
in the board top (`gba_rev0.v`, `memory/`). The composed 15-bit pixel stream
feeds `lcd/lcd_top.v`.

![PPU pixel pipeline](../images/ppu_pixel_pipeline.png)

*The layer renderers run ahead of the compositor, which takes four clocks per pixel in
three overlapping stages (window + sort, palette lookup, blend + output).*

## Design notes

### compositor.v
- Mid-line BG enable (mGBA "Layer toggle 2", fixed 2026-10-01): the top-two list
  is built in phase 3 against the live enables, so a DISPCNT write affects every
  BG of a pixel at the same point (tick 45+4x, NanoBoyAdvance's merge cycle
  46+4x). Sampling BG0's enable in phase 0 made the write show one pixel late.
  One first-tile 2-pixel offset is still unexplained; NanoBoyAdvance fails that
  case too.
- Strict-less comparisons in BG order reproduce GBA tie-breaking: OBJ wins ties
  with BGs, and the lower-numbered BG wins BG ties.
- The fixed four-phase pipeline mirrors the original Scala implementation cycle
  for cycle.

### bg_renderer.v
- Text layers fetch on latched enables (without the live bit), so a mid-line
  enable finds its tiles already fetched (fetch-on-latch, 2026-09-30).
  Affine/bitmap layers keep live gating, because their internal reference points
  must not advance while hidden.
- `text_read_data` copy (fixed 2026-10-01, the cause of Emerald's missing layers):
  VRAM runs on the inverse clock, so the read issued in tick t is replaced at
  mid-tick t+1 by the next layer's read. Text captures commit at the end of
  PHASE_USE, after that replacement, so they use the copy taken at the start of
  t+1.

### ppu.v
- Green Swap: the compositor makes one pixel every four clocks, so a line that
  starts with Green Swap enabled holds its first pixel until the partner arrives.
  The register qualifier is delayed so a mid-line write applies at the hardware
  merge stage. Its value is already known at the even pixel, four clocks before
  the odd one, so buffering starts there if needed. Buffering adds four clocks
  and flushes at tick 1010.
- Early BG prefetch uses the DISPCNT value entering the cycle-40 visible latch,
  while its CPU/DMA contention qualifier stays on the current latch. OBJ traffic
  uses the live enable and ignores force blank.
