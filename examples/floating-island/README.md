# Floating Island — interactive Three.js scene

A self-contained Three.js vignette: a low-poly island adrift above a sea of
clouds, carrying a cottage, trees, a pond with a waterfall, rocks and
crystals, plus seven lanterns that you light with a click.

Everything is procedural (no model/texture assets) — the island is a lathe
geometry with vertex colours, the waterfall is an animated canvas texture,
and the glow/mist sprites use a generated radial-gradient texture.

## Run it

Any static file server works, e.g. from this folder:

```bash
python3 -m http.server 8000 --bind 0.0.0.0
# then open http://localhost:8000/
```

Or from the repository root:

```bash
python3 -m http.server 8000 --bind 0.0.0.0 --directory examples/floating-island
```

Three.js `0.160.0` is loaded from the jsDelivr CDN via an import map, so the
first load needs an internet connection.

## Interactions

| Input | Effect |
| --- | --- |
| Drag | Orbit around the island (with damping) |
| Scroll / pinch | Zoom |
| Click the island | Light all lanterns in a cascade — or extinguish them if all are lit |
| Click one lantern | Toggle just that lantern |
| `Light the lanterns` button / `L` | Same as clicking the island |
| `Dusk` button / `D` | Blend the scene into a sunset (sky, fog, sun, stars) |
| `Auto-orbit` button / `R` | Toggle the gentle auto-rotation |

Clicks are distinguished from orbit drags by distance/time thresholds, so
dragging to look around never accidentally toggles a lantern. Hovering a
lantern shows a pointer cursor and a tooltip.

## Implementation notes

- **Lighting:** hemisphere + key directional light with PCF soft shadows,
  a cool fill light, ACES filmic tone mapping, and one `PointLight` per
  lantern (no shadows) that fades in with a subtle flicker.
- **Day/dusk blend:** a single `duskAmount` value (0 → 1) is smoothly
  interpolated every frame and drives the sky-shader uniforms, fog colour,
  sun position/colour, star opacity and exposure.
- **Gentle animation:** island bobbing/sway, tree-canopy sway, drifting
  clouds, orbiting satellite islets, flowing waterfall + pulsing mist,
  circling birds, and fireflies that fade in as the lanterns light.
- **Accessibility:** `prefers-reduced-motion` disables auto-orbit and
  reduces bobbing/sway; controls are real buttons with `aria-pressed`,
  and keyboard shortcuts `L` / `D` / `R` mirror them.
