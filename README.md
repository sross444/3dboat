# RC Airboat Deck

Dependency-free Python generator for the final single-piece lattice deck,
restored tuned front/rear hull sections, an internal sleeve, and a restored
legacy fan-stand STL export.

## Deliverable

The `stl/` folder should contain:

- `deck.stl`
- `front_hull_section.stl`
- `rear_hull_section.stl`
- `internal_hull_sleeve.stl`
- `fan_stand.stl`

## Geometry

### Deck

- Coordinate system: `X` front-to-rear, `Y` left/right with centerline at `Y=0`, `Z` vertical.
- Main deck thickness: `Z=0..5 mm`.
- Overall generated bounds: approximately `X=53..287 mm`, `Y=-78..78 mm`, `Z=-10..5 mm`.
- Lattice deck span: `Y=-74..74 mm`.
- Solid side strips: `Y=-78..-74 mm` and `Y=74..78 mm`, `X=53..287 mm`, `Z=0..5 mm`.
- Eight below-deck hull connectors:
  - `X=60, 90, 180, 280 mm`
  - left/right at `Y=+/-76 mm`
  - connector bodies extend from `Z=-10..0 mm`
  - each uses a 10 mm x 10 mm vertical tab face, 4 mm thickness, and centered 3 mm through-hole.
- Top screw-hole nodes are preserved from the previous deck:
  - motor platform holes at `(159,+/-9)`, `(175,+/-25)`, `(212,+/-20)`, `(252,+/-20)` mm
  - accessory holes at `(108,+/-24)`, `(132,+/-24)` mm

### Hulls And Sleeve

- `front_hull_section.stl` is restored from `labs_projects/front_hull.3mf` and positioned at `X=0..110 mm`.
- `rear_hull_section.stl` is restored from `labs_projects/rear_hull.3mf` and positioned at `X=110..320 mm`.
- `internal_hull_sleeve.stl` is generated parametrically as a 40 mm sleeve centered on the hull split.
- Hull screw tabs are generated at `X=60, 90, 180, 280 mm`.
- The script also keeps rough parametric hull helpers for future reference, but the exported hulls use the tuned 3MF baselines.

### Restored Legacy Part

- `fan_stand.stl` is restored from `labs_projects/fan_stand.3mf`.

## Regenerate

```sh
python3 scripts/generate_catamaran_airboat.py
```

All dimensions are in millimeters.
