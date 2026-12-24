# Frame CAD — v0.7.1 (parametric, CadQuery)

All parts come from `drone_frame.py`. **Change numbers in `PARAMS`, rerun, reprint.** Never hand-edit the STLs.

```bash
pip install cadquery trimesh matplotlib
python cad/drone_frame.py     # → cad/out/*.stl, *.step, report.json
python cad/render.py          # → cad/out/preview_*.png
```

## Key numbers (v0.7.1) — all from `out/report.json`
| Item | Value |
|---|---|
| Duct inner diameter / wall | 79.5 mm / 1.2 mm base band, 0.8 mm wall, hollow 3.2 mm lip |
| Wheelbase (diagonal motor to motor) | **138.8 mm** |
| Arm: plate 3 mm, 12 mm wide (18 mm at root), 3 × 8 mm rib underneath | first bending mode **~440 Hz** cantilever-only (v0.1: ~110 Hz) |
| Arm tip deflection at 3 N | 0.03 mm (v0.1: 0.47 mm) |
| Structure | Closed ring frame: perimeter bumper bars link neighboring spoke tabs |
| Plate footprint | 193 × 193 mm (fits 256 × 256 bed) |
| Est. printed frame | ~60.1 g (ducts 7.6 g, front ducts 7.3 g) |
| Est. takeoff weight (Tattu 3S 550) | **~195 g** (55 g under 250 g; the slicer runs a few g heavier than this estimate) |
| Battery position (solved for CG) | center X = +2.7 mm; **rear end against the pad stop** (X = −29.3 mm) |
| CG | on the motor centroid (±0.0 mm), ~15 mm above plate top |
| Fit checks | 14/14 pass (incl. bumper ↔ duct walls) — camera, nose, flow sensor height, board corners, duct gaps, rib vs screw heads, CG X/Y, battery vs props, battery vs camera at 0/10/20° |

## Parts
| File | Material | Qty | Orientation on the bed | Notes |
|---|---|---|---|---|
| `main_plate.stl` | PETG-CF | 1 | **Top face DOWN** (ribs pointing up) | Motor pads print flat on the bed. 4–5 walls, 40–50% gyroid |
| `duct.stl` | TPU 95A–98A | 4 | Tabs down (base band on the bed) | 3 walls, 100% infill, slow (~25 mm/s). No supports: the lip underside is 45°. The lip is a hollow ring by design (a sealed void inside); the slicer fills around it. Every STL is checked watertight with 0 non-manifold edges on export |
| `top_deck.stl` | PETG-CF | 1 | Flat | 3 walls, 30% infill |
| `battery_pad.stl` | TPU | 1 | Flat, ridges up | Anti-slip; sits on the deck under the battery. The stop's position comes from the CG model |
| `battery_pad_stop_back2.stl` / `_fwd2.stl` | TPU | 1 each | Flat, ridges up | Same pad with the stop 2 mm further back / forward. Print all three, keep the one that balances (lift the drone on two fingertips under the motor centroid) |
| `camera_mount_tilt00/10/20.stl` | TPU (or PETG) | 1 each | Base down | Print all three; swap to set camera angle. Screws come up from under the plate |
| `flow_mount.stl` | TPU | 1 | Flat base down | Bolts under the rear of the center body; clears stack screw heads |
| `coupon_hole_gauge.stl` | PETG-CF | 1 | Flat | 1.7 → 2.4 mm (notch = 1.7 end) |
| `coupon_arm.stl` | PETG-CF | 1 | Top face down | Real arm section: test motor fit, rib print quality, feel stiffness |
| `coupon_duct_ring.stl` | TPU | 1 | Flat | Prop clearance + TPU tuning (same cross-section as the duct, 11 mm tall) |

## Print order (do not skip the coupons)
1. **Dry filament.** PETG-CF ~65 °C 4–6 h; TPU ~50–55 °C 6+ h.
2. **Hole gauge (PETG-CF):** find which hole an M2 screw passes freely through (→ `m2_clear`) and which one an M2 screw self-taps firmly into (→ `m2_tap`). Update `PARAMS`.
3. **Arm coupon:** bolt an F1404 on with the included screws. Check the pattern (9×9 expected), that screws don't touch the windings (screw length!), and the center hole clears the shaft clip.
4. **Duct ring coupon (TPU):** put a D76 prop on a motor on the bench (no power) and spin it by hand inside the ring. Aim for an even 1.5–2 mm gap. Adjust `tip_gap`.
5. Print the **main plate**, then **4 ducts**, then deck and mounts.
6. **Weigh every printed part** → `docs/weights.md`. Compare with `report.json`.

## Starting slicer settings (tune on your Centauri Carbon 2)
| | PETG-CF | TPU 95A–98A |
|---|---|---|
| Nozzle | 0.4 mm hardened (stock on CC2) | 0.4 mm |
| Nozzle temp | 240–260 °C | 220–235 °C |
| Bed temp | 70–80 °C | 40–50 °C |
| Speed | 60–120 mm/s (limit volumetric flow ~10–12 mm³/s) | **20–40 mm/s**, volumetric ≤ 3–4 mm³/s |
| Retraction | Normal–low | Minimal (0–0.8 mm), slow |
| Cooling fan | 20–40% | 30–60% |
| Layer height | 0.2 mm | 0.2 mm |
| Chamber | Door/lid slightly open if you see heat creep | Open |
| Feeding | Normal | **Bypass the CANVAS unit**: feed from an external spool straight to the toolhead (see Elegoo's TPU guidance for the CC2) |
| Bed prep | Glue stick on textured PEI (PETG can bond too hard to smooth PEI) | Glue stick as a release layer |

## Wiring layout (v0.3)
- **Motor wires:** along the top of each arm → through the **wire notch** at the bottom of the duct wall (toward center) → FC motor pads. Zip tie around arm + rib at the edge notches.
- **Battery:** strap through the deck slots; leads exit the **rear**; XT30 sits in the deck rear notch. Push the battery back against the pad **stop** (sets CG).
- **RP1 receiver:** under the deck rear; T-antenna elements zip-tied to the side slots, angled out/down.
- **Wyvern antennas:** zip-tied to the rear slots, vertical-ish, spread apart.
- **MTF-01 + LED:** wires up through the flow-mount wire hole and the plate wire slot to the FC.
- **Re-run the script if you change the battery** (`batt_g`, `batt_l`): it re-solves the battery position and moves the stop.

## Mounting the ducts and battery
- **Ducts:** flat side of the plate up (ribs down). Motors go on first if you have them, so the motor wires can run through each duct's wire notch (the notch faces the centre). Set the duct on its motor with its 3 tabs over the 3 holes, then drive an **M2 × 6** (button or socket head) through each tab into the plate. The plate holes are 1.8 mm pilots: the screw cuts its own thread. Turn until the head seats, then stop; the duct is TPU, so over-tightening just squashes the tab. M2 × 8 also works.
- **Battery pad:** sits on the top deck, ridges up, its two slots over the deck's two strap slots and the stop at the **rear** (away from the camera). The strap goes down through both slots of pad and deck, so it holds the pad too; no glue needed.
- **Battery:** on the pad, leads to the rear, rear end pushed against the stop, strapped through the slots. Same position every flight = same balance.
- **Balance check:** lift the drone on two fingertips under the motor centroid (the middle of the 4 motors). Level = keep that pad. Nose drops = use the `stop_fwd2` pad; tail drops = `stop_back2`.

## Hardware for assembly
- **Motors:** the short M2 screws that come with them (must not reach the windings)
- **Ducts:** 12 × M2 × 6 (or × 8) from the top through the tab, into an M2 nut in the pocket under the plate
- **MTF-01:** 4 × M2 × 8 from the top through the board, a nylon nut on each as a spacer, into a nut in the pocket under the plate. Lenses down through the window, plug up
- **Stack (25.5 mm, from the Lystaii nylon kit):** M2 × 6 from under the plate into **10 mm** M-F standoffs → FC on its grommets → **6 mm** M-F → WiFiLink → about **16 mm** to the deck (15 mm + a nylon nut, or 10 + 6), leaving ~3 mm of air above the fan; nylon nuts on top. Deck lands ~35 mm above the plate top
- **M2 rubber grommets** for the FC (came with it)
- M2 × 6 for the camera mount (2)
- Battery strap 10–15 mm wide × 150–200 mm, anti-slip pad on top deck
- Zip ties for the antennas (top deck rear slots)

## MEASURE list (update PARAMS when parts arrive)
- [x] Motor bolt pattern: ~9–10 mm across → radial slots (v0.6)
- [x] Plate top → prop top 19 mm: inside the 22 mm duct, `duct_h` stays
- [x] FC 7.6 mm over parts, WiFiLink 2 16.5 mm → FC on 10 mm standoffs, deck 35 mm up (v0.7.1)
- [x] MTF-01: bare board, lenses 9.5 down, plug 3.4 up, holes through the board → bolts on the plate top (v0.7.1)
- [ ] M2 nut across flats (pockets are 4.2 mm for a 4.0 mm nut)
- [x] Camera 19.2 mm (v0.7)
- [x] Camera body depth 13.5 mm → `cam_depth` (1.2+ mm from the front duct walls, 2.9+ mm from the FC)
- [ ] LED strip size (`led_l`, `led_w`)

## Changelog
See `CHANGELOG.md`.
