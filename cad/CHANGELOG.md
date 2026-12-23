# Frame changelog

## v0.7.1 — MTF-01 bolts on top (from the photos), ribs back to 8 mm
- The MTF-01 turned out to be a bare 29.3 × 17 board: lens barrels ~9.5 mm below it, plug ~3.4 mm above, holes through the board. So it now **bolts flat on the plate top** (lenses down through a 19 × 10 window), on four M2 screws with a nylon nut on each as a 1.6 mm spacer, into hex nut pockets under the plate. The TPU cradle is gone.
- **Ribs back to 8 mm** (lenses 3.1 mm above the skid bottom). Arm stiffness back to 457 Hz.
- **FC on 10 mm standoffs** (+ grommet = 10.5 mm) so its underside parts clear the sensor's plug (0.9 mm). The board sits 1.95 mm inside the FC standoffs.
- **Deck at 35 mm** above the plate top: FC + WiFiLink (16.5) + a 3 mm gap so the fan can breathe from the sides.
- Takeoff estimate 194.8 g. All checks pass; every STL clean.

## v0.7 — built around the measured parts (MicoAir FC, MTF-01, WiFiLink 2, battery, camera)
- **MTF-01 flow sensor moves to the centre.** It's 29.3 × 17 × 14.1 mm, not the 4.5 mm-tall placeholder, so hung under the rear it would have hit the floor. It now drops through a window in the plate under the FC (top 1 mm above the plate, 0.6 mm under the FC's lowest parts) and sits in a **new TPU cradle** clamped by the four stack screws. No extra plate holes; the cradle can be reprinted to fit.
- **Ribs 8 → 13 mm** so the sensor (and cradle floor) clear the floor: lens ~3 mm up, cradle 1.3 mm above the skid bottom. Arms get stiffer too (first bending mode 457 → 789 Hz).
- **Stack 22 → 27.5 mm (plate top → deck bottom)**, from the measured FC (7.6 mm over parts, on 5 mm standoffs) and WiFiLink 2 (16.5 mm with fan).
- **Stack moved 1.4 mm back** (`stack_x`) to give the 19.2 mm camera room in front of the FC; the duct ↔ FC-corner check (2.0 mm) sets the limit.
- **Camera 14 → 19.2 mm**: pivot 11 → 13 mm up and 2.5 mm forward of the bracket centre. New checks for the camera body against the FC and the front duct walls at 0/10/20° (body depth assumed 17 mm until measured; up to ~17.5 mm passes).
- **Front ducts (`duct_front.stl`, print 2)**: the lip is cut back over 7–35° either side of the inner tab, where the camera's top corners pass. The wall stays. Rear ducts are unchanged (`duct.stl`, the 2 you already have).
- **Battery** from your measurement: 64 × 19 × 21.3 mm. Battery centre +2.7 mm, rear end at −29.3 mm.
- Old centre lightening windows and wire hole replaced by the sensor window. Old under-rear flow holes removed.
- Reprint: main plate, 2 front ducts, top deck (stack holes moved), battery pads, flow cradle, camera mount. All checks pass; every STL watertight with 0 non-manifold edges.

## v0.6.1 — duct screws use nuts
- **Duct screws couldn't be driven**: self-tapping M2 into 1.8 mm pilots in PETG-CF was too tight. Each duct-tab hole is now a 2.4 mm clearance hole with a **hex pocket on the underside that holds an M2 nut** (4.2 mm across flats, 1.4 mm deep; 1.6 mm of plate left above it). Screw from the top through the duct tab into the nut: M2 × 6 (or × 8).
- Rib start 22 → 29 mm so the inner duct nut can go in from below. That stretch is inside the centre body, so arm stiffness is unchanged (457 Hz first mode).
- New checks: nut pocket wall, inner nut ↔ rib start, plate left above the nut.
- Not final yet: the MTF-01 flow sensor is 14.5 mm tall per spec, not the 4.5 mm placeholder, so its mount moves in the next revision.

## v0.6 — motor slots (the motors didn't fit)
- **Fixed: motor screw holes were ~1.9 mm too far out.** The ZIP V2 1404's "9×9 mm" pattern is ~9–10 mm *across the motor* (hole to opposite hole); v0.5 put the holes on the corners of a 9 mm square (12.7 mm across). Each hole is now a **radial M2 slot** (2.4 mm wide) running from 4.3 to 6.4 mm off the motor centre, so it takes holes anywhere from 8.6 to 12.8 mm apart.
- Motor centre hole 5.5 → 4.6 mm, leaving a 0.8 mm web between it and the slots (shaft 1.5 mm + clip still clear). No lead-in chamfer on the motor slots: the motor seats on that face.
- New checks: slot ↔ centre hole web, screw head inside the pad edge.
- Motor weight from the real part (8.3 g, Lumenier ZIP V2 1404 4600KV). Takeoff estimate **198.5 g**.
- `coupon_arm.stl` has the same slots: print it first (a few minutes) and screw a motor to it before the full plate.
- Changed: `main_plate.stl`, `coupon_arm.stl`. Ducts, deck, pads and mounts are byte-identical to v0.5.3.

## v0.5.3 — real battery
- The CAD still used a placeholder 3S 650 (75 × 18 × 20 mm, 55 g). It now uses the Tattu R-Line 3S 550 that was bought (69 × 19 × 22 mm, 46 g). The CG solve moves the battery 0.9 mm forward and its rear end from −33.0 to **−29.1 mm**, so the **battery pad stop moves 3.9 mm forward**. Reprint the three battery pads; nothing else changed.
- Takeoff estimate 211.5 → **202.6 g**. Checks: all pass (taller battery clears the camera at 0/10/20°).
- README: how to mount the ducts and battery.

## v0.5.2 — easier screw holes in the plate
- **Holes were closing up on the flat side.** The plate prints top face down, so every hole starts in the first layer, where squish (elephant's foot) half-closes small holes.
- **45° lead-in at the top face of every plate hole:** 0.6 mm on the clearance holes (motor, stack, camera, flow, motor centre) and 0.9 mm on the duct-tab pilot holes, since the duct screws go in from that side. Every hole now opens to a 3.6 mm cone at the face, easy to see and to start a screw in.
- **Plate clearance holes 2.2 → 2.4 mm** (`plate_m2_clear`) so screws drop through without reaming. The duct-tab pilot stays 1.8 mm under the lead-in so the M2 still self-taps into the rib.
- Only `main_plate.stl` changed (24.3 g). Every other STL is byte-identical to v0.5.1. Checks: all pass, mesh watertight with 0 non-manifold edges.

## v0.5.1 — printable, lighter ducts
- **Fixed: `duct.stl` had 298 non-manifold edges** (slicers flag it). It was built from unions and cuts of coincident cylinders. The duct is now ONE revolved cross-section plus the tabs, and every exported STL is checked watertight with 0 non-manifold edges (the build stops if not).
- **Lighter duct: 10.0 → 7.6 g each (−9.6 g for four).** The wall is 0.8 mm (2 perimeters) between a 1.2 × 2.5 mm base band (same footprint, so the plate, motor spacing and every clearance check are unchanged) and the lip.
- **Hollow box-section lip:** same 3.2 mm outer radius as before, but a closed ring with a void (a 45° web, outer skirt and top cap) instead of a solid 2.0 × 2.5 block. It's stiffer for its weight, and the 45° underside prints without supports (the old lip was a 2 mm flat overhang).
- **Inlet chamfer** (1 mm) on the top inner edge of the bore: a small bellmouth.
- **Tabs** have rounded ends; the wire notch moved 0.5 mm outward (6.0 mm off the arm line) so it no longer nicks the inner tab.
- **Battery pad variants** `battery_pad_stop_back2` / `_fwd2`: the stop 2 mm either side of the CG solution, for when the real battery's length or weight differs from the catalogue value.
- All other STLs are byte-identical to v0.5 (plate, deck, mounts, nominal pad): no reprint needed. Printed frame ~63.9 g, takeoff ~211.6 g. Checks: all pass.

## v0.5 — no RC receiver
- RC receiver dropped (MAVLink now rides the Wyvern's wfb-ng link). Removed its 2.2 g from the CG model → solved battery position moves **1 mm rearward** (center X = +4.5 mm, rear end X = −33.0 mm), so the **battery pad stop moved 1 mm**. Reprint only `battery_pad.stl` if you already printed v0.4.
- The rear zip-tie slot pairs on the top deck now hold the Wyvern's two dipole antennas (geometry unchanged).
- All other STLs are byte-identical to v0.4. Takeoff estimate 221.2 g. Checks: all pass.

## v0.4 — lighter plate, crash structure
- **Plate 4.0 → 3.0 mm.** The rib carries the stiffness: arm first mode ~440 Hz (v0.3: ~500 Hz; v0.1: ~110 Hz), tip deflection 0.03 mm at 3 N. This is the cantilever-only estimate; the new perimeter ring makes the real frame stiffer still.
- **Perimeter bumper bars** (6 × 3 mm PETG-CF) link each motor's outer spoke tab to its neighbor's → the plate is now a **closed ring frame**. Wall hits load the ring instead of one arm; ducts are bolted to the ring at their outer tabs. Bars are offset 2.5 mm outward (4.6 mm clear of the duct walls). Each side can be turned off with `bumpers` (e.g. drop "front" if the bar shows in the camera view).
- **Stiffer duct lip:** 1.5 × 2.0 → 2.0 × 2.5 mm (holds the circle better after impacts).
- Plate footprint 193 × 193 mm (fits the 256 × 256 bed).
- Net weight: printed frame ~73.5 g (+0.8 g vs v0.3; the plate saving went into the ring and lips). Takeoff ~223.4 g.
- Checks: 14/14 pass (new: bumper ↔ duct walls).

## v0.3 — balance + wiring
- **Center-of-gravity model** (every part + electronics with real masses/positions). The script **solves the battery position** so the CG sits on the motor centroid: battery center at **X = +5.4 mm**, rear end at **X = −32.1 mm**. CG height ≈ 15 mm above the plate.
- **Battery stop** on the TPU pad at the solved rear-end position: push the battery back against it every time = same balance every flight.
- **Fixed (found while checking clearances):** top-deck rear corners sat ~2–3 mm above the prop tips. Deck and pad now have arcs trimmed around each prop disk (+3 mm). New check: battery/deck vs props.
- **Fixed:** motor wires along the arm would be pinched under the duct wall → **wire notch** (4.5 × 3 mm) in the bottom of each duct, beside the inner tab.
- **Zip-tie seats** on both edges of every arm (tie wraps arm + rib, holds motor wires).
- **XT30 lead notch** in the deck rear edge; **RP1 T-antenna** zip-tie slots on the deck sides; Wyvern antenna slots moved inboard clear of the prop arcs.
- Deck extended rearward (−32 → −38 mm) so the battery stop fits.
- Checks: 13/13 pass. Printed frame ~72.7 g, takeoff ~222.6 g.

## v0.2 — stiffness + fit fixes
**Why:** v0.1 arm analysis showed a first bending mode of ~110 Hz (too close to the motor/rotor vibration range) and 0.47 mm tip deflection at 3 N.
- Plate 3.5 → **4.0 mm**; arms 10 → **12 mm**, **tapered to 18 mm at the root**
- **3 × 8 mm rib under each arm** (T-section) → first mode **~500 Hz**, deflection 0.02 mm. Ribs double as landing skids that protect the flow sensor. (Thicker plate alone only reached ~145 Hz; the rib does the work.)
- Spokes 6 → 7 mm; inner duct-tab screw now threads through plate + rib
- **Fixed:** camera bracket overlapped the FC board → added a plate **nose**; bracket moved forward (1.0 mm clear of board, 1.5 mm clear of duct lip)
- **Fixed:** flow mount collided with stack screw heads → relocated pocket + head clearances; sensor now 1.1 mm above skid line
- **New:** camera mount variants 0° / 10° / 20° (integrated wedge, self-tap from below)
- **New:** TPU battery pad (ridged, anti-slip); top deck shortened at the front and offset rearward to clear the camera
- **New:** automatic fit checks + arm analysis in `report.json`
- Cost: printed frame ~64 → ~72.5 g; takeoff ~213 → ~222 g

## v0.1 — first parametric layout
- Option B: PETG-CF plate + 4 bolt-on TPU ducts, wheelbase 138.8 mm, ~64 g printed
