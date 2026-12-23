"""
Parametric 3" ducted indoor drone frame — v0.7
Generates STL + STEP for every printed part, test coupons, an arm stiffness
analysis and automatic fit/clearance checks.

Run:   python cad/drone_frame.py            (outputs to cad/out/)
Edit:  change values in PARAMS, rerun. Every part, check and number updates.

Conventions: +X = front, +Y = left, +Z = up (plate top face = Z 0..plate_t). Units = mm.
Values marked MEASURE are placeholders until checked with calipers on real parts.
"""
import json
import math
import os

import cadquery as cq

VERSION = "0.7"

# ----------------------------------------------------------------------------
# PARAMETERS
# ----------------------------------------------------------------------------
PARAMS = {
    # --- Props & ducts (Gemfan D76) ---
    "prop_d": 76.0,
    "tip_gap": 1.75,
    "duct_wall": 1.2,          # 3 perimeters @ 0.4: base band (sets the footprint / motor spacing)
    "duct_wall_thin": 0.8,     # v0.5.1: 2 perimeters for the wall between the base band and the lip
    "duct_inlet_chamfer": 1.0, # v0.5.1: rounded-off inlet edge at the top of the bore
    "duct_h": 22.0,            # MEASURE prop plane height on real motor+prop
    "duct_lip_w": 2.0,         # v0.4: stiffer lip (was 1.5)
    "duct_lip_h": 2.5,         # v0.4 (was 2.0)
    "duct_tab_t": 2.5,
    "duct_tab_w": 7.0,

    # --- Wiring (v0.3) ---
    "wire_notch_w": 4.5,       # gap in the bottom of each duct wall for motor wires
    "wire_notch_h": 3.0,
    "wire_notch_offset": 6.0,  # lateral offset from arm centerline (v0.5.1: 5.5 -> 6.0, clear of the tab)
    "tie_notch_r": 46.0,       # radius (from center) of zip-tie notches on arm edges
    "xt30_w": 10.5, "xt30_h": 5.5,   # MEASURE XT30 body (lead notch in deck rear)

    # --- Motors (Lumenier ZIP V2 1404 4600KV) ---
    # v0.6: the ZIP V2 1404's "9x9" holes are ~9-10 mm apart ACROSS the motor (corner to corner), not on a
    # 9 mm square (which put them ~1.9 mm too far out). Each hole is now a radial slot covering both.
    "motor_slot_r": (4.3, 6.4),   # slot centre runs from this radius to this one (opposite holes 8.6-12.8 mm)
    "motor_center_hole": 4.6,     # was 5.5 (shaft 1.5 mm + clip still clear); leaves a solid web between the slots and the centre hole
    "motor_pad_d": 20.0,
    "motor_d": 17.9, "motor_h": 16.6, "motor_g": 8.3, "prop_g": 3.0,

    # --- Stack (MicoAir743v2-AIO + Wyvern Link) ---
    "board_w": 36.0,
    "stack_pattern": 25.5,     # v0.7 confirmed from the photo (~25.4 c-c); 22.5 measured = between hole edges
    "stack_x": -1.4,           # v0.7: whole stack 1.4 mm back to give the 19 mm camera room (duct corner check limits it)
    # v0.7 measured: FC 7.6 mm over parts (board 1.2), on grommets; WiFiLink 2 16.5 mm with fan, 30.5 x 33 board
    "fc_standoff": 5.0,        # plate top -> FC board underside (M2 standoff + grommet)
    "fc_h": 7.6, "fc_pcb_t": 1.2, "fc_parts_bottom": 3.4,   # parts below the FC board (conservative split)
    "wyvern_h": 16.5, "stack_gap": 1.0,
    "stack_h": 27.5,           # plate top -> top deck bottom = 5 + (7.6 - 3.4) + 1 + 16.5 + ~0.8
    "screw_head_d": 4.0,       # M2 button/socket head (for clearance checks)

    # --- Fits ---
    "m2_clear": 2.2,           # tune with hole gauge
    "m2_tap": 1.8,             # tune with hole gauge
    "plate_m2_clear": 2.4,     # v0.5.2: plate clearance holes (were 2.2; the first layer squeezes them shut)
    "hole_chamfer": 0.6,       # v0.5.2: 45° lead-in where each plate hole meets the top face (the bed side)
    "tap_chamfer": 0.9,        # ...bigger on the duct-tab holes: those screws go in from the top

    # --- Main plate (PETG-CF) — v0.2 stiffened ---
    "plate_t": 3.0,            # v0.4: rib carries stiffness (v0.1 3.5, v0.2-0.3 4.0)
    "center_w": 46.0,
    "arm_w": 12.0,             # width at motor (v0.1: 10)
    "arm_root_w": 18.0,        # width at center body (tapered arm)
    "rib_w": 3.0,              # bottom rib under each arm (I/T-section)
    "rib_h": 13.0,             # rib depth below plate; doubles as landing skids (v0.7: 8 -> 13 so the MTF-01 lens clears the floor)
    "nut_af": 4.2,             # v0.6.1: M2 hex nut pocket under each duct-tab hole (nut 4.0 across flats + 0.2)
    "nut_pocket_h": 1.4,       # pocket depth into the plate underside (nut is 1.6 thick)
    "rib_start": 29.0,         # v0.6.1: was 22; starts past the inner duct nut (still inside the centre body)         # radius where rib starts (clears stack screw heads)
    "spoke_w": 7.0,            # v0.1: 6
    "spoke_pad_d": 7.5,
    "clearance": 3.0,
    "bumpers": ("front", "rear", "left", "right"),   # v0.4 perimeter bars linking neighboring spoke tabs
    "bumper_w": 6.0,
    "bumper_offset": 2.5,      # push bars outward from the tab-pad centers to clear the duct walls
    "nose_l": 9.0,             # plate extension in front of center body (camera seat)
    "nose_w": 19.0,

    # --- Top deck (PETG-CF) ---
    "deck_x_front": 18.0,      # front edge stops behind camera bracket
    "deck_x_rear": -38.0,       # v0.3: extended so the battery stop fits (corners trimmed clear of props)
    "deck_w": 36.0,
    "deck_t": 2.5,
    "strap_slot": (3.2, 17.0),
    "strap_slot_xs": (8.0, -22.0),

    # --- Camera mount ---
    "cam_w": 19.2,             # v0.7 measured: WiFiLink 2 camera is 19.2 x 19.2
    "cam_pivot_h": 13.0,       # v0.7: 19.2 cam needs its centre 13 mm up so its bottom clears the base
    "cam_pivot_dx": 2.5,       # v0.7: pivot 2 mm ahead of the base centre so the cam's back clears the FC
    "cam_depth": 17.0,         # MEASURE: camera body depth (back to front of the square body, not the lens)
    "duct_notch_center": 21.0, # v0.7: notch centre, degrees either side of the inner (centre-facing) tab
    "duct_notch_half": 14.0,   # v0.7: half-width (deg) of the lip notch on the two front ducts (camera corners)
    "cam_wall_t": 1.8,
    "cam_base_l": 12.0,
    "cam_x": 25.0,             # bracket center X
    "cam_tilts": (0, 10, 20),  # printed variants (degrees, nose up)

    # --- Flow sensor + LED mount (TPU) ---
    # v0.7 measured: 29.3 x 17.0, 14.1 from lens face to the top of the back; holes 24.3 x 12 (spec; measured ~24 x 11)
    "mtf_l": 29.3, "mtf_w": 17.0, "mtf_h": 14.1,
    "mtf_holes": (24.3, 12.0),
    "mtf_top_above_plate": 1.0,  # sensor sits in a centre window, top 1 mm above the plate top, under the FC
    "mtf_window_clear": 0.6,     # per side
    "led_l": 10.0, "led_w": 4.0,
    "flow_x": None,            # v0.7: = stack_x, centred under the FC (was -19, hung under the rear)
    "flow_base_t": 1.6,        # cradle floor under the sensor

    # --- Battery: Tattu R-Line 3S 550 XT30 (catalogue size/weight) ---
    "batt_l": 64.0, "batt_w": 19.0, "batt_h": 21.3, "batt_g": 46.0,   # v0.7 measured size (Tattu R-Line 3S 550); weight = catalogue
    "batt_x": None,            # None = solve automatically for CG on the motor centroid
    "cg_tolerance_mm": 2.0,
    # electronics masses (g) for the CG model
    "fc_g": 10.0, "wyvern_board_g": 13.8, "cam_g": 4.0, "rx_g": 0.0,  # v0.5: no RC receiver (MAVLink over the Wyvern)
    "mtf_g": 4.5, "led_g": 1.0,
    "xt30_lead_g": 6.0, "wiring_misc_g": 6.0,

    # --- Materials ---
    "rho_petg_cf": 1.30, "rho_tpu": 1.21,
    "fill_plate": 0.65, "fill_tpu": 1.0,
    "E_petg_cf_mpa": 3500.0,   # conservative printed-part modulus (flat, along lines)
}

P = PARAMS
P["flow_x"] = P["stack_x"] if P["flow_x"] is None else P["flow_x"]
P["duct_id"] = P["prop_d"] + 2 * P["tip_gap"]
P["duct_od"] = P["duct_id"] + 2 * P["duct_wall"]
board_half_diag = (P["board_w"] / 2) * math.sqrt(2)
P["r_motor"] = round(board_half_diag + P["duct_od"] / 2 + P["clearance"], 2)
P["wheelbase"] = round(2 * P["r_motor"], 1)
P["adjacent_motor_spacing"] = round(P["r_motor"] * math.sqrt(2), 1)
P["tab_hole_r"] = P["duct_od"] / 2 + 2.5
P["rib_end"] = P["r_motor"] - P["motor_pad_d"] / 2 - 1.0

MOTOR_ANGLES = [45, 135, 225, 315]
SPOKE_ANGLES = [180, 60, -60]

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)


def rot(wp, ang):
    return wp.rotate((0, 0, 0), (0, 0, 1), ang)


def polar(r, ang_deg):
    a = math.radians(ang_deg)
    return r * math.cos(a), r * math.sin(a)


def stack_pts():
    s, x0 = P["stack_pattern"] / 2, P["stack_x"]
    return [(x0 + s, s), (x0 + s, -s), (x0 - s, s), (x0 - s, -s)]


# ----------------------------------------------------------------------------
# PARTS
# ----------------------------------------------------------------------------
def bumper_bars():
    """(p1, p2, (motor_a, motor_b)) bar centerline endpoints for each enabled side."""
    r = P["r_motor"]
    bars = []
    for i, a in enumerate(MOTOR_ANGLES):
        b = MOTOR_ANGLES[(i + 1) % 4]
        side = {45: "left", 135: "rear", 225: "right", 315: "front"}[a]
        if side not in P["bumpers"]:
            continue
        ax, ay = polar(r, a); bx, by = polar(r, b)
        p1 = (ax + polar(P["tab_hole_r"], a + 60)[0], ay + polar(P["tab_hole_r"], a + 60)[1])
        p2 = (bx + polar(P["tab_hole_r"], b - 60)[0], by + polar(P["tab_hole_r"], b - 60)[1])
        mx_, my_ = (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2
        nrm = math.hypot(mx_, my_)
        ox, oy = mx_ / nrm * P["bumper_offset"], my_ / nrm * P["bumper_offset"]
        bars.append(((p1[0] + ox, p1[1] + oy), (p2[0] + ox, p2[1] + oy), (a, b)))
    return bars


def motor_mount_cut(t):
    """Centre hole + 4 radial M2 slots at 45° to the arm (local frame, motor at the origin, arm along +X)."""
    w = P["plate_m2_clear"]
    r0, r1 = P["motor_slot_r"]
    cut = cq.Workplane("XY").circle(P["motor_center_hole"] / 2).extrude(t)
    for k in range(4):
        a = 45 + 90 * k
        slot = (cq.Workplane("XY").center((r0 + r1) / 2, 0).slot2D(r1 - r0 + w, w).extrude(t)
                .rotate((0, 0, 0), (0, 0, 1), a))
        cut = cut.union(slot)
    return cut


def _lead_in(x, y, z_top, d, ch):
    """45° countersink cone at a hole's top-face end: d at depth ch below z_top, d + 2*ch at the face."""
    extra = 0.2                                  # poke out past the face: no coincident surfaces
    cone = cq.Solid.makeCone(d / 2, d / 2 + ch + extra, ch + extra, cq.Vector(x, y, z_top - ch),
                             cq.Vector(0, 0, 1))
    return cq.Workplane("XY").add(cone)


def mtf_window():
    c = 2 * P["mtf_window_clear"]
    return P["mtf_l"] + c, P["mtf_w"] + c


def mtf_z():
    """(lens face z, top z) of the MTF-01, plate underside = 0."""
    top = P["plate_t"] + P["mtf_top_above_plate"]
    return top - P["mtf_h"], top


def main_plate():
    t, r = P["plate_t"], P["r_motor"]
    body = (cq.Workplane("XY").rect(P["center_w"], P["center_w"]).extrude(t)
            .edges("|Z").fillet(5))
    # nose (camera seat)
    cw = P["center_w"] / 2
    nose = (cq.Workplane("XY").center(cw + P["nose_l"] / 2 - 2, 0)
            .rect(P["nose_l"] + 4, P["nose_w"]).extrude(t).edges("|Z").fillet(2))
    body = body.union(nose)

    for ang in MOTOR_ANGLES:
        rw, tw = P["arm_root_w"], P["arm_w"]
        arm = (cq.Workplane("XY").polyline([(0, -rw / 2), (r, -tw / 2), (r, tw / 2), (0, rw / 2)])
               .close().extrude(t))
        pad = cq.Workplane("XY").center(r, 0).circle(P["motor_pad_d"] / 2).extrude(t)
        part = arm.union(pad)
        for s in SPOKE_ANGLES:
            L = P["tab_hole_r"]
            sx, sy = polar(L / 2, s)
            spoke = (cq.Workplane("XY").center(r + sx, sy).rect(L, P["spoke_w"]).extrude(t)
                     .rotate((r + sx, sy, 0), (r + sx, sy, 1), s))
            ex, ey = polar(L, s)
            spad = cq.Workplane("XY").center(r + ex, ey).circle(P["spoke_pad_d"] / 2).extrude(t)
            part = part.union(spoke).union(spad)
        # bottom rib with 45° tapered ends (profile in XZ, extruded across Y)
        rs, re_, rh = P["rib_start"], P["rib_end"], P["rib_h"]
        rib = (cq.Workplane("XZ").polyline([(rs, 0), (re_, 0), (re_ - rh * 0.8, -rh), (rs + rh * 0.8, -rh)])
               .close().extrude(P["rib_w"] / 2, both=True))
        part = part.union(rib)
        body = body.union(rot(part, ang))

    # perimeter bumper bars: tie each motor's outer spoke tab to its neighbor's (closed ring frame)
    for p1, p2, _ in bumper_bars():
        mx_, my_ = (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2
        L = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        ang_b = math.degrees(math.atan2(p2[1] - p1[1], p2[0] - p1[0]))
        bar = (cq.Workplane("XY").center(mx_, my_).rect(L, P["bumper_w"]).extrude(t)
               .rotate((mx_, my_, 0), (mx_, my_, 1), ang_b))
        body = body.union(bar)

    zlo, depth = -P["rib_h"], P["rib_h"] + t
    pts_tab = []
    for ang in MOTOR_ANGLES:
        mx, my = polar(r, ang)
        body = body.cut(motor_mount_cut(t).rotate((0, 0, 0), (0, 0, 1), ang).translate((mx, my, 0)))
        for s in SPOKE_ANGLES:
            ex, ey = polar(P["tab_hole_r"], ang + s)
            pts_tab.append((mx + ex, my + ey))
    # v0.6.1: duct screws no longer self-tap (1.8 mm pilots in PETG-CF were too tight to drive).
    # Clearance hole + a hex pocket underneath that holds an M2 nut.
    body = body.cut(cq.Workplane("XY").pushPoints(pts_tab).circle(P["plate_m2_clear"] / 2).extrude(t))
    nut_d = P["nut_af"] / math.cos(math.radians(30))
    body = body.cut(cq.Workplane("XY", origin=(0, 0, -0.2)).pushPoints(pts_tab)
                    .polygon(6, nut_d).extrude(P["nut_pocket_h"] + 0.2))

    cam = [(P["cam_x"], 6), (P["cam_x"], -6)]
    flow = []     # v0.7: the flow cradle hangs from the stack screws, no holes of its own
    body = body.cut(cq.Workplane("XY").pushPoints(stack_pts() + cam + flow)
                    .circle(P["plate_m2_clear"] / 2).extrude(t))
    # The plate prints top face DOWN, so every hole starts in the first layer, where squish half-closes
    # small holes ("they barely show on the flat side"). A 45° lead-in cone at the top face fixes that
    # and gives the screw a start.
    c, ct = P["hole_chamfer"], P["tap_chamfer"]
    # (not on the motor slots: the motor seats on that face and its screws come from below)
    for pts, d, ch in ((stack_pts() + cam + flow, P["plate_m2_clear"], c), (pts_tab, P["plate_m2_clear"], ct)):
        for (x, y) in pts:
            body = body.cut(_lead_in(x, y, t, d, ch))
    # v0.7: centre window for the MTF-01 (it passes through the plate, lens down); also the wire pass-through
    wl, ww = mtf_window()
    body = body.cut(cq.Workplane("XY").center(P["flow_x"], 0).rect(wl, ww).extrude(t).edges("|Z").fillet(1.0))
    # zip-tie seats: small notches on both arm edges (tie wraps the whole arm + rib, holds motor wires)
    tr = P["tie_notch_r"]
    w_at = P["arm_root_w"] + (P["arm_w"] - P["arm_root_w"]) * tr / r
    for ang in MOTOR_ANGLES:
        for side in (1, -1):
            nx, ny = tr, side * w_at / 2
            notch = cq.Workplane("XY").center(nx, ny).rect(1.8, 2.0).extrude(t)
            body = body.cut(rot(notch, ang))
    return body


def _duct_body(hgt):
    """Wall + base band + lip as ONE revolved profile (v0.5.1).

    v0.5 built the duct from unions and cuts of coincident cylinders, which left 298 non-manifold edges
    in the STL (slicers complain). A single revolved cross-section can't do that. Cross-section (r, z):
      base band  1.2 x 2.5 at the bottom (same footprint as before, the tabs join here)
      wall       0.8 thick up to the lip (was 1.2 all the way)
      lip        a hollow box ring: 45 deg web out to the old lip radius, outer skirt, top cap. Stiffer
                 for its weight than the old solid 2.0 x 2.5 block, and the 45 deg underside prints
                 without supports (the old lip was a 2 mm flat overhang).
      inlet      the top inner edge is chamfered (a small bellmouth)."""
    ri = P["duct_id"] / 2
    w0, t, c = P["duct_wall"], P["duct_wall_thin"], P["duct_inlet_chamfer"]
    band_h, lip_h = P["duct_tab_t"], P["duct_lip_h"]
    r_lip = ri + w0 + P["duct_lip_w"]
    z_flare = hgt - lip_h - (r_lip - ri - t)
    outer = [(ri, 0), (ri + w0, 0), (ri + w0, band_h), (ri + t, band_h + (w0 - t)),
             (ri + t, z_flare), (r_lip, hgt - lip_h), (r_lip, hgt), (ri + c, hgt), (ri, hgt - c)]
    body = cq.Workplane("XZ").polyline(outer).close().revolve(360, (0, 0, 0), (0, 1, 0))
    d45 = t * math.sqrt(2)
    void = [(ri + t, z_flare + d45), (r_lip - t, hgt - lip_h + d45 - t), (r_lip - t, hgt - t),
            (ri + t, hgt - t)]
    return body.cut(cq.Workplane("XZ").polyline(void).close().revolve(360, (0, 0, 0), (0, 1, 0)))


def duct():
    ri, hgt = P["duct_id"] / 2, P["duct_h"]
    d = _duct_body(hgt)
    r0 = ri + P["duct_wall"] / 2                # tabs start inside the base band: no touching faces
    for s in SPOKE_ANGLES:
        hx, hy = polar(P["tab_hole_r"], s)
        L = P["tab_hole_r"] - r0
        cx, cy = polar(r0 + L / 2, s)
        tab = (cq.Workplane("XY").center(cx, cy).rect(L, P["duct_tab_w"]).extrude(P["duct_tab_t"])
               .rotate((cx, cy, 0), (cx, cy, 1), s))
        tab = tab.union(cq.Workplane("XY").center(hx, hy).circle(P["duct_tab_w"] / 2).extrude(P["duct_tab_t"]))
        d = d.union(tab)
        d = d.cut(cq.Workplane("XY").center(hx, hy).circle(P["m2_clear"] / 2).extrude(P["duct_tab_t"] + 1)
                  .translate((0, 0, -0.5)))
    # wire notch through the base band where the motor wires leave along the arm, beside the inner tab
    ang = 180 + math.degrees(math.atan2(P["wire_notch_offset"], ri))
    nx, ny = polar(ri + P["duct_wall"] / 2, ang)
    notch = (cq.Workplane("XY").center(nx, ny).rect(P["duct_wall"] * 5, P["wire_notch_w"])
             .extrude(P["wire_notch_h"] + 0.5).translate((0, 0, -0.5))
             .rotate((nx, ny, 0), (nx, ny, 1), ang))
    return d.cut(notch)


def duct_front():
    """v0.7: the two front ducts lose a short stretch of lip either side of the inner tab, where the 19 mm
    camera's top corners pass. The wall stays; only the lip box outside it is cut."""
    d = duct()
    ri, t = P["duct_id"] / 2, P["duct_wall_thin"]
    r_lip = ri + P["duct_wall"] + P["duct_lip_w"]
    hgt, lip_h = P["duct_h"], P["duct_lip_h"]
    z0 = hgt - lip_h - (r_lip - ri - t) - 0.5
    r_in = ri + t + 0.4                         # keep the wall + 0.4 of the cap: no coincident faces
    half = P["duct_notch_half"]
    for c in (180 + P["duct_notch_center"], 180 - P["duct_notch_center"]):
        a0, a1 = math.radians(c - half), math.radians(c + half)
        n = 24
        outer = [((r_lip + 1) * math.cos(a0 + (a1 - a0) * k / n), (r_lip + 1) * math.sin(a0 + (a1 - a0) * k / n))
                 for k in range(n + 1)]
        inner = [(r_in * math.cos(a1 - (a1 - a0) * k / n), r_in * math.sin(a1 - (a1 - a0) * k / n)) for k in range(n + 1)]
        sector = cq.Workplane("XY", origin=(0, 0, z0)).polyline(outer + inner).close().extrude(hgt - z0 + 1)
        d = d.cut(sector)
    return d


def prop_keepout(h, margin=3.0, z0=-1.0):
    """Cylinders over each prop disk (+margin): nothing on the deck may sit above the props."""
    pts = [polar(P["r_motor"], a) for a in MOTOR_ANGLES]
    return (cq.Workplane("XY", origin=(0, 0, z0)).pushPoints(pts)
            .circle(P["prop_d"] / 2 + margin).extrude(h + 10))


def top_deck():
    t = P["deck_t"]
    xf, xr = P["deck_x_front"], P["deck_x_rear"]
    cx, L = (xf + xr) / 2, xf - xr
    deck = (cq.Workplane("XY").center(cx, 0).rect(L, P["deck_w"]).extrude(t).edges("|Z").fillet(4))
    deck = deck.cut(prop_keepout(t))
    deck = deck.cut(cq.Workplane("XY").pushPoints(stack_pts()).circle(P["m2_clear"] / 2).extrude(t))
    sx, sy = P["strap_slot"]
    deck = deck.cut(cq.Workplane("XY").pushPoints([(x, 0) for x in P["strap_slot_xs"]]).rect(sx, sy).extrude(t))
    zx = xr + 4
    deck = deck.cut(cq.Workplane("XY").pushPoints([(zx, 8), (zx, -8), (zx + 5, 8), (zx + 5, -8)])
                    .rect(1.6, 3.5).extrude(t))
    deck = deck.cut(cq.Workplane("XY").center(-7, 0).rect(14, 14).extrude(t).edges("|Z").fillet(2))
    # XT30 lead notch in the rear edge (battery lead + FC pigtail meet here)
    deck = deck.cut(cq.Workplane("XY").center(xr, 0).rect(6, P["xt30_w"] - 2).extrude(t))
    # Antenna zip-tie slot pairs on both sides near the rear (v0.5: hold the Wyvern's two dipoles; was RP1)
    for y in (1, -1):
        deck = deck.cut(cq.Workplane("XY").pushPoints([(xr + 12, y * (P["deck_w"] / 2 - 5)),
                                                       (xr + 17, y * (P["deck_w"] / 2 - 5))])
                        .rect(3.5, 1.6).extrude(t))
    return deck


def battery_pad(stop_shift=0.0):
    """TPU anti-slip pad for the top deck: same outline + strap slots, ridges across Y.
    stop_shift: move the battery stop (mm, + = forward). The stop position comes from the CG model, which
    uses the battery's catalogue size and weight; printed ±2 mm variants let you pick by balancing."""
    xf, xr = P["deck_x_front"], P["deck_x_rear"]
    cx, L = (xf + xr) / 2, xf - xr
    pad = cq.Workplane("XY").center(cx, 0).rect(L - 2, P["batt_w"] + 6).extrude(1.0)
    pad = pad.cut(prop_keepout(1.0))
    x = xr + 4
    while x < xf - 3:
        pad = pad.union(cq.Workplane("XY", origin=(0, 0, 1.0)).center(x, 0).rect(1.0, P["batt_w"] + 4).extrude(0.6))
        x += 3.0
    pad = pad.cut(prop_keepout(4.0))
    # battery locator stop at the battery's rear end (from the CG solve)
    stop_x = P["batt_x_solved"] - P["batt_l"] / 2 - 1.0 + stop_shift
    if xr + 1 < stop_x < xf - 1:
        pad = pad.union(cq.Workplane("XY", origin=(0, 0, 1.0)).center(stop_x, 0).rect(2.0, P["batt_w"]).extrude(3.0))
    sx, sy = P["strap_slot"]
    pad = pad.cut(cq.Workplane("XY").pushPoints([(sx_, 0) for sx_ in P["strap_slot_xs"]])
                  .rect(sx + 0.6, sy + 0.6).extrude(2.0))
    return pad.cut(cq.Workplane("XY").pushPoints(stack_pts()).circle(2.6).extrude(2.0))   # clear stack screw heads


def camera_bracket_flat():
    w, wt, ph, bl = P["cam_w"], P["cam_wall_t"], P["cam_pivot_h"], P["cam_base_l"]
    inner = w + 0.4
    base_t = 2.5
    b = cq.Workplane("XY").rect(bl, inner + 2 * wt).extrude(base_t)
    wall_h = ph + 5
    for side in (1, -1):
        y = side * (inner / 2 + wt / 2)
        wall = cq.Workplane("XY").center(0, y).rect(bl, wt).extrude(wall_h)
        pivot = (cq.Workplane("XZ", origin=(0, y + side * wt, 0)).center(P["cam_pivot_dx"], ph)
                 .circle(P["m2_clear"] / 2).extrude(wt * 2 * side))
        b = b.union(wall).cut(pivot)
    return b, inner + 2 * wt, wall_h


def camera_mount(tilt_deg=0):
    """Bracket on an integrated wedge. Screws come up from under the plate (self-tap into the wedge)."""
    b, width, wall_h = camera_bracket_flat()
    bl = P["cam_base_l"]
    if tilt_deg:
        # pivot about the rear-bottom edge, nose up
        b = b.rotate((-bl / 2, 0, 0), (-bl / 2, 1, 0), -tilt_deg)
        rise = bl * math.tan(math.radians(tilt_deg))
        wedge = (cq.Workplane("XZ").polyline([(-bl / 2, 0), (bl / 2, 0), (bl / 2, rise + 0.5), (-bl / 2, 0.5)])
                 .close().extrude(width / 2, both=True))
        b = b.union(wedge)
    hole_h = 2.5 + bl * math.tan(math.radians(tilt_deg)) + 1
    return b.cut(cq.Workplane("XY").pushPoints([(0, 6), (0, -6)]).circle(P["m2_tap"] / 2).extrude(min(hole_h, 6)))


def flow_mount():
    """v0.7 TPU cradle for the MTF-01 at the centre of the drone. The sensor drops through the plate window,
    lens down, and sits on this cradle's floor (screwed through its 4 holes). Two side walls run up to the
    plate underside along the window's long edges; four ears under the plate are clamped by the FC stack
    screws, so the plate needs no extra holes and this part can be reprinted to suit.
    Local frame: plate underside at Z=0, sensor centre at (flow_x, 0)."""
    L, W = P["mtf_l"] + 0.4, P["mtf_w"] + 0.4
    hx, hy = P["mtf_holes"]
    bt, wall = P["flow_base_t"], 1.6
    z_lens, _ = mtf_z()
    zb = z_lens - bt                                   # cradle bottom
    # floor: frame under the lens face, open in the middle for the lens + laser
    floor = (cq.Workplane("XY", origin=(0, 0, zb)).rect(L + 2 * wall, W + 2 * wall).extrude(bt)
             .edges("|Z").fillet(1.5))
    floor = floor.cut(cq.Workplane("XY", origin=(0, 0, zb)).rect(hx - 4.4, hy - 4.6).extrude(bt))
    floor = floor.cut(cq.Workplane("XY", origin=(0, 0, zb))
                      .pushPoints([(sx * hx / 2, sy * hy / 2) for sx in (1, -1) for sy in (1, -1)])
                      .circle(P["m2_clear"] / 2).extrude(bt))
    # side walls up to the plate underside (outside the window's long edges)
    wy0 = mtf_window()[1] / 2                          # wall inner face = window edge
    h = -zb
    walls = None
    for sy in (1, -1):
        wpart = (cq.Workplane("XY", origin=(0, 0, zb)).center(0, sy * (wy0 + wall / 2))
                 .rect(L - 2, wall).extrude(h))
        walls = wpart if walls is None else walls.union(wpart)
    # ears under the plate at the stack holes
    s = P["stack_pattern"] / 2
    ears = None
    for sx in (1, -1):
        for sy in (1, -1):
            e = (cq.Workplane("XY", origin=(0, 0, -bt)).center(sx * s, sy * (s + wy0) / 2 + sy * 0.4)
                 .rect(7.0, s - wy0 + 4.0).extrude(bt))
            e = e.union(cq.Workplane("XY", origin=(0, 0, -bt)).center(sx * s, sy * s).circle(3.5).extrude(bt))
            e = e.cut(cq.Workplane("XY", origin=(0, 0, -bt)).center(sx * s, sy * s)
                      .circle(P["plate_m2_clear"] / 2).extrude(bt))
            ears = e if ears is None else ears.union(e)
    # sensor body room between the walls (walls sit outside the window, so only trim what pokes in)
    m = floor.union(walls).union(ears)
    m = m.cut(cq.Workplane("XY", origin=(0, 0, z_lens)).rect(L, W).extrude(-zb + 1))
    # downward LED pocket on the rear end of the floor
    lx = -(L / 2 + wall + P["led_w"] / 2 + 1.0)
    led = (cq.Workplane("XY", origin=(0, 0, zb)).center(lx, 0).rect(P["led_w"] + 2.4, P["led_l"] + 2.4).extrude(bt + 1.2)
           .cut(cq.Workplane("XY", origin=(0, 0, zb + 0.6)).center(lx, 0).rect(P["led_w"], P["led_l"]).extrude(bt + 1.2))
           .cut(cq.Workplane("XY", origin=(0, 0, zb)).center(lx, 0).rect(P["led_w"] - 1.2, P["led_l"] - 1.2).extrude(1.0)))
    return m.union(led)


# --- Test coupons -------------------------------------------------------------
def coupon_hole_gauge():
    sizes = [1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4]
    bar = cq.Workplane("XY").rect(8 * len(sizes) + 6, 10).extrude(4.0)
    x0 = -(8 * (len(sizes) - 1)) / 2
    for i, d in enumerate(sizes):
        bar = bar.cut(cq.Workplane("XY").center(x0 + 8 * i, 0).circle(d / 2).extrude(4.0))
    return bar.cut(cq.Workplane("XY").center(x0 - 6, 5).rect(3, 3).extrude(4.0))


def coupon_arm():
    """Short arm section (pad + tapered arm + rib) to test motor fit and feel stiffness."""
    t = P["plate_t"]
    pad = cq.Workplane("XY").circle(P["motor_pad_d"] / 2).extrude(t)
    arm = cq.Workplane("XY").polyline([(-30, -P["arm_root_w"] / 2 * 0.8), (0, -P["arm_w"] / 2),
                                       (0, P["arm_w"] / 2), (-30, P["arm_root_w"] / 2 * 0.8)]).close().extrude(t)
    rh = P["rib_h"]
    rib = (cq.Workplane("XZ").polyline([(-30, 0), (-11, 0), (-11 - rh * 0.8, -rh), (-30, -rh)])
           .close().extrude(P["rib_w"] / 2, both=True))
    c = pad.union(arm).union(rib)
    return c.cut(motor_mount_cut(t))


def coupon_duct_ring():
    return _duct_body(11.0)          # same base band, thin wall and hollow lip, just short


# ----------------------------------------------------------------------------
# ANALYSIS & CHECKS
# ----------------------------------------------------------------------------
def arm_section(t, w, rib_w, rib_h):
    parts = [(w, t, rib_h + t / 2)] + ([(rib_w, rib_h, rib_h / 2)] if rib_h > 0 else [])
    A = sum(b * h for b, h, _ in parts)
    zc = sum(b * h * z for b, h, z in parts) / A
    I = sum(b * h ** 3 / 12 + b * h * (z - zc) ** 2 for b, h, z in parts)
    return A, I


def arm_analysis(t, w, rib_w, rib_h, label):
    """Cantilever from the center-body edge to the motor. Tip mass = motor + prop + screws."""
    L = P["r_motor"] - (P["center_w"] / 2 * math.sqrt(2) - 2.0)
    A, I = arm_section(t, w, rib_w, rib_h)
    k = 3 * P["E_petg_cf_mpa"] * I / L ** 3           # N/mm
    arm_g = A * L * P["rho_petg_cf"] / 1000 * P["fill_plate"]
    m = (P["motor_g"] + P["prop_g"] + 1.0 + 0.24 * arm_g) / 1000
    f = math.sqrt(k * 1000 / m) / (2 * math.pi)
    return {"variant": label, "I_mm4": round(I, 1), "tip_deflection_mm_at_3N": round(3.0 / k, 3),
            "first_bending_mode_hz": round(f), "free_length_mm": round(L, 1)}


def circle_clear(px, py, cx, cy, rad):
    return math.hypot(px - cx, py - cy) - rad


def checks():
    out = []
    r = P["r_motor"]
    duct_outer = P["duct_od"] / 2 + P["duct_lip_w"]
    front_duct = polar(r, 45)
    # 1. camera bracket corners vs front ducts
    w = P["cam_w"] + 0.4 + 2 * P["cam_wall_t"]
    xb0, xb1 = P["cam_x"] - P["cam_base_l"] / 2, P["cam_x"] + P["cam_base_l"] / 2
    br_top = P["plate_t"] + P["cam_pivot_h"] + 5
    rad = min(math.hypot(x - front_duct[0], w / 2 - front_duct[1]) for x in (xb0, xb1))
    lip_z = duct_lip_bottom_at(rad)
    ref = duct_outer if (lip_z is not None and br_top > lip_z) else P["duct_od"] / 2
    worst = rad - ref
    out.append(("camera bracket ↔ duct (wall, or lip if it reaches it)", round(worst, 2), worst >= 0.5))
    # 2. camera bracket vs FC board edge
    gap = xb0 - (P["stack_x"] + P["board_w"] / 2)
    out.append(("camera bracket ↔ FC board edge (X)", round(gap, 2), gap >= 0.5))
    # 2b. camera body (cam_depth assumed until measured) vs FC, duct walls; lip handled by the front-duct notch
    fc_lo = P["plate_t"] + P["fc_standoff"] - P["fc_parts_bottom"]
    fc_hi = P["plate_t"] + P["fc_standoff"] + P["fc_h"] - P["fc_parts_bottom"]
    notch_need = 0.0
    for tilt in P["cam_tilts"]:
        cs = camera_corners(tilt)
        back_lo = [c for c in cs if c[2] < fc_hi + 0.5]
        fc_gap = min(c[0] for c in back_lo) - (P["stack_x"] + P["board_w"] / 2) if back_lo else 99
        out.append((f"camera body ↔ FC front edge ({tilt}°)", round(fc_gap, 2), fc_gap >= 0.5))
        wall = min(math.hypot(c[0] - front_duct[0], c[1] - front_duct[1]) for c in cs) - P["duct_od"] / 2
        out.append((f"camera body ↔ front duct wall ({tilt}°)", round(wall, 2), wall >= 0.5))
        for c in cs:
            rr = math.hypot(c[0] - front_duct[0], abs(c[1]) - front_duct[1])
            lz = duct_lip_bottom_at(rr - 0.5)
            if lz is not None and c[2] > lz:
                az = math.degrees(math.atan2(abs(c[1]) - front_duct[1], c[0] - front_duct[0])) - 45
                notch_need = max(notch_need, abs((az % 360) - 180))
    lo, hi = P["duct_notch_center"] - P["duct_notch_half"], P["duct_notch_center"] + P["duct_notch_half"]
    out.append(("camera corners inside the front-duct lip notch", round(hi - notch_need, 2),
                notch_need == 0 or lo <= notch_need <= hi - 2))
    # 3. nose vs ducts
    nx = P["center_w"] / 2 + P["nose_l"]
    nclear = circle_clear(nx, P["nose_w"] / 2, *front_duct, P["duct_od"] / 2)   # plate level: wall, not lip
    out.append(("plate nose ↔ duct wall", round(nclear, 2), nclear >= 1.0))
    # 4. flow sensor + cradle above the skid bottom; sensor top under the FC's lowest parts
    z_lens, z_top = mtf_z()
    low = z_lens - P["flow_base_t"]
    out.append(("flow cradle bottom above skid bottom", round(low + P["rib_h"], 2), low + P["rib_h"] >= 1.0))
    fc_low = P["plate_t"] + P["fc_standoff"] - P["fc_parts_bottom"]
    out.append(("MTF-01 top ↔ FC underside parts", round(fc_low - z_top, 2), fc_low - z_top >= 0.5))
    # 4b. window between the stack holes, stack fits under the deck
    wl, ww = mtf_window()
    s = P["stack_pattern"] / 2
    wwall = s - P["plate_m2_clear"] / 2 - P["hole_chamfer"] - ww / 2
    out.append(("sensor window ↔ stack hole (plate web)", round(wwall, 2), wwall >= 1.5))
    need = P["fc_standoff"] + (P["fc_h"] - P["fc_parts_bottom"]) + P["stack_gap"] + P["wyvern_h"]
    out.append(("FC + WiFiLink fit under the deck", round(P["stack_h"] - need, 2), P["stack_h"] - need >= 0.5))
    # 5. ducts ↔ board corners
    hb, x0 = P["board_w"] / 2, P["stack_x"]
    dclear = min(circle_clear(x0 + hb, hb, *front_duct, P["duct_od"] / 2),
                 circle_clear(x0 - hb, hb, *polar(r, 135), P["duct_od"] / 2))
    out.append(("duct ↔ FC board corner", round(dclear, 2), dclear >= 2.0))
    # 6. adjacent ducts (lips) don't touch
    adj = P["adjacent_motor_spacing"] - 2 * duct_outer
    out.append(("adjacent duct lips gap", round(adj, 2), adj >= 2.0))
    # 8. bumper bars clear of duct walls: sample the bar's inner edge, ignore the ends inside the tab pads
    if P["bumpers"]:
        worst = 99
        for p1, p2, (a, b) in bumper_bars():
            L = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            ux, uy = (p2[0] - p1[0]) / L, (p2[1] - p1[1]) / L
            mx_, my_ = (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2
            nx, ny = -uy, ux
            if nx * mx_ + ny * my_ > 0:
                nx, ny = -nx, -ny
            for k in range(1, 40):
                f = k / 40
                if f * L < P["spoke_pad_d"] or (1 - f) * L < P["spoke_pad_d"]:
                    continue
                px = p1[0] + ux * f * L + nx * P["bumper_w"] / 2
                py = p1[1] + uy * f * L + ny * P["bumper_w"] / 2
                for m_ in (a, b):
                    worst = min(worst, circle_clear(px, py, *polar(r, m_), P["duct_od"] / 2))
        out.append(("bumper bar ↔ duct walls", round(worst, 2), worst >= 0.5))
    # 6a. duct nut pockets: wall to the spoke pad edge, rib starts past the inner nut
    nut_d = P["nut_af"] / math.cos(math.radians(30))
    wall = P["spoke_pad_d"] / 2 - nut_d / 2
    out.append(("duct nut pocket ↔ spoke pad edge", round(wall, 2), wall >= 1.0))
    inner_r = P["r_motor"] - P["tab_hole_r"]
    gap = P["rib_start"] - (inner_r + nut_d / 2)
    out.append(("inner duct nut ↔ rib start", round(gap, 2), gap >= 0.5))
    under = P["plate_t"] - P["nut_pocket_h"]
    out.append(("plate left above duct nut", round(under - 1.4, 2), under >= 1.4))

    # 6b. motor slots: solid web to the centre hole, room for the screw heads under the pad
    r0, r1 = P["motor_slot_r"]
    web = r0 - P["plate_m2_clear"] / 2 - P["motor_center_hole"] / 2
    out.append(("motor slot ↔ centre hole web", round(web, 2), web >= 0.75))
    head_out = r1 + P["screw_head_d"] / 2 - P["motor_pad_d"] / 2
    out.append(("motor screw head inside pad edge (at slot end)", round(-head_out, 2), head_out <= 0.5))

    # 7. rib starts clear of stack screw heads
    s_r = math.hypot(abs(P["stack_x"]) + P["stack_pattern"] / 2, P["stack_pattern"] / 2) + P["screw_head_d"] / 2
    out.append(("rib start ↔ stack screw heads", round(P["rib_start"] - s_r, 2), P["rib_start"] - s_r >= 0.5))
    return [{"check": c, "margin_mm": m, "pass": ok} for c, m, ok in out]


# ----------------------------------------------------------------------------
# CENTER OF GRAVITY
# ----------------------------------------------------------------------------
def com(wp):
    c = cq.Shape.centerOfMass(wp.val())
    return c.x, c.y, c.z


def mass(wp, material):
    rho = P["rho_petg_cf"] if material == "PETG-CF" else P["rho_tpu"]
    fill = P["fill_plate"] if material == "PETG-CF" else P["fill_tpu"]
    return wp.val().Volume() / 1000.0 * rho * fill


def cg_items(batt_x):
    t = P["plate_t"]
    deck_z = t + P["stack_h"]
    items = []
    plate = main_plate(); items.append(("main plate", mass(plate, "PETG-CF"), com(plate)))
    d = duct(); dm = mass(d, "TPU"); dz = com(d)[2] + t
    for ang in MOTOR_ANGLES:
        mx, my = polar(P["r_motor"], ang)
        items.append((f"duct {ang}", dm, (mx, my, dz)))          # duct COM ~ on its axis
        items.append((f"motor+prop {ang}", P["motor_g"] + P["prop_g"], (mx, my, t + P["motor_h"] / 2)))
    fc_z = t + P["fc_standoff"] + P["fc_pcb_t"] / 2
    items.append(("FC", P["fc_g"], (P["stack_x"], 0, fc_z)))
    items.append(("Wyvern board", P["wyvern_board_g"], (P["stack_x"], 0, t + P["stack_h"] - P["wyvern_h"] / 2)))
    items.append(("camera", P["cam_g"], (P["cam_x"] + 2, 0, t + 2.5 + P["cam_pivot_h"])))
    cm = camera_mount(10); items.append(("camera mount", mass(cm, "TPU"), (P["cam_x"], 0, t + 8)))
    fm = flow_mount(); items.append(("flow mount", mass(fm, "TPU"), (P["flow_x"], 0, com(fm)[2])))
    items.append(("MTF-01 + LED", P["mtf_g"] + P["led_g"], (P["flow_x"], 0, sum(mtf_z()) / 2)))
    td = top_deck(); x, y, z = com(td); items.append(("top deck", mass(td, "PETG-CF"), (x, y, z + deck_z)))
    items.append(("XT30 + lead", P["xt30_lead_g"], (P["deck_x_rear"], 0, deck_z)))
    items.append(("wiring/screws", P["wiring_misc_g"], (0, 0, t + 3)))
    items.append(("battery", P["batt_g"], (batt_x, 0, deck_z + P["deck_t"] + 1.6 + P["batt_h"] / 2)))
    return items


def cg_of(items):
    M = sum(m for _, m, _ in items)
    return M, tuple(sum(m * c[i] for _, m, c in items) / M for i in range(3))


def solve_battery_x():
    if P["batt_x"] is not None:
        return P["batt_x"]
    items = cg_items(0.0)
    mx = sum(m * c[0] for n, m, c in items if n != "battery")
    return round(-mx / P["batt_g"], 1)          # CG_x = 0 at the motor centroid


def camera_corners(tilt):
    """8 corners of the camera body (plate frame) on the given mount: centre at the pivot, tilted with the
    bracket about the base's rear-bottom edge and lifted by the wedge."""
    t, bl = P["plate_t"], P["cam_base_l"]
    d, w = P["cam_depth"], P["cam_w"]
    a = math.radians(tilt)
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                x = P["cam_pivot_dx"] + sx * d / 2
                z = P["cam_pivot_h"] + sz * w / 2
                # rotate nose-up about (-bl/2, z=0)
                xr = -bl / 2 + (x + bl / 2) * math.cos(a) - z * math.sin(a)
                zr = (x + bl / 2) * math.sin(a) + z * math.cos(a) + (0.5 if tilt else 0)
                out.append((P["cam_x"] + xr, sy * w / 2, t + zr))
    return out


def duct_lip_bottom_at(r_abs):
    """Plate-frame z where the duct lip (its 45° web, then skirt) starts at radius r from the duct axis."""
    ri = P["duct_id"] / 2
    t, lip_h, hgt = P["duct_wall_thin"], P["duct_lip_h"], P["duct_h"]
    r_lip = ri + P["duct_wall"] + P["duct_lip_w"]
    z_skirt = hgt - lip_h
    if r_abs >= r_lip:
        return None
    return P["plate_t"] + z_skirt - (r_lip - r_abs)


def camera_top_z(tilt):
    t = P["plate_t"]
    rise = P["cam_base_l"] * math.tan(math.radians(tilt))
    half = P["cam_w"] / 2
    a = math.radians(tilt)
    return t + 2.5 + rise / 2 + P["cam_pivot_h"] + half * (math.cos(a) + math.sin(a))


# ----------------------------------------------------------------------------
# BUILD, EXPORT, REPORT
# ----------------------------------------------------------------------------
def mesh_check(stl):
    """What a slicer sees: one closed body, every edge shared by exactly two triangles."""
    try:
        import numpy as np
        import trimesh
    except ImportError:
        return {"checked": False}
    m = trimesh.load(stl, process=True)
    _, counts = np.unique(m.edges_sorted, axis=0, return_counts=True)
    return {"checked": True, "watertight": bool(m.is_watertight),
            "non_manifold_edges": int((counts != 2).sum()), "shells": len(m.split(only_watertight=False))}


def export(name, wp, material, qty=1):
    stl = os.path.join(OUT, f"{name}.stl")
    cq.exporters.export(wp, stl, tolerance=0.05, angularTolerance=0.1)
    cq.exporters.export(wp, os.path.join(OUT, f"{name}.step"))
    vol = wp.val().Volume() / 1000.0
    rho = P["rho_petg_cf"] if material == "PETG-CF" else P["rho_tpu"]
    fill = P["fill_plate"] if material == "PETG-CF" else P["fill_tpu"]
    mesh = mesh_check(stl)
    if mesh.get("checked") and (not mesh["watertight"] or mesh["non_manifold_edges"]):
        raise SystemExit(f"{name}.stl is not a clean closed mesh: {mesh}")
    return {"part": name, "material": material, "qty": qty, "solid_volume_cm3": round(vol, 2),
            "est_weight_g_each": round(vol * rho * fill, 1), "mesh": mesh}


def assembly():
    t = P["plate_t"]
    a = cq.Assembly()
    a.add(main_plate(), name="plate", color=cq.Color(0.15, 0.15, 0.15))
    for ang in MOTOR_ANGLES:
        mx, my = polar(P["r_motor"], ang)
        a.add(rot(duct_front() if ang in (45, 315) else duct(), ang).translate((mx, my, t)), name=f"duct_{ang}", color=cq.Color(0.9, 0.5, 0.1))
        a.add(cq.Workplane("XY").circle(P["motor_d"] / 2).extrude(P["motor_h"]).translate((mx, my, t)),
              name=f"motor_{ang}", color=cq.Color(0.6, 0.6, 0.65))
    fc_z = t + P["fc_standoff"] - P["fc_parts_bottom"]
    a.add(cq.Workplane("XY").rect(P["board_w"], P["board_w"]).extrude(P["fc_h"]).translate((P["stack_x"], 0, fc_z)),
          name="fc", color=cq.Color(0.1, 0.4, 0.8))
    a.add(cq.Workplane("XY").rect(30.5, 33.0).extrude(P["wyvern_h"])
          .translate((P["stack_x"], 0, t + P["stack_h"] - P["wyvern_h"] - 0.5)), name="wifilink", color=cq.Color(0.3, 0.3, 0.8))
    zl, _ = mtf_z()
    a.add(cq.Workplane("XY").rect(P["mtf_l"], P["mtf_w"]).extrude(P["mtf_h"]).translate((P["flow_x"], 0, zl)),
          name="mtf01", color=cq.Color(0.1, 0.7, 0.3))
    deck_z = t + P["stack_h"]
    a.add(top_deck().translate((0, 0, deck_z)), name="deck", color=cq.Color(0.2, 0.2, 0.2))
    a.add(battery_pad().translate((0, 0, deck_z + P["deck_t"])), name="pad", color=cq.Color(0.3, 0.3, 0.3))
    a.add(cq.Workplane("XY").rect(P["batt_l"], P["batt_w"]).extrude(P["batt_h"])
          .translate((P["batt_x_solved"], 0, deck_z + P["deck_t"] + 1.6)), name="battery", color=cq.Color(0.85, 0.85, 0.2))
    a.add(camera_mount(10).translate((P["cam_x"], 0, t)), name="camera_mount", color=cq.Color(0.9, 0.2, 0.2))
    a.add(flow_mount().translate((P["flow_x"], 0, 0)), name="flow_mount", color=cq.Color(0.2, 0.8, 0.3))
    return a


if __name__ == "__main__":
    P["batt_x_solved"] = solve_battery_x()
    rep = [export("main_plate", main_plate(), "PETG-CF"),
           export("duct", duct(), "TPU", 2),
           export("duct_front", duct_front(), "TPU", 2),
           export("top_deck", top_deck(), "PETG-CF"),
           export("battery_pad", battery_pad(), "TPU"),
           export("battery_pad_stop_back2", battery_pad(-2.0), "TPU", 0),
           export("battery_pad_stop_fwd2", battery_pad(2.0), "TPU", 0),
           export("flow_mount", flow_mount(), "TPU")]
    for tilt in P["cam_tilts"]:
        rep.append(export(f"camera_mount_tilt{tilt:02d}", camera_mount(tilt), "TPU", 0))
    coupons = [export("coupon_hole_gauge", coupon_hole_gauge(), "PETG-CF", 0),
               export("coupon_arm", coupon_arm(), "PETG-CF", 0),
               export("coupon_duct_ring", coupon_duct_ring(), "TPU", 0)]

    asm = assembly()
    asm.export(os.path.join(OUT, "assembly.step"))
    cq.exporters.export(cq.Workplane().add(asm.toCompound()), os.path.join(OUT, "assembly.stl"), tolerance=0.1)

    cam_g = next(x["est_weight_g_each"] for x in rep if x["part"].startswith("camera_mount_tilt10"))
    frame_g = sum(x["est_weight_g_each"] * x["qty"] for x in rep) + cam_g
    electronics_g = 4 * (P["motor_g"] + P["prop_g"]) + 10 + 4.5 + 16 + 1 + 12  # FC, MTF, Wyvern, LED, wiring/screws
    items = cg_items(P["batt_x_solved"])
    M, (cgx, cgy, cgz) = cg_of(items)
    batt_front = P["batt_x_solved"] + P["batt_l"] / 2
    batt_bottom = P["plate_t"] + P["stack_h"] + P["deck_t"] + 1.6
    cam_front_start = P["cam_x"] - P["cam_base_l"] / 2
    cg_checks = [{"check": "CG on motor centroid (X)", "margin_mm": round(P["cg_tolerance_mm"] - abs(cgx), 2),
                  "pass": abs(cgx) <= P["cg_tolerance_mm"]},
                 {"check": "CG lateral (Y)", "margin_mm": round(P["cg_tolerance_mm"] - abs(cgy), 2),
                  "pass": abs(cgy) <= P["cg_tolerance_mm"]}]
    # battery footprint vs prop disks: planar clearance, else vertical gap to prop plane
    prop_top = P["plate_t"] + P["motor_h"] + 5.5
    worst = min(circle_clear(x, y, *polar(P["r_motor"], a), P["prop_d"] / 2)
                for a in MOTOR_ANGLES
                for x in (batt_front, P["batt_x_solved"] - P["batt_l"] / 2) for y in (P["batt_w"] / 2, -P["batt_w"] / 2))
    vgap = batt_bottom - prop_top
    cg_checks.append({"check": "battery ↔ props (planar, else vertical gap)", "margin_mm": round(max(worst, vgap), 2),
                      "pass": worst >= 1.0 or vgap >= 3.0})
    for tilt in P["cam_tilts"]:
        over = batt_front > cam_front_start
        gap = batt_bottom - camera_top_z(tilt) if over else 99
        cg_checks.append({"check": f"battery ↔ camera top ({tilt}° mount)", "margin_mm": round(gap, 2),
                          "pass": gap >= 1.0})
    summary = {
        "version": VERSION,
        "cg": {"battery_x_center_mm": P["batt_x_solved"],
               "battery_rear_end_x_mm": round(P["batt_x_solved"] - P["batt_l"] / 2, 1),
               "cg_mm": [round(cgx, 2), round(cgy, 2), round(cgz, 2)],
               "cg_height_above_plate_top_mm": round(cgz - P["plate_t"], 1),
               "model_total_g": round(M, 1)},
        "derived": {k: P[k] for k in ("duct_id", "duct_od", "r_motor", "wheelbase", "adjacent_motor_spacing")},
        "arm_analysis": [arm_analysis(3.5, 10, 0, 0, "v0.1 (3.5mm plate, 10mm arm, no rib)"),
                         arm_analysis(4.0, P["arm_w"], 0, 0, "thicker plate only (4mm, 12mm arm)"),
                         arm_analysis(4.0, P["arm_w"], P["rib_w"], P["rib_h"], "v0.2-0.3 (4mm plate, 12mm arm, 3x8 rib)"),
                         arm_analysis(P["plate_t"], P["arm_w"], P["rib_w"], P["rib_h"],
                                      f"v{VERSION} ({P['plate_t']}mm plate, {P['arm_w']}mm arm, {P['rib_w']}x{P['rib_h']} rib)")],
        "checks": checks() + cg_checks,
        "parts": rep, "coupons": coupons,
        "est_printed_frame_g": round(frame_g, 1),
        "est_takeoff_weight_g": round(frame_g + electronics_g + P["batt_g"], 1),
    }
    with open(os.path.join(OUT, "report.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))
    failed = [c for c in summary["checks"] if not c["pass"]]
    print("\nCHECKS:", "ALL PASS" if not failed else f"{len(failed)} FAILED -> {[c['check'] for c in failed]}")
