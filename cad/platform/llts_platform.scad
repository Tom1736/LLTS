// LLTS electronics platform: attaches directly to the existing head mount (llts_head.scad)
// by replacing its two removable wedge feet with integrated 15° tilted feet and pegs.
// Holds: Raspberry Pi 3B, Raspberry Pi 4B, ZJ15K galvo driver (in aluminum heatsink bracket),
// ±12 V open-frame PSU (HT-12V25W), 400-point half-size breadboard, and DFRobot GP8403 DAC.
//
// Parametric OpenSCAD model, no screws, no glue, no supports:
//   - Pi 3B, Pi 4B, PSU: snap-fit split posts through the 4 corner mounting holes
//   - GP8403 DAC: 2 snap-fit posts on the I2C end + dual corner support/retainer tabs on the terminal end
//   - Galvo driver: open seat with corner stops and 2 side snap-clips hooking over the aluminum baseplate
//   - Breadboard: open cradle with corner stops, side leaf spring, and rear thumb-release snap latches
//
// Coordinate frame = world frame of cad/head-mount/llts_head.scad:
//   X = right, seen from behind the head looking where the beam leaves (+Y)
//   Y = forward, direction of the laser beam
//   Z = up, Z = 0 is the print bed / table surface
//   X = Y = 0 sits under the centre of the lower (X) galvo mirror.
//
// Parts to print (export each with `part`):
//   platform         complete 1-piece open-truss platform (~228 x 226 mm, fits 256 x 256 bed)
//   test_clips       small ~15 min test piece for Pi, PSU/DAC, galvo driver, and breadboard clips
//   test_footprints  thin 2 mm footprint check frame for PSU & galvo driver hole/outline check
//   assembly         full preview with head mount, dummy boards, and cable paths

use <../head-mount/llts_head.scad>

/* [Render] */
// What to show or export
part = "assembly"; // [assembly, platform, test_clips, test_footprints]
// Show the existing head mount in the assembly view
show_head = true;
// Show dummy boards (Pis, driver, PSU, breadboard, DAC) in the assembly view
show_hardware = true;
// Show nominal cable paths (ribbons, jumpers, power, galvo) in the assembly view
show_cables = true;

/* [Head interface (must match llts_head.scad)] */
pitch = 15;
foot_t = 8;
foot_min_h = 4;
peg_d = 5;
peg_h = 5;
spine_x = [-82.5, 10];
peg_y_left = [-16, 24];
peg_y_right = [-22, 24];
// Derived head frame Y limits copied from llts_head.scad defaults
head_spine_y0 = [-21.5, -28.25];
head_fr_y1 = 31;
head_cam_spacing = 165;

/* [Frame skeleton] */
rail_w = 6.5;
rail_h = 4.2;
// Standoff top height above Z = 0 for Pis and DAC (gives clear air gap underneath)
pcb_z = 9.5;
// Standoff top height above Z = 0 for open-frame mains PSU (extra creepage clearance)
psu_z = 10.5;

/* [Snap-fit PCB clips] */
pcb_t = 1.6;
// Clear gap above PCB before barb underside
clip_z_clear = 0.25;
// Pi 3B & 4B M2.5 holes (2.75 mm nominal) — slot sized so each half prints as 2 solid 0.42 mm walls
pi_pin_d = 2.52;
pi_barb = 0.30;
pi_slot_w = 0.72;
pi_so_d = 5.6;
// PSU M3 holes (3.3 mm nominal)
psu_pin_d = 2.85;
psu_barb = 0.38;
psu_slot_w = 0.85;
psu_so_d = 6.2;
// GP8403 DAC M3 holes (3.1 mm nominal)
dac_pin_d = 2.75;
dac_barb = 0.35;
dac_slot_w = 0.80;
dac_so_d = 5.8;

/* [Raspberry Pi 3B & 4B (USB/Eth facing -Y so 13 cm CSI ribbons arch untwisted)] */
pi_w = 56;
pi_l = 85;
pi_hole_x = 49;
pi_hole_y = 58;
pi_hole_inset = 3.5;
// CSI slot offset from left (Power/HDMI) edge and front (microSD) edge
pi_csi_from_left = 11.5;
pi_csi_from_front = 45.0;
// Front (microSD) edge Y of both Pis (clears head back rail at Y = -22.4)
pi_front_y = -25;
// Camera ribbon X alignment (matches head's +-82.73 mm lens/connector X)
cam_ribbon_x = 82.7;

/* [ZJ15K Galvo driver (64 x 60 mm black aluminum L-bracket base)] */
drv_w = 64.0;
drv_d = 60.0;
drv_clear = 0.5;
// Thickness of the horizontal aluminum baseplate that the side clips hook over
drv_base_t = 3.0;
drv_cx = 5.0;
drv_front_y = -66.0;
drv_clip_w = 12.0;
drv_clip_t = 1.8;
drv_clip_hook = 1.4;

/* [+-12 V Open-frame PSU (HT-12V25W-181204-V1.0)] */
psu_l = 84.0;
psu_w = 52.0;
psu_hole_dx = 76.5;
psu_hole_dy = 45.0;
psu_x0 = -94.0;
psu_front_y = -138.0;
// Compliant arm width so +-1 mm real hole-pitch variance still snaps in easily
psu_flex_w = 2.4;

/* [400-point half-size breadboard (detachable, no glue)] */
bb_l = 82.0;
bb_w = 54.5;
bb_h = 9.0;
bb_clear_l = 1.4;
bb_clear_w = 0.8;
bb_x0 = 2.0;
bb_front_y = -138.0;
bb_latch_t = 1.8;
bb_latch_hook = 1.2;
bb_spring_t = 1.3;
bb_spring_preload = 1.2;

/* [DFRobot Gravity GP8403 DAC (DFR0971, 2 holes on I2C end)] */
dac_w = 27.0;
dac_pcb_l = 30.0;
dac_tot_l = 35.5;
dac_hole_dx = 20.0;
dac_hole_inset = 3.5;
dac_x0 = 98.0;
dac_front_y = -146.5;

/* [Hidden] */
$fn = 48;
eps = 0.01;

// ---------- derived coordinates ----------
head_min_y = min(head_spine_y0[0], head_spine_y0[1]);
lift = foot_min_h - head_min_y * sin(pitch);

function hw(y) = [y * cos(pitch), y * sin(pitch) + lift];

// Pi 3B (left, aligned with Left Cam A at X = -cam_ribbon_x)
pi3_x0 = -cam_ribbon_x - pi_csi_from_left;
pi3_x1 = pi3_x0 + pi_w;
pi3_y1 = pi_front_y;
pi3_y0 = pi3_y1 - pi_l;

// Pi 4B (right, aligned with Right Cam B at X = +cam_ribbon_x)
pi4_x0 = cam_ribbon_x - pi_csi_from_left;
pi4_x1 = pi4_x0 + pi_w;
pi4_y1 = pi_front_y;
pi4_y0 = pi4_y1 - pi_l;

// Galvo driver
drv_x0 = drv_cx - drv_w / 2;
drv_x1 = drv_cx + drv_w / 2;
drv_y1 = drv_front_y;
drv_y0 = drv_y1 - drv_d;

// PSU
psu_x1 = psu_x0 + psu_l;
psu_y1 = psu_front_y;
psu_y0 = psu_y1 - psu_w;
psu_cx = (psu_x0 + psu_x1) / 2;
psu_cy = (psu_y0 + psu_y1) / 2;

// Breadboard
bb_x1 = bb_x0 + bb_l;
bb_y1 = bb_front_y;
bb_y0 = bb_y1 - bb_w;

// DAC
dac_x1 = dac_x0 + dac_w;
dac_y1 = dac_front_y;
dac_y0 = dac_y1 - dac_pcb_l;
dac_cx = (dac_x0 + dac_x1) / 2;

// Overall rail frame limits
frame_x0 = min(pi3_x0, psu_x0) - 2;
frame_x1 = max(pi4_x1, dac_x1) + 2;
frame_y0 = min(psu_y0, bb_y0 - 4) - 2;
front_rail_y0 = -35;
front_rail_y1 = front_rail_y0 + rail_w;
mid_rail_y0 = pi3_y1 - pi_hole_inset - pi_hole_y - rail_w / 2;
mid_rail_y1 = mid_rail_y0 + rail_w;
rear_front_y0 = psu_y1 - rail_w / 2;
rear_front_y1 = rear_front_y0 + rail_w;
rear_back_y0 = bb_y0 - rail_w / 2;
rear_back_y1 = rear_back_y0 + rail_w;

// ---------- sanity checks & console report ----------
assert(pi3_x1 + 4 < drv_x0, "Pi 3B overlaps galvo driver");
assert(drv_x1 + 30 < pi4_x0, "Not enough USB-C clearance between galvo driver and Pi 4B");
assert(psu_x1 + 8 < bb_x0, "PSU too close to breadboard");
assert(bb_x1 + 8 < dac_x0, "Breadboard too close to DAC");
assert(frame_x1 - frame_x0 <= 250, "Platform wider than 250 mm (256 mm bed limit)");
assert(hw(head_fr_y1 - 1)[0] - frame_y0 <= 250, "Platform longer than 250 mm (256 mm bed limit)");

echo(str("Platform X: ", frame_x0, " .. ", frame_x1, " (", frame_x1 - frame_x0, " mm)"));
echo(str("Platform Y: ", frame_y0, " .. ", hw(head_fr_y1 - 1)[0], " (", hw(head_fr_y1 - 1)[0] - frame_y0, " mm)"));
echo(str("Pi 3B X: ", pi3_x0, " .. ", pi3_x1, ", Y: ", pi3_y0, " .. ", pi3_y1, ", CSI: (", pi3_x0 + pi_csi_from_left, ", ", pi3_y1 - pi_csi_from_front, ")"));
echo(str("Pi 4B X: ", pi4_x0, " .. ", pi4_x1, ", Y: ", pi4_y0, " .. ", pi4_y1, ", CSI: (", pi4_x0 + pi_csi_from_left, ", ", pi4_y1 - pi_csi_from_front, ")"));
echo(str("Galvo driver X: ", drv_x0, " .. ", drv_x1, ", Y: ", drv_y0, " .. ", drv_y1, ", USB-C corridor to Pi 4B: ", pi4_x0 - drv_x1, " mm"));
echo(str("PSU X: ", psu_x0, " .. ", psu_x1, ", Y: ", psu_y0, " .. ", psu_y1));
echo(str("Breadboard X: ", bb_x0, " .. ", bb_x1, ", Y: ", bb_y0, " .. ", bb_y1));
echo(str("DAC X: ", dac_x0, " .. ", dac_x1, ", Y: ", dac_y0, " .. ", dac_y1, " (terminal to ", dac_y1 - dac_tot_l, ")"));

// ---------- basic helpers ----------
module box(a, b) {
    translate(a) cube([b[0] - a[0], b[1] - a[1], b[2] - a[2]]);
}

module yz_extrude(x0, t, pts) {
    translate([x0, 0, 0]) rotate([90, 0, 90]) linear_extrude(t) polygon(pts);
}

module plat_head_to_world() {
    translate([0, 0, lift]) rotate([pitch, 0, 0]) children();
}

// ---------- integrated tilted head-mount feet ----------
// Exact match to foot_left and foot_right in llts_head.scad, joined smoothly into the platform.
module integrated_foot(i) {
    pys = i == 0 ? peg_y_left : peg_y_right;
    y0 = head_spine_y0[i] + 0.5;
    y1 = head_fr_y1 - 1;
    b = hw(y0);
    f = hw(y1);
    t0 = spine_x[i] - foot_t / 2;
    // Wedge body
    yz_extrude(t0, foot_t, [[b[0], 0], [f[0], 0], f, b]);
    // Extend foot tail seamlessly backward into the front cross-rail (staying 0.5 mm below head underside)
    box([t0, front_rail_y0, 0], [t0 + foot_t, b[0] + 1, min(rail_h, b[1] - 0.5)]);
    // Press-fit pegs in head frame
    plat_head_to_world() for (py = pys) translate([spine_x[i], py, -1]) {
        cylinder(d = peg_d, h = peg_h - 0.6 + 1, $fn = 32);
        translate([0, 0, peg_h - 0.6 + 1 - eps])
            cylinder(d1 = peg_d, d2 = peg_d - 1.2, h = 0.6, $fn = 32);
    }
}

// ---------- snap-fit PCB corner clip ----------
// Origin at (x, y, 0) on the print bed. Standoff top is at z_top.
// Split relief slot runs down into the standoff pillar for long, low-stress flex arms.
// Prints vertically with zero supports (55 deg underside ramp on barb, 45 deg top lead-in).
module pcb_snap_clip(z_top, pin_d, barb, slot_w, so_d, slot_angle = 0) {
    z_pcb_top = z_top + pcb_t + clip_z_clear;
    ramp_h = barb * 1.45;       // ~55 deg overhang (prints cleanly without support)
    lead_h = barb * 1.15 + 0.6; // 45 deg lead-in cone at tip
    tip_z = z_pcb_top + ramp_h + 0.35 + lead_h;
    slot_bot = max(rail_h - 1.5, z_top - 4.5);

    rotate([0, 0, slot_angle]) difference() {
        union() {
            // Base fillet + cylindrical standoff pillar
            cylinder(d1 = so_d + 1.6, d2 = so_d, h = 2.0, $fn = 28);
            cylinder(d = so_d, h = z_top, $fn = 28);
            // Pin shaft through PCB
            translate([0, 0, z_top - eps])
                cylinder(d = pin_d, h = pcb_t + clip_z_clear + 0.2, $fn = 28);
            // Retaining barb + lead-in cone (revolved, then flat-trimmed parallel to slot)
            translate([0, 0, z_pcb_top - eps]) {
                cylinder(d1 = pin_d, d2 = pin_d + 2 * barb, h = ramp_h, $fn = 28);
                translate([0, 0, ramp_h - eps])
                    cylinder(d = pin_d + 2 * barb, h = 0.35, $fn = 28);
                translate([0, 0, ramp_h + 0.35 - 2 * eps])
                    cylinder(d1 = pin_d + 2 * barb, d2 = max(1.1, pin_d - 0.9), h = lead_h, $fn = 28);
            }
        }
        // Relief slot along Y so the two halves flex cleanly along +-X
        translate([-slot_w / 2, -so_d, slot_bot])
            cube([slot_w, 2 * so_d, tip_z - slot_bot + 2]);
        // Trim barb overhang on +-Y faces so barbs only bite along the flexible +-X axis
        for (s = [-1, 1])
            translate([-so_d, s > 0 ? pin_d / 2 : -so_d - pin_d / 2, z_top + 0.2])
                cube([2 * so_d, so_d, tip_z]);
    }
}

// ---------- Pi 3B / Pi 4B 4-corner clip set + tie struts ----------
module pi_mount(x0, y1) {
    hx = [x0 + pi_hole_inset, x0 + pi_hole_inset + pi_hole_x];
    hy = [y1 - pi_hole_inset, y1 - pi_hole_inset - pi_hole_y];
    // Connect the 4 standoff bases to the skeleton rails cleanly
    // Left and right side rails under the hole columns
    for (x = hx)
        box([x - rail_w / 2, hy[1] - rail_w / 2, 0], [x + rail_w / 2, hy[0] + rail_w / 2, rail_h]);
    // Front and back cross-ties under the Pi
    for (y = hy)
        box([hx[0] - rail_w / 2, y - rail_w / 2, 0], [hx[1] + rail_w / 2, y + rail_w / 2, rail_h]);
    // 4 corner snap-fit clips (slots rotated 45 deg radially toward board centre)
    for (ix = [0, 1], iy = [0, 1]) {
        ang = (ix == iy) ? 45 : -45;
        translate([hx[ix], hy[iy], 0])
            pcb_snap_clip(pcb_z, pi_pin_d, pi_barb, pi_slot_w, pi_so_d, ang);
    }
}

// ---------- Galvo driver snap-in cradle (hooks over 3 mm aluminum baseplate) ----------
module galvo_driver_mount() {
    iw = drv_w + drv_clear;
    id = drv_d + drv_clear;
    ix0 = drv_cx - iw / 2;
    ix1 = drv_cx + iw / 2;
    iy0 = drv_y1 - id;
    iy1 = drv_y1;
    wall_t = 2.4;
    stop_h = 3.8;
    ledge_w = 5.5;
    seat_z = rail_h;

    // Open perimeter seat frame (hollow center for airflow & low material)
    difference() {
        box([ix0 - wall_t, iy0 - wall_t, 0], [ix1 + wall_t, iy1 + wall_t, seat_z]);
        box([ix0 + ledge_w, iy0 + ledge_w, -1], [ix1 - ledge_w, iy1 - ledge_w, seat_z + 2]);
    }
    // 4 corner L-stops (keep front/back clear for cables & trimpots, notch heatsink bend)
    cl = 10;
    for (sx = [-1, 1], sy = [-1, 1]) {
        cx = sx < 0 ? ix0 : ix1;
        cy = sy < 0 ? iy0 : iy1;
        // X-edge stop
        box([sx < 0 ? ix0 - wall_t : ix1, sy < 0 ? iy0 - wall_t : iy1 - cl, seat_z - eps],
            [sx < 0 ? ix0 : ix1 + wall_t, sy < 0 ? iy0 + cl : iy1 + wall_t, seat_z + stop_h]);
        // Y-edge stop (chamfered inner top edge on +Y heatsink side for aluminum bend radius)
        box([sx < 0 ? ix0 - wall_t : ix1 - cl, sy < 0 ? iy0 - wall_t : iy1, seat_z - eps],
            [sx < 0 ? ix0 + cl : ix1 + wall_t, sy < 0 ? iy0 : iy1 + wall_t, seat_z + (sy > 0 ? 2.6 : stop_h)]);
    }

    // 2 side spring snap-clips centered at Y = drv_cy (clear of corner hex standoffs!)
    cy_mid = (iy0 + iy1) / 2;
    z_hook = seat_z + drv_base_t + 0.3;
    for (s = [-1, 1]) {
        translate([s < 0 ? ix0 : ix1, cy_mid, 0])
            scale([s, 1, 1])
                side_baseplate_clip(drv_clip_w, drv_clip_t, z_hook, drv_clip_hook);
    }
}

// Local frame: x = 0 is inner face touching board edge (+x outward), centered in Y, z = 0 bed.
module side_baseplate_clip(w, t, z_hook, hook) {
    // Flex stem rising from bed + inward hook over baseplate + outward finger tab
    // Root extends -1.0 mm inward at Z = 0..rail_h so it always fuses solidly into the parent rail
    ramp = hook * 1.4;
    z_top = z_hook + 1.4 + hook;
    translate([0, -w / 2, 0]) rotate([90, 0, 0]) translate([0, 0, -w]) linear_extrude(w)
        polygon([
            [-1.0, 0],
            [t + 0.15, 0],
            [t + 0.15, z_top],
            [t + 2.8, z_top + 1.8],    // thumb release tab
            [t + 2.8, z_top + 3.0],
            [0.3, z_top + 3.0],
            [-hook, z_hook + 1.1],     // top lead-in bevel
            [-hook, z_hook + 0.4],     // hook flat
            [0.15, z_hook - ramp],     // 55 deg printable underside ramp
            [0.15, rail_h],
            [-1.0, rail_h],
        ]);
}

// ---------- +-12 V PSU 4-corner compliant snap-clip mount ----------
module psu_mount() {
    hx = [psu_cx - psu_hole_dx / 2, psu_cx + psu_hole_dx / 2];
    hy = [psu_cy - psu_hole_dy / 2, psu_cy + psu_hole_dy / 2];

    // Open rectangular outer perimeter rail surrounding the PSU footprint
    px0 = psu_x0 - 1; px1 = psu_x1 + 1;
    py0 = psu_y0 - 1; py1 = psu_y1 + 1;
    // Top & bottom rails (join cleanly into rear_front and rear_back skeleton rails)
    box([px0 - rail_w / 2, py0 - rail_w / 2, 0], [px1 + rail_w / 2, py0 + rail_w / 2, rail_h]);
    box([px0 - rail_w / 2, py1 - rail_w / 2, 0], [px1 + rail_w / 2, py1 + rail_w / 2, rail_h]);
    // Full left & right rails (solid perimeter; 4 standoffs hang inward on slender flex bridges)
    box([px0 - rail_w / 2, py0 - rail_w / 2, 0], [px0 + rail_w / 2, py1 + rail_w / 2, rail_h]);
    box([px1 - rail_w / 2, py0 - rail_w / 2, 0], [px1 + rail_w / 2, py1 + rail_w / 2, rail_h]);

    // 4 compliant flex-arm standoffs (absorb +-1 mm pitch variance while staying rigid in Z)
    for (ix = [0, 1], iy = [0, 1]) {
        sy = iy == 0 ? -1 : 1;
        // Connect along Y to the top/bottom rail via a slender flex bridge
        box([hx[ix] - psu_flex_w / 2, sy < 0 ? py0 - 1 : hy[iy], 0],
            [hx[ix] + psu_flex_w / 2, sy < 0 ? hy[iy] : py1 + 1, rail_h]);
        // Snap-fit clip on top
        translate([hx[ix], hy[iy], 0])
            pcb_snap_clip(psu_z, psu_pin_d, psu_barb, psu_slot_w, psu_so_d, (ix == iy) ? 45 : -45);
    }

    // Insulating low guard wall on the right side between PSU and Breadboard
    box([px1 + 1.5, py0, 0], [px1 + 3.5, py1, psu_z]);

    // AC mains cable strain-relief loop on outer back-left edge (45 deg top entry, zero support)
    ac_y = psu_y0 + 12;
    translate([px0 - rail_w / 2 - 3, ac_y, 0])
        cable_guide(0, 0, 90, 12, 12);
}

// ---------- Breadboard quick-release cradle (detachable, zero glue!) ----------
module breadboard_mount() {
    iw = bb_l + bb_clear_l;
    id = bb_w + bb_clear_w;
    ix0 = bb_x0;
    ix1 = bb_x0 + iw;
    iy1 = bb_y1;
    iy0 = bb_y1 - id;
    seat_z = rail_h;
    wall_t = 2.4;
    wall_h = 5.5;
    ledge_w = 6.0;

    // Open perimeter rail seat (hollow middle for minimal material)
    difference() {
        box([ix0 - wall_t, iy0 - wall_t, 0], [ix1 + wall_t, iy1 + wall_t, seat_z]);
        box([ix0 + ledge_w, iy0 + ledge_w, -1], [ix1 - ledge_w, iy1 - ledge_w, seat_z + 2]);
    }

    // Rigid locating stops on LEFT (-X) near corners (middle open so dovetail nubs clear & MB102 fits)
    for (y = [iy0 + 4, iy1 - 14])
        box([ix0 - wall_t, y, seat_z - eps], [ix0, y + 10, seat_z + wall_h]);

    // Rigid locating stops on FRONT (+Y) near corners with tiny 0.9 mm top lips (45 deg printable)
    // Hook the front edge of the breadboard under these lips, then snap the back edge down!
    for (x = [ix0 + 6, ix1 - 20]) {
        translate([x, iy1, seat_z - eps]) {
            // Vertical stop wall + 45 deg printable inward lip catching breadboard top edge
            rotate([90, 0, 90]) linear_extrude(14)
                polygon([
                    [0, 0],
                    [wall_t, 0],
                    [wall_t, bb_h + 1.6],
                    [0, bb_h + 1.6],
                    [-0.95, bb_h + 1.1],
                    [-0.95, bb_h + 0.35],
                    [0, bb_h - 0.6],
                ]);
        }
    }

    // RIGHT (+X) printed leaf spring pushing the breadboard gently against the left stops
    // Absorbs +-1.5 mm length variance across different 400-pt breadboard vendors!
    sp_l = 22;
    sp_cy = (iy0 + iy1) / 2;
    translate([ix1, sp_cy, seat_z - eps]) {
        // Anchor post joined into perimeter rail at rear end of spring
        box([-0.5, -sp_l / 2 - 4, -rail_h], [wall_t + 1.8, -sp_l / 2, wall_h]);
        // Flexible leaf angled inward by bb_spring_preload, with rounded contact nose
        hull() {
            box([0.8, -sp_l / 2, 0], [0.8 + bb_spring_t, -sp_l / 2 + 1, wall_h]);
            box([-bb_spring_preload, sp_l / 2 - 3, 0], [-bb_spring_preload + bb_spring_t, sp_l / 2 - 2, wall_h]);
        }
        hull() {
            box([-bb_spring_preload, sp_l / 2 - 3, 0], [-bb_spring_preload + bb_spring_t, sp_l / 2 - 2, wall_h]);
            box([0.5, sp_l / 2, 0], [0.5 + bb_spring_t, sp_l / 2 + 1, wall_h]);
        }
    }

    // 2 REAR (-Y) thumb-release snap-latches: press down to snap in, push tabs back to release!
    z_hook = seat_z + bb_h + 0.35;
    for (x = [ix0 + 18, ix1 - 18]) {
        translate([x, iy0, 0])
            rotate([0, 0, -90])
                side_baseplate_clip(12, bb_latch_t, z_hook, bb_latch_hook);
    }
}

// ---------- GP8403 DAC mount (2 snap-clips on I2C end + dual corner cradle on terminal end) ----------
module dac_mount() {
    hx = [dac_cx - dac_hole_dx / 2, dac_cx + dac_hole_dx / 2];
    hy = dac_y1 - dac_hole_inset;
    // Open frame rails under DAC
    box([dac_x0 - 1, dac_y0 - 2, 0], [dac_x1 + 1, dac_y0 + 5, rail_h]);
    box([dac_x0 - 1, hy - rail_w / 2, 0], [dac_x1 + 1, hy + rail_w / 2, rail_h]);
    box([dac_x0 - 1, dac_y0 - 2, 0], [dac_x0 + 5, hy + rail_w / 2, rail_h]);
    box([dac_x1 - 5, dac_y0 - 2, 0], [dac_x1 + 1, hy + rail_w / 2, rail_h]);

    // 2 snap-fit corner posts on the +Y (I2C) end
    for (x = hx)
        translate([x, hy, 0])
            pcb_snap_clip(pcb_z, dac_pin_d, dac_barb, dac_slot_w, dac_so_d, 90);

    // 2 support posts + gentle side/rear retention cradles at the -Y (screw-terminal) PCB corners
    // Placed strictly outside the 15.6 mm green terminal block (centered at dac_cx, +-7.8 mm)
    for (s = [-1, 1]) {
        cx = dac_cx + s * 11.0; // +-11 mm from center -> inside 27 mm PCB, clear of +-7.8 mm terminal
        // Standoff pad supporting PCB underside at Z = pcb_z
        translate([cx, dac_y0 + 2.5, 0]) cylinder(d = 5.0, h = pcb_z, $fn = 24);
        // Outer corner stop + gentle rear snap tab at Y = dac_y0 - 0.2
        translate([cx, dac_y0 - 0.25, 0])
            rotate([0, 0, -90])
                side_baseplate_clip(4.2, 1.5, pcb_z + pcb_t + 0.25, 0.85);
    }
}

// ---------- Open-truss cable routing C-guides (45 deg chamfered top entry, zero support) ----------
module cable_guide(x, y, rot = 0, w = 9, h = 11.5) {
    t = 2.0;
    translate([x, y, 0]) rotate([0, 0, rot]) rotate([90, 0, 0]) translate([0, 0, -4]) linear_extrude(8)
        polygon([
            [-w / 2, 0], [w / 2, 0],
            [w / 2, h], [w / 2 - t - 0.8, h], [w / 2 - t, h - 1.0], [w / 2 - t, rail_h],
            [-w / 2 + t, rail_h], [-w / 2 + t, h - 1.0], [-w / 2 + t + 0.8, h], [-w / 2, h]
        ]);
}

// ---------- Connecting skeleton truss ----------
module skeleton() {
    // 1. Front tie-bar between the two integrated feet (well below tilted head underside)
    box([spine_x[0] - foot_t / 2, 15, 0], [spine_x[1] + foot_t / 2, 23, rail_h]);

    // 2. Main front cross-rail behind head back-rail & galvo seat (Y = -35 .. -27)
    box([frame_x0, front_rail_y0, 0], [frame_x1, front_rail_y1, rail_h]);

    // 3. Mid cross-rail linking Pi 3B rear holes, Galvo driver front, and Pi 4B rear holes
    box([frame_x0, mid_rail_y0, 0], [frame_x1, mid_rail_y1, rail_h]);

    // 4. Rear-front cross-rail linking PSU front, Galvo driver rear, Breadboard front, DAC front
    box([frame_x0, rear_front_y0, 0], [frame_x1, rear_front_y1, rail_h]);

    // 5. Rear-back cross-rail linking PSU rear, Breadboard rear, DAC rear
    box([frame_x0, rear_back_y0, 0], [frame_x1, rear_back_y1, rail_h]);

    // 6. Longitudinal spines connecting front <-> mid <-> rear
    // Outer left spine (Pi 3B left holes down to PSU front-left)
    box([pi3_x0 + pi_hole_inset - rail_w / 2, rear_front_y0, 0],
        [pi3_x0 + pi_hole_inset + rail_w / 2, front_rail_y1, rail_h]);
    // Inner left spine (Pi 3B right holes -> PSU front-right; stops before PSU flex corners)
    box([pi3_x1 - pi_hole_inset - rail_w / 2, rear_front_y0, 0],
        [pi3_x1 - pi_hole_inset + rail_w / 2, front_rail_y1, rail_h]);
    // Center spine (Right foot X=10 -> Galvo driver -> Breadboard left)
    box([spine_x[1] - rail_w / 2, rear_front_y0, 0],
        [spine_x[1] + rail_w / 2, front_rail_y1, rail_h]);
    // Inner right spine (Pi 4B left holes -> Breadboard right)
    box([pi4_x0 + pi_hole_inset - rail_w / 2, rear_back_y0, 0],
        [pi4_x0 + pi_hole_inset + rail_w / 2, front_rail_y1, rail_h]);
    // Outer right spine (Pi 4B right holes -> DAC right)
    box([pi4_x1 - pi_hole_inset - rail_w / 2, rear_back_y0, 0],
        [pi4_x1 - pi_hole_inset + rail_w / 2, front_rail_y1, rail_h]);

    // Tie DAC rear rail to rear-back cross-rail
    box([dac_x0 - 1, rear_back_y0, 0], [dac_x0 + 5, dac_y0, rail_h]);
    box([dac_x1 - 5, rear_back_y0, 0], [dac_x1 + 1, dac_y0, rail_h]);

    // Tie Galvo driver front/back cleanly to front and rear-front rails
    box([drv_x0, rear_front_y0, 0], [drv_x0 + rail_w, drv_y0 + 2, rail_h]);
    box([drv_x1 - rail_w, rear_front_y0, 0], [drv_x1, drv_y0 + 2, rail_h]);
    box([drv_cx - rail_w / 2, drv_y1 - 2, 0], [drv_cx + rail_w / 2, front_rail_y1, rail_h]);

    // Cable routing guides (open-top, zero support)
    cable_guide(55, -86, 0, 10, 12);   // Pi 4B USB-C power cord corridor
    cable_guide(-34, -55, 0, 9, 11.5); // Pi 3B <-> Pi 4B UART/sync jumpers
    cable_guide(91, -140, 90, 9, 11.5);// DAC -> Breadboard wires
}

// ---------- complete printable platform ----------
module platform() {
    for (i = [0, 1]) integrated_foot(i);
    skeleton();
    pi_mount(pi3_x0, pi3_y1);
    pi_mount(pi4_x0, pi4_y1);
    galvo_driver_mount();
    psu_mount();
    breadboard_mount();
    dac_mount();
}

// ---------- quick-print test pieces ----------
// Print this ~15 min strip first to tune clip tightness on your filament!
module test_clips() {
    // Base strip
    box([0, 0, 0], [115, 28, rail_h]);

    // 1. Pi M2.5 corner pair (49 mm apart? Keep compact 20 mm apart + one real corner pitch?
    // Put two Pi clips 49 mm apart along X so you can literally snap the short edge of a Pi on!)
    translate([8, 14, 0]) pcb_snap_clip(pcb_z, pi_pin_d, pi_barb, pi_slot_w, pi_so_d, 45);
    translate([8 + pi_hole_x, 14, 0]) pcb_snap_clip(pcb_z, pi_pin_d, pi_barb, pi_slot_w, pi_so_d, -45);

    // 2. PSU M3 clip + DAC M3 clip (20 mm apart so you can literally test-snap the GP8403 DAC!)
    translate([75, 14, 0]) pcb_snap_clip(pcb_z, dac_pin_d, dac_barb, dac_slot_w, dac_so_d, 90);
    translate([75 + dac_hole_dx, 14, 0]) pcb_snap_clip(pcb_z, dac_pin_d, dac_barb, dac_slot_w, dac_so_d, 90);

    // 3. One PSU clip on the far right (test M3 hole fit on PSU corner)
    translate([108, 14, 0]) pcb_snap_clip(psu_z, psu_pin_d, psu_barb, psu_slot_w, psu_so_d, 45);

    // 4. Galvo driver baseplate snap-clip sample on the front edge
    translate([24, 0, 0]) rotate([0, 0, -90])
        side_baseplate_clip(drv_clip_w, drv_clip_t, rail_h + drv_base_t + 0.3, drv_clip_hook);

    // 5. Breadboard thumb-latch sample on the back edge
    translate([56, 28, 0]) rotate([0, 0, 90])
        side_baseplate_clip(12, bb_latch_t, rail_h + bb_h + 0.35, bb_latch_hook);
}

// Thin 2 mm footprint verification jig for the two photogrammetry-measured boards (PSU & Galvo Driver)
module test_footprints() {
    // PSU 4-hole check ring (centered around origin)
    difference() {
        box([-psu_l / 2 - 2, -psu_w / 2 - 2, 0], [psu_l / 2 + 2, psu_w / 2 + 2, 2.2]);
        box([-psu_l / 2 + 7, -psu_w / 2 + 7, -1], [psu_l / 2 - 7, psu_w / 2 - 7, 4]);
    }
    for (sx = [-1, 1], sy = [-1, 1])
        translate([sx * psu_hole_dx / 2, sy * psu_hole_dy / 2, 2.2 - eps])
            cylinder(d = 2.6, h = 4, $fn = 24);

    // Galvo driver outline check ring next to it
    translate([psu_l / 2 + drv_w / 2 + 14, 0, 0]) {
        iw = drv_w + drv_clear;
        id = drv_d + drv_clear;
        difference() {
            box([-iw / 2 - 2.4, -id / 2 - 2.4, 0], [iw / 2 + 2.4, id / 2 + 2.4, 2.2]);
            box([-iw / 2 + 4, -id / 2 + 4, -1], [iw / 2 - 4, id / 2 - 4, 4]);
        }
        // Corner lips
        for (sx = [-1, 1], sy = [-1, 1]) {
            box([sx < 0 ? -iw / 2 - 2.4 : iw / 2, sy < 0 ? -id / 2 - 2.4 : id / 2 - 8, 2.2 - eps],
                [sx < 0 ? -iw / 2 : iw / 2 + 2.4, sy < 0 ? -id / 2 + 8 : id / 2 + 2.4, 5.2]);
            box([sx < 0 ? -iw / 2 - 2.4 : iw / 2 - 8, sy < 0 ? -id / 2 - 2.4 : id / 2, 2.2 - eps],
                [sx < 0 ? -iw / 2 + 8 : iw / 2 + 2.4, sy < 0 ? -id / 2 : id / 2 + 2.4, 5.2]);
        }
    }
}

// ---------- dummy hardware & cable visualizations (assembly view only) ----------
module dummy_pi(x0, y1, is_pi4 = false) {
    translate([x0, y1 - pi_l, pcb_z]) {
        color([0.1, 0.52, 0.2]) difference() {
            cube([pi_w, pi_l, pcb_t]);
            for (hx = [pi_hole_inset, pi_hole_inset + pi_hole_x],
                 hy = [pi_l - pi_hole_inset, pi_l - pi_hole_inset - pi_hole_y])
                translate([hx, hy, -1]) cylinder(d = 2.75, h = 4, $fn = 20);
        }
        // USB & Ethernet ports on -Y edge
        color("silver") {
            translate([4, -2, pcb_t]) cube([15, 17, 15.5]);
            translate([22, -2, pcb_t]) cube([13.5, 17, 15.5]);
            translate([38, -2, pcb_t]) cube([15.5, 21, 13.5]);
        }
        // GPIO 40-pin header along +X edge
        color([0.15, 0.15, 0.15]) translate([pi_w - 6, pi_l - 58, pcb_t]) cube([5, 51, 8.5]);
        // Power + HDMI ports along -X edge
        color("silver") {
            translate([-1, pi_l - 15, pcb_t]) cube([7, 9, 4]);
            translate([-1, pi_l - 34, pcb_t]) cube([7, 12, 6]);
        }
        // CSI camera connector slot (parallel to X, at x = pi_csi_from_left, y = pi_l - pi_csi_from_front)
        color("white") translate([pi_csi_from_left - 11, pi_l - pi_csi_from_front - 1.5, pcb_t])
            cube([22, 3, 5.5]);
        // Heatsinks on Pi 4B
        if (is_pi4) color("gainsboro") {
            translate([20, 48, pcb_t]) cube([14, 14, 6]);
            translate([36, 42, pcb_t]) cube([9, 14, 5]);
        }
    }
}

module dummy_galvo_driver() {
    translate([drv_x0, drv_y0, rail_h]) {
        // Black anodized aluminum L-bracket heatsink
        color([0.15, 0.15, 0.15]) {
            cube([drv_w, drv_d, drv_base_t]);
            translate([0, drv_d - 4, 0]) cube([drv_w, 4, 30]);
        }
        // Green PCB on 5 mm standoffs
        color([0.08, 0.45, 0.22]) translate([1, 1, drv_base_t + 5]) cube([drv_w - 2, drv_d - 6, 1.6]);
        // 8 blue multiturn trimpots along -Y edge
        color("royalblue") translate([10, 3, drv_base_t + 6.6]) cube([42, 9.5, 10]);
        // White connectors
        color("ivory") {
            translate([4, drv_d - 16, drv_base_t + 6.6]) cube([18, 7, 7]);
            translate([42, drv_d - 16, drv_base_t + 6.6]) cube([18, 7, 7]);
            translate([27, 15, drv_base_t + 6.6]) cube([10, 6, 7]);
        }
    }
}

module dummy_psu() {
    translate([psu_x0, psu_y0, psu_z]) {
        color([0.55, 0.58, 0.35]) difference() {
            cube([psu_l, psu_w, pcb_t]);
            for (sx = [-1, 1], sy = [-1, 1])
                translate([psu_l / 2 + sx * psu_hole_dx / 2, psu_w / 2 + sy * psu_hole_dy / 2, -1])
                    cylinder(d = 3.3, h = 4, $fn = 20);
        }
        // Yellow transformer, heatsink, caps, AC & DC headers
        color("khaki") translate([38, 12, pcb_t]) cube([18, 22, 18]);
        color("silver") translate([66, 10, pcb_t]) cube([16, 22, 22]);
        color([0.15, 0.15, 0.15]) translate([68, 38, pcb_t]) cylinder(d = 16, h = 24);
        color("ivory") {
            translate([-2, 6, pcb_t]) cube([10, 19, 11]);   // AC 230V plug (back-left!)
            translate([-1, 28, pcb_t]) cube([7, 20, 7]);    // DC CON1/CON2
        }
    }
}

module dummy_breadboard() {
    translate([bb_x0 + bb_clear_l / 2, bb_y1 - bb_w - bb_clear_w / 2, rail_h]) {
        color("whitesmoke") cube([bb_l, bb_w, bb_h]);
        color("firebrick") translate([3, 3, bb_h]) cube([bb_l - 6, 0.8, 0.2]);
        color("royalblue") translate([3, bb_w - 3.8, bb_h]) cube([bb_l - 6, 0.8, 0.2]);
        color([0.15, 0.15, 0.15]) translate([32, bb_w / 2 - 4, bb_h]) cube([19, 8, 4]); // LM324 DIP-14
    }
}

module dummy_dac() {
    translate([dac_x0, dac_y0, pcb_z]) {
        color([0.12, 0.12, 0.14]) difference() {
            cube([dac_w, dac_pcb_l, pcb_t]);
            for (s = [-1, 1])
                translate([dac_w / 2 + s * dac_hole_dx / 2, dac_pcb_l - dac_hole_inset, -1])
                    cylinder(d = 3.1, h = 4, $fn = 20);
        }
        color("ivory") translate([dac_w / 2 - 5, dac_pcb_l - 7, pcb_t]) cube([10, 8, 5]);
        color("limegreen") translate([dac_w / 2 - 7.8, -(dac_tot_l - dac_pcb_l), pcb_t]) cube([15.6, 8.5, 10]);
    }
}

// Smooth cubic Bezier curve visual for ribbons & cables
function bez3(p0, p1, p2, p3, t) =
    pow(1 - t, 3) * p0 + 3 * pow(1 - t, 2) * t * p1 + 3 * (1 - t) * pow(t, 2) * p2 + pow(t, 3) * p3;

module dummy_ribbon(x) {
    // Pure 2D Y-Z arch from camera connector to Pi CSI slot (zero twist, ~110 mm length)
    p0 = [x, 12.8, 64.1];
    p1 = [x, 12.8 - 24 * sin(pitch), 64.1 + 24 * cos(pitch)];
    p3 = [x, pi_front_y - pi_csi_from_front, pcb_z + pcb_t + 4];
    p2 = [x, p3[1], p3[2] + 30];
    n = 24;
    color([0.92, 0.92, 0.95, 0.9]) for (i = [0 : n - 1]) {
        a = bez3(p0, p1, p2, p3, i / n);
        b = bez3(p0, p1, p2, p3, (i + 1) / n);
        hull() {
            translate(a) cube([16, 0.4, 0.4], center = true);
            translate(b) cube([16, 0.4, 0.4], center = true);
        }
    }
}

module dummy_wire(p0, p1, arch_z = 22, d = 1.6, col = "dodgerblue") {
    pm1 = [p0[0] * 0.67 + p1[0] * 0.33, p0[1] * 0.67 + p1[1] * 0.33, max(p0[2], p1[2]) + arch_z];
    pm2 = [p0[0] * 0.33 + p1[0] * 0.67, p0[1] * 0.33 + p1[1] * 0.67, max(p0[2], p1[2]) + arch_z];
    n = 18;
    color(col) for (i = [0 : n - 1]) {
        hull() {
            translate(bez3(p0, pm1, pm2, p1, i / n)) sphere(d = d, $fn = 10);
            translate(bez3(p0, pm1, pm2, p1, (i + 1) / n)) sphere(d = d, $fn = 10);
        }
    }
}

module dummy_cables() {
    dummy_ribbon(-cam_ribbon_x);
    dummy_ribbon(cam_ribbon_x);
    // Pi 3B GPIO <-> Pi 4B GPIO (UART + sync)
    dummy_wire([pi3_x1 - 3.5, pi3_y1 - 16, pcb_z + 10], [pi4_x1 - 3.5, pi4_y1 - 16, pcb_z + 10], 24, 2.2, "deepskyblue");
    // Pi 4B GPIO -> DAC I2C Gravity cable
    dummy_wire([pi4_x1 - 3.5, pi4_y1 - 10, pcb_z + 10], [dac_cx, dac_y1, pcb_z + 5], 14, 2.4, "mediumseagreen");
    // DAC -> Breadboard 0-10V wires
    dummy_wire([dac_cx, dac_y1 - dac_tot_l, pcb_z + 6], [bb_x1 - 8, bb_y0 + 25, rail_h + bb_h], 10, 1.5, "gold");
    // Breadboard -> Galvo driver X/Y signal
    dummy_wire([bb_x0 + 25, bb_y1 - 12, rail_h + bb_h], [drv_cx, drv_y0 + 18, rail_h + 14], 12, 1.5, "orange");
    // Galvo X & Y motor cables -> Galvo driver
    dummy_wire([0, -56, 29], [drv_x0 + 13, drv_y1 - 12, rail_h + 15], 12, 3.0, "silver");
    dummy_wire([43, -12, 52], [drv_x1 - 13, drv_y1 - 12, rail_h + 15], 10, 3.0, "silver");
    // PSU +-12V -> Galvo driver & Breadboard
    dummy_wire([psu_x0, psu_y1 - 14, psu_z + 6], [drv_cx, drv_y1 - 12, rail_h + 15], 18, 2.2, "crimson");
    dummy_wire([psu_x0, psu_y1 - 18, psu_z + 6], [bb_x0 + 10, bb_y0 + 28, rail_h + bb_h], 12, 1.6, "tomato");
}

module assembly() {
    color("slateGray") platform();
    if (show_head) {
        plat_head_to_world() {
            color("orange") head();
            color("gold") sliders_in_place();
            if (show_hardware) {
                for (s = [-1, 1]) at_cam(s) dummy_camera();
                dummy_galvo();
                dummy_laser();
            }
        }
    }
    if (show_hardware) {
        dummy_pi(pi3_x0, pi3_y1, false);
        dummy_pi(pi4_x0, pi4_y1, true);
        dummy_galvo_driver();
        dummy_psu();
        dummy_breadboard();
        dummy_dac();
    }
    if (show_cables) dummy_cables();
}

// ---------- output ----------
if (part == "assembly") assembly();
else if (part == "platform") platform();
else if (part == "test_clips") test_clips();
else if (part == "test_footprints") test_footprints();
