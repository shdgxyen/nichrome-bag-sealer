// Parametric long clamp for LD-220MG servo/horn mounting.
// Units: millimeters.

$fn = 96;

width_x = 50;
front_wall_y = 8;
rear_wall_y = 10;
inner_opening_y = 200;
floor_z = 8;
jaw_height_z = 80;      // original 50mm + 30mm requested height increase
outer_y = front_wall_y + inner_opening_y + rear_wall_y;

servo_center_x = width_x / 2;
servo_center_y = outer_y / 2;

servo_pad_x = 60;
servo_pad_y = 70;
servo_pad_z = 7;       // z -5 .. 2, overlapped into the clamp floor
servo_pad_zmin = -5;

module y_axis_hole(x, y, z, r, depth) {
    translate([x, y, z])
        rotate([90, 0, 0])
            cylinder(h = depth + 2, r = r, center = true);
}

module slot_z(cx, cy, r, length, axis = "y", zmin = -8, h = 22) {
    translate([0, 0, zmin])
        linear_extrude(height = h)
            hull() {
                if (axis == "x") {
                    translate([cx - length / 2 + r, cy]) circle(r = r);
                    translate([cx + length / 2 - r, cy]) circle(r = r);
                } else {
                    translate([cx, cy - length / 2 + r]) circle(r = r);
                    translate([cx, cy + length / 2 - r]) circle(r = r);
                }
            }
}

module clamp_solids() {
    union() {
        // Bottom beam: keeps original 8mm floor thickness.
        cube([width_x, outer_y, floor_z]);

        // End jaws: fixed original-style thickness, not scaled.
        cube([width_x, front_wall_y, jaw_height_z]);
        translate([0, front_wall_y + inner_opening_y, 0])
            cube([width_x, rear_wall_y, jaw_height_z]);

        // Servo horn / U-bracket adapter: centered under the clamp.
        translate([
            servo_center_x - servo_pad_x / 2,
            servo_center_y - servo_pad_y / 2,
            servo_pad_zmin
        ])
            cube([servo_pad_x, servo_pad_y, servo_pad_z]);

        // Solid overlap into the clamp floor so this is one printable body.
        translate([5, servo_center_y - 22, servo_pad_zmin])
            cube([40, 44, floor_z - servo_pad_zmin]);
    }
}

module side_holes() {
    // Original front-jaw hole from Desk_Mount.stl: about R7.6 at X25/Z25.
    y_axis_hole(width_x / 2, front_wall_y / 2, 25, 7.6, front_wall_y + 2);

    // Original rear-jaw hole from Desk_Mount.stl: about R10.2 at X25/Z30.
    y_axis_hole(width_x / 2, front_wall_y + inner_opening_y + rear_wall_y / 2, 30, 10.2, rear_wall_y + 2);
}

module servo_horn_holes() {
    // LD-220MG horn/axis clearance.
    translate([servo_center_x, servo_center_y, -8])
        cylinder(h = 22, r = 6.6);

    // Four small horn adjustment slots around a 7mm pitch radius.
    slot_z(servo_center_x - 7, servo_center_y, 1.35, 7, "x");
    slot_z(servo_center_x + 7, servo_center_y, 1.35, 7, "x");
    slot_z(servo_center_x, servo_center_y - 7, 1.35, 7, "y");
    slot_z(servo_center_x, servo_center_y + 7, 1.35, 7, "y");

    // LD-220MG / U-bracket adjustable M3 clearance slots.
    for (dx = [-17.5, 17.5])
        for (dy = [-7.5, 7.5])
            slot_z(servo_center_x + dx, servo_center_y + dy, 1.9, 13.8, "y");
}

difference() {
    clamp_solids();
    side_holes();
    servo_horn_holes();
}
