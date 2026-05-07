/* [Rendering options] */
// Show placeholder PCB in OpenSCAD preview
show_pcb = false;
// Lid mounting method
lid_model = "cap"; // [cap, inner-fit]
// Conditional rendering
render = "case"; // [all, case, lid]


/* [Dimensions] */
// Height of the PCB mounting stand-offs between the bottom of the case and the PCB
standoff_height = 5.0;
// PCB thickness
pcb_thickness = 1.6;
// Bottom layer thickness
floor_height = 1.2;
// Case wall thickness
wall_thickness = 1.2;
// Space between the top of the PCB and the top of the case
headroom = 10.0;

/* [M3 screws] */
// Outer diameter for the insert
insert_M3_diameter = 3.77;
// Depth of the insert
insert_M3_depth = 4.5;

/* [Hidden] */
$fa=$preview ? 10 : 4;
$fs=0.2;
inner_height = floor_height + standoff_height + pcb_thickness + headroom;

module wall (thickness, height) {
    linear_extrude(height, convexity=10) {
        difference() {
            offset(r=thickness)
                children();
            children();
        }
    }
}

module bottom(thickness, height) {
    linear_extrude(height, convexity=3) {
        offset(r=thickness)
            children();
    }
}

module lid(thickness, height, edge) {
    linear_extrude(height, convexity=10) {
        offset(r=thickness)
            children();
    }
    translate([0,0,-edge])
    difference() {
        linear_extrude(edge, convexity=10) {
                offset(r=-0.2)
                children();
        }
        translate([0,0, -0.5])
         linear_extrude(edge+1, convexity=10) {
                offset(r=-1.2)
                children();
        }
    }
}


module box(wall_thick, bottom_layers, height) {
    if (render == "all" || render == "case") {
        translate([0,0, bottom_layers])
            wall(wall_thick, height) children();
        bottom(wall_thick, bottom_layers) children();
    }
    
    if (render == "all" || render == "lid") {
        translate([0, 0, height+bottom_layers+0.1])
        lid(wall_thick, bottom_layers, lid_model == "inner-fit" ? headroom-2.5: bottom_layers) 
            children();
    }
}

module mount(drill, space, height) {
    translate([0,0,height/2])
        difference() {
            cylinder(h=height, r=(space/2), center=true);
            cylinder(h=(height*2), r=(drill/2), center=true);
            
            translate([0, 0, height/2+0.01])
                children();
        }
        
}

module connector(min_x, min_y, max_x, max_y, height) {
    size_x = max_x - min_x;
    size_y = max_y - min_y;
    translate([(min_x + max_x)/2, (min_y + max_y)/2, height/2])
        cube([size_x, size_y, height], center=true);
}

module pcb() {
    thickness = 1.6;

    color("#009900")
    difference() {
        linear_extrude(thickness) {
            polygon(points = [[0.0,0.0], [100.0,0.0], [100.0,90.0], [0.0,90.0], [0.0,0.0]]);
        }
    translate([8.5, 6, -1])
        cylinder(thickness+2, 1.5999999999999996, 1.5999999999999996);
    translate([91.5, 6, -1])
        cylinder(thickness+2, 1.5999999999999996, 1.5999999999999996);
    translate([6, 84, -1])
        cylinder(thickness+2, 1.5999999999999943, 1.5999999999999943);
    translate([91.5, 60, -1])
        cylinder(thickness+2, 1.6000000000000014, 1.6000000000000014);
    }
}

module case_outline() {
    polygon(points = [[-3.0,-3.0], [103.0,-3.0], [103.0,93.0], [-3.0,93.0]]);
}

module Insert_M3() {
    translate([0, 0, -insert_M3_depth])
        cylinder(insert_M3_depth, insert_M3_diameter/2, insert_M3_diameter/2);
    translate([0, 0, -0.3])
        cylinder(0.3, insert_M3_diameter/2, insert_M3_diameter/2+0.3);
}

rotate([render == "lid" ? 180 : 0, 0, 0])
scale([1, -1, 1])
translate([-50.0, -45.0, 0]) {
    pcb_top = floor_height + standoff_height + pcb_thickness;

    difference() {
        box(wall_thickness, floor_height, inner_height) {
            case_outline();
        }

    // J1 PinHeader_1x22_P2.54mm_Vertical PinHeader_1x22_P2.54mm_Vertical
    translate([2.27, 13.03, pcb_top])
    rotate([0, 0, 0])
        #connector(-1.77,-1.78,1.77,55.12,8.7);

    // J2 PinHeader_1x22_P2.54mm_Vertical PinHeader_1x22_P2.54mm_Vertical
    translate([97.73, 13.03, pcb_top])
    rotate([0, 0, 0])
        #connector(-1.77,-1.78,1.77,55.12,8.7);

    // J3 TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal
    translate([21.27, 4.1, pcb_top])
    rotate([0, 0, -180])
        #connector(-2,-3.6,4.54,3.6,10.2);

    // J4 TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal
    translate([18.73, 85.9, pcb_top])
    rotate([0, 0, 0])
        #connector(-2,-3.6,4.54,3.6,10.2);

    // J5 TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal
    translate([48.73, 85.9, pcb_top])
    rotate([0, 0, 0])
        #connector(-2,-3.6,4.54,3.6,10.2);

    // J6 TerminalBlock_Phoenix_MPT-0,5-3-2.54_1x03_P2.54mm_Horizontal TerminalBlock_Phoenix_MPT-0,5-3-2.54_1x03_P2.54mm_Horizontal
    translate([50.1865, 39.0125, pcb_top])
    rotate([0, 0, 0])
        #connector(-2,-3.6,7.08,3.6,10.2);

    // J7 TerminalBlock_Phoenix_MPT-0,5-3-2.54_1x03_P2.54mm_Horizontal TerminalBlock_Phoenix_MPT-0,5-3-2.54_1x03_P2.54mm_Horizontal
    translate([38.0195, 41.2195, pcb_top])
    rotate([0, 0, 0])
        #connector(-2,-3.6,7.08,3.6,10.2);

    // J8 TerminalBlock_Phoenix_MPT-0,5-8-2.54_1x08_P2.54mm_Horizontal TerminalBlock_Phoenix_MPT-0,5-8-2.54_1x08_P2.54mm_Horizontal
    translate([44.0821, 19.9497, pcb_top])
    rotate([0, 0, 0])
        #connector(-2,-3.6,19.78,3.6,10.2);

    // J9 PinHeader_1x04_P2.54mm_Vertical PinHeader_1x04_P2.54mm_Vertical
    translate([21.5116, 28.241, pcb_top])
    rotate([0, 0, 0])
        #connector(-1.77,-1.77,1.77,9.39,8.7);

    }

    if (show_pcb && $preview) {
        translate([0, 0, floor_height + standoff_height])
            pcb();
    }

    if (render == "all" || render == "case") {
        // MH1 [('M3', 3)]
        translate([8.5, 6, floor_height])
        mount(3.2, 5.2, standoff_height)
            Insert_M3();
        // MH2 [('M3', 3)]
        translate([91.5, 6, floor_height])
        mount(3.2, 5.2, standoff_height)
            Insert_M3();
        // MH3 [('M3', 3)]
        translate([6, 84, floor_height])
        mount(3.2, 5.2, standoff_height)
            Insert_M3();
        // MH4 [('M3', 3)]
        translate([91.5, 60, floor_height])
        mount(3.2, 5.2, standoff_height)
            Insert_M3();
    }
}
