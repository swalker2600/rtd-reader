/*
	RTD reader box, ESP32-C3 version: LuatOS CORE-ESP32-C3, two MAX31865
	modules, the soft-latch power board, an 18650 and a 2.0" TFT + encoder
	board
	built with HDHingeBox (https://github.com/swalker2600/HDHingeBox)

	Needs HDHingeBox in the OpenSCAD library folder, e.g.
	ln -s ~/github/HDHingeBox ~/.local/share/OpenSCAD/libraries/HDHingeBox
*/

// where the boards go.  These have to come before the include, because
// depth uses them.
lidGap     = 3;      // display board to the inside of the lid's front wall
titleSpace = 13;     // strip behind the display for the name

include <HDHingeBox/HDHingeBox.scad>   // must come before the settings

$fa = 1;
$fs = ($preview) ? 1 : 0.1;
$fn = 60;

// ===============================================================
// display / build options
// ===============================================================

inplace       = false;  // true = show assembled, false = laid out for printing
showtop       = false;
showBase      = false;
showBasePlate = true;
showButtons   = true;   // include the print-in-place button cap

// ===============================================================
// major options
// ===============================================================

hinges          = true;
magHoles        = true;   // magnet closers (false = screw-down lid)
screwHoles      = false;
supports        = false;  // full height corner supports
taperedSupports = true;   // tapered corner supports (less material)
lipHeight       = 0;      // rain tight lip/seal around top edges
rims            = false;  // stiffening rim around the open end of each half
basePlate       = true;  // put all base/bottom addons onto a 1mm drop-in plate

// ===============================================================
// box dimensions (inside, mm)
// ===============================================================

angle      = 15;    // lid slope in degrees
width      = 114;
depth      = 114;
topHeight  = 44;
baseHeight = 27;

ws              = 4.8;  // wall size
topThickness    = 6;    // the display board needs 5.8 or more
bottomThickness = 1.2;

magDia = 6;   // set to the magnets you plan on using

testPart = false;   // print a small test section

// ===============================================================
// board positions
// ===============================================================

// display board, 59.5 x 69.2. lidShrink: the sloped lid's front wall sits
// further back than the base's.
tftY = -depth/2 + lidShrink + lidGap + 69.2/2;

// Layout of the base, seen from above:
//
//   back wall    PT100-1   PT100-2    XT60    usb
//                 max31865 x 2               esp32-c3
//                 power board                button (right wall)
//   front wall          18650 along the front

// esp32-c3, 51 x 21, face up with its usb end toward the back wall
espX  = 38.5;
espY  = depth/2 - 8 - 50.95/2;
espUp = 3;                    // room under the board for solder joints
usbZ  = espUp + 1.07 + 1.6;   // center of the usb port above the floor

// max31865, 25.3 x 27.8, with their terminals toward the back wall. The two
// mounting holes are 20.5 apart and 2.6 from the terminal edge.
rtdXs    = [-37.5, -9.5];
rtdBack  = depth/2 - 14;   // terminal edge of the boards
rtdHoleY = rtdBack - 2.6;
rtdUp    = 6;              // standoff height

// power board, 48.3 x 44.5, holes 44 x 39
pwrX     = -22;
pwrY     = -8;
pwrUp    = 5;
pwrScrew = 1.7;            // pilot hole for M2 screws

// 18650, lying along the front wall in a cradle
cellY      = -depth/2 + 13.8;   // leaves room to thread the zip ties
cellDia    = 19.4;         // the hole: a bare cell is 18.5
cellLength = 72;           // inside the cradle, 65 to 70 for the cell itself

// charging port, and the power button in the right wall (y, height)
xt60X   = 13;
buttonY = -18;
buttonZ = 14;

// height of a side wall cutout, from its center's height above the floor
function wallZ(z) = -baseHeight/2 + bottomThickness + z;

// ===============================================================
// cutouts
// [enable, part, side, x, y, rotate, "module", [args]]
// ===============================================================

cutouts = [
	[enable,"top",sTop,0,tftY,0,"display-tft320x240-2.0in-encoder"],

	[enable,"top",sTop,0,tftY+69.2/2+titleSpace/2,0,"write",["RTD Reader",8,true]],

	// usb-c port of the esp32-c3, with room for the plug. It reaches to the
	// end of the board.
	[enable,"base",sBack,espX,wallZ(usbZ),0,"cube",[14,8.4,(ws+6-0.5)*2]],

	// battery charging port, 4.2V from a bench supply
	[enable,"base",sBack,xt60X,wallZ(8.5),0,"xt60-male"],
	[enable,"base",sBack,0,wallZ(20),0,"write",["4.2V",4.5,true]],

	// pt100 cables
	for(i=[0,1]) [enable,"base",sBack,rtdXs[i],wallZ(7),0,"cylinder",[7]],
	for(i=[0,1]) [enable,"base",sBack,rtdXs[i]+7,wallZ(7),0,"write",[str(i+1),5,true]],

	// power button, 12mm thread
	[enable,"base",sRight,buttonY,wallZ(buttonZ),0,"cylinder",[12.2]],
];

// ===============================================================
// addons
// ===============================================================

addons = [
	[enable,"base",sBottom,espX,espY,90,"pushcage",["esp32-c3",espUp]],

	// max31865: screws at the terminal end, two rests at the header end
	for(rx=rtdXs) [enable,"base",sBottom,rx,rtdHoleY,0,"standoffs",[rtdUp,2.3,20.5]],
	for(rx=rtdXs, x=[-1,1])
		[enable,"base",sBottom,rx+x*11.4,rtdBack-27.8+2.5,0,"cube",[2.4,5,rtdUp]],

	[enable,"base",sBottom,pwrX,pwrY,0,"standoffs",[pwrUp,pwrScrew,44.5,39.5]],

	[enable,"base",sBottom,0,cellY,0,"cradle18650"],
];

// ===============================================================
// modules for this box
// ===============================================================

module userAddon(name,ws,args,top) {
	if(name == "cradle18650") aoCradle18650(ws=ws);
	else unknownModule(name);
}

// holds the lower half of the cell. Each of the two zip ties goes through a
// tunnel under the cell and up the slots in the sides. The notches in the
// ends are for the wires.
module aoCradle18650(ws) {
	wall    = 2;
	tieW    = 5.5;
	tunnelH = 2.4;
	w = cellLength + wall*2;
	d = cellDia + wall;
	h = tunnelH + 1 + cellDia/2;     // floor to the middle of the cell

	translate([0,0,ws-0.001])
		difference() {
			translate([-w/2,-d/2,0]) cube([w,d,h]);

			translate([0,0,h]) rotate([0,90,0])
				cylinder(d=cellDia,h=cellLength,center=true);

			translate([-w/2-1,-4,tunnelH+2]) cube([w+2,8,h]);   // wires

			for(x=[-1,1])                                       // zip ties
				translate([x*20-tieW/2,0,0]) {
					translate([0,-d/2-1,0.01]) cube([tieW,d+2,tunnelH]);
					translate([0,-d/2-1,0.01]) cube([tieW,2.2,h+2]);
					translate([0,d/2-1.2,0.01]) cube([tieW,2.2,h+2]);
				}
		}
}

hdbox();
