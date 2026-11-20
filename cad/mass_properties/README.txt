Z1 7th axis - mass properties for simulation
Design version: 1 m travel, no base board, wooden dovetail rails, gear B (m3, 16T) on rack B,
closed-loop NEMA 23. All values SI: kg, m, kg*m^2.

FILES
parts_own_frame.csv          one row per part type, in that part's own STL frame
instances_assembly_frame.csv one row per physical part, in the assembly frame, plus two sums:
                             MOVING CARRIAGE and FIXED BASE PARTS
mass_properties.json         the same data, inertia as full 3x3 matrices
carriage_link.urdf.xml       <inertial> for the moving carriage + a prismatic joint

FRAMES
Part frame:     the coordinate system of each STL file in the parts folder (origin at the
                part's bounding-box minimum corner, axes as in the file: X along the length).
Assembly frame: the frame of 00_whole_mechanism_no_board.stl and the "in assembly position"
                STLs. Origin on the table surface, midway between the rails, at mid-travel.
                +X along the rails, +Y across (the rack is on the -Y side), +Z up.
                Carriage shown at x = 0; the axis moves -0.5 .. +0.5 m in X.
Inertia tensor: about the part's centre of mass, axes parallel to the frame above.
                Ixy, Ixz, Iyz are the tensor's off-diagonal entries (the URDF convention,
                i.e. Ixy = -integral(x*y dm)).

MATERIALS AND DENSITIES (typical values; weigh your stock and scale if different)
Beech hardwood 720 kg/m3 (about 12 % moisture): rails, strips, runners, rack spacer, blocks, stops
Birch plywood  680 kg/m3: carriage plate, rack B, trough
PETG, 100 % infill 1270 kg/m3: gear B (a real print is usually 5-10 % lighter)
Steel S235 7850 kg/m3: optional steel plate, replaced by the Unitree fixed plate

HOW IT WAS COMPUTED
Exact polyhedral integration of each closed STL mesh (holes, teeth and dovetails included),
times the density. Checked against the closed-form box formula for the rail strip
(agrees to 4 significant figures).

BOUGHT PARTS - modelled as lumped uniform bodies
Motor  StepperOnline 23HS45-4204D-E1000, uniform box 57 x 57 x 138 mm, mass 1.9 kg (ESTIMATE:
       the product page gives no weight; 1.8 kg is listed for the same 3.0 N*m motor without
       encoder). Rotor inertia also not published there: 680 g*cm^2 used as a placeholder.
       Weigh the motor and ask StepperOnline for the rotor inertia, then replace both.
       NOTE: the STL draws the motor 76 mm long; the real body is about 138 mm. The mass
       properties use 138 mm.
Drag chain  0.10 kg total (estimate, ~0.15 kg/m nylon 15 x 30); half is added to the carriage.
Limit switches  0.010 kg each (estimate).

NOT INCLUDED - add these yourself
- Unitree fixed plate (weigh it; it bolts on the carriage plate top, z = 0.062 m).
- The Z1 arm itself (use Unitree's URDF).
- Screws, bolts, glue, wax, cables other than the drag chain.

DRIVE
No gearbox. Gear B sits directly on the motor shaft: pitch diameter 48 mm,
150.8 mm of travel per motor turn. Reflected inertia of rotor + gear at the carriage
is about 0.14 kg: (rotor placeholder 680 g*cm^2 + gear 1.48e-5 kg*m^2) / r^2, r = 0.024 m.

URDF JOINT VALUES
damping 20 N*s/m and friction 25 N are rough guesses for waxed wood on wood with an 8 kg
moving load. Measure them on the built axis (force to start moving, force at constant speed).
