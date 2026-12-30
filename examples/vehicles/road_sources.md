# Road vehicle concept packs: sources and assumptions

These packs (`schemas/examples/assemblies/bicycle.json`, `car.json`, and
`truck.json`) are preliminary, to-scale concept models for the CAD/CAM/FEA loop.
They are **not** OEM drawings, type-approved designs, road-legal vehicles, or
manufacturing releases.

## Reference dimensions and public sources

| Pack | Concept target | Public reference used for the target range |
| --- | --- | --- |
| City bicycle | 1.80 m long, 0.62 m wide, 1.10 m high; 1.12 m wheelbase; 0.68 m wheel outside diameter; 700C rims | 700C wheels use a 622 mm bead-seat diameter (ISO 5775); a 700 x 30C-class tyre gives about a 0.68 m outside diameter. See [Michelin, Bike Tire Sizes Explained](https://www.michelinman.com/bicycle/bicycle-tips-and-advice/bike-tire-basics/bike-tire-sizes) and [BikeRadar, 700c wheels explained](https://www.bikeradar.com/advice/buyers-guides/700c-wheels). Bicycle geometry ranges are summarised at [Wikipedia, Bicycle geometry](https://en.wikipedia.org/wiki/Bicycle_geometry). |
| Four-door sedan | 4.70 m long, 1.85 m wide, 1.45 m high; 2.80 m wheelbase; 0.66 m wheels | Representative of a generic mid-size sedan package. See [Wikipedia, Mid-size car](https://en.wikipedia.org/wiki/Mid-size_car) and [Wikipedia, Car classification](https://en.wikipedia.org/wiki/Car_classification). No single production model is copied. |
| Class 6 box truck | 8.50 m long, 2.50 m wide, 3.40 m high; 4.95 m wheelbase; six 0.95 m wheels (two front, four rear duals) | FHWA Class 6 is 19,501 to 26,000 lb GVWR (about 8,845 to 11,793 kg); Class 6 includes medium-size cargo and delivery trucks, commonly with six tyres or more. See [FHWA Field Operations Guide, vehicle silhouettes](https://ops.fhwa.dot.gov/publications/fhwahop10014/long_f21.htm) and [US DOE AFDC, Vehicle Weight Classes](https://afdc.energy.gov/data/widgets/10380). |

The FHWA class definition is a gross vehicle weight rating (vehicle plus
fluids, occupants, and cargo). The pack's `mass_budget_kg = 12000` is a
modelling cap near that class range, not a GVWR claim. The modelled BOM mass
includes no cargo or occupants and is not a legal weight rating.

## What is modelled

- Bicycle: diamond frame tubes, fork, 24-spoke wheels, axles, rotors,
  chainring, cranks, pedals, chain runs, cassette, derailleurs, brake calipers,
  brake pads, levers and cables, headset bearing cups, saddle, grips, lights,
  reflectors, pedal reflectors, rack, fenders, stays, representative bolts and
  washers, and one steel mounting plate bracket (`frame.mounting_plate`) for
  qualification.
- Car: body panels, bumpers, roof, glass, lights, mirrors, hinges, latches, door
  hardware, four wheels with 5-spoke rims, rotors, calipers, hoses and wheel
  speed sensors, brake booster, master cylinder and fluid reservoir, brake and
  accelerator pedals,
  gear shifter and cable, control arms, springs, shocks, subframes, anti-roll
  bars, steering, engine block and internals, flywheel, transmission gears,
  driveshaft, differential, exhaust with oxygen sensor, cooling with washer
  reservoir and hose, electrical, fuel system, cabin parts, lug wrench, and one
  steel mounting plate bracket (`body.mounting_plate`) for qualification.
- Truck: ladder frame, crossmembers, gussets, mounts, bolts, cargo box panels,
  doors, bows, ribs, rails, hinges, lights, cab shell, glass, doors, mirrors,
  steps, grab handles, air horns, six wheels, rotors, calipers, slack adjusters,
  brake chambers, air compressor and air dryer, front and rear mud flaps, leaf
  springs, hangers, shocks, U-bolts, steering, engine and internals,
  transmission, driveshaft, axle, exhaust stack, cooling, fuel and air tanks,
  fuel water separator, batteries with disconnect switch, brake/clutch/
  accelerator pedals, gear shifter, seats, sleeper bunk, dashboard, lighting,
  and one steel mounting plate bracket (`chassis.mounting_plate`) for
  qualification.

## Current pack totals (2026-12-30, phase 3)

| Pack | Component types | Instances | Extents L x W x H (m) | BOM mass (kg) | Budget (kg) | Roots / parent links / max depth | Joints | Qualification plate |
| --- | ---: | ---: | --- | ---: | ---: | --- | --- | --- |
| Bicycle | 97 | 115 | 1.80 x 0.62 x 1.10 | 14.525 | 20 | 6 / 91 / 8 | 9 revolute | `frame.mounting_plate` (`BIKE-PLT-001`) |
| Car | 312 | 361 | 4.70 x 1.85 x 1.45 | 1,588.535 | 2000 | 11 / 301 / 6 | 4 prismatic, 13 revolute | `body.mounting_plate` (`CAR-PLT-001`) |
| Truck | 377 | 553 | 8.50 x 2.50 x 3.40 | 10,422.513 | 12000 | 14 / 363 / 7 | 4 prismatic, 13 revolute | `chassis.mounting_plate` (`TRK-PLT-001`) |

## Hierarchy, joints, and qualification bracket

- Every component except one root per subsystem has a `parent` field. Each
  subsystem root is the designated component in the generator (for wheels, the
  axle beam) and all other components form a multi-level tree inside that
  subsystem. Parent links stay inside one subsystem and are acyclic. Maximum
  depth is 8 (bicycle), 6 (car), and 7 (truck). New parts use functional
  parents: bicycle pedal reflectors attach to their pedals, the car brake
  booster/master cylinder/reservoir sit in `body` under the floor pan, and the
  truck air dryer sits in `chassis` under the left frame rail.
- Each pack has a top-level `joints` array of explicit kinematic joints. The
  current sets cover wheel spin (all wheels, revolute about the axle), bicycle
  fork steering, cranks, pedals, cassette, jockey wheel and kickstand, car
  steering wheel, four door hinges, four suspension shock travel joints,
  driveshaft, differential, transmission input shaft and cooling fan, and truck
  steering wheel, two cab door hinges, four suspension travel joints,
  driveshaft sections, differential and cooling fan. These are topological
  links for the kinematics adapter, which screens 5 travel samples per joint
  for STEP collisions and an 8-candidate clearance estimate; no dynamics or
  continuous swept-volume checks are included.
- Each pack has exactly one `plate` bracket, made of `steel_1018_nominal`, with
  the contract plate dimensions 0.12 x 0.08 x 0.012 m and four 8 mm through
  holes. Its position is inside the existing envelope, so it does not change
  the pack extents or scale ratio. It exists so the real plate CAD -> QA -> FEA
  -> drawing -> CAM chain can qualify a physical part from each vehicle pack.
- Representative fastener detail was added as actual closed solids: wheel lug
  bolts, brake caliper bolts, door hinge bolts, subframe bolts and nuts, seat
  mount bolts, engine mount bolts (car), U-bolt nuts, chassis crossmember nuts,
  roof-bow washers, cargo and cab hinge bolts, shock bolts, seat mount bolts,
  cab mount washers (truck), rack washers, caliper bolts, seat clamp bolt and
  fender-stay bolts (bicycle). These are representative families, not a
  complete fastener schedule.

## Simplifications and known limits

- Geometry uses only the eight generic assembly kinds in
  `docs/ASSEMBLY_CONTRACTS.md`. Detailed parts are built from real closed
  solids, not loaded meshes.
- Typical-part coverage was extended on 2026-12-28. The added parts are small
  closed solids placed at functional locations, and all three packs pass the
  default `assembly_interference` check with zero interference pairs and zero
  overlap volume (default touching contacts: 5 bicycle, 25 car, 23 truck).
  Strict mode passed on all five final packs with zero pairs and zero overlap
  (`tests/gates/STRICT_INTERFERENCE.md`).
- The 2026-12-28 follow-up fixed the earlier detached parts: the car steering
  column, rim and three spokes form one connected wheel assembly; the car rear
  anti-roll bar sits at the rear axle with its links; the truck exhaust
  connector joins the muffler outlet to the stack; the truck oil dipstick sits
  beside the engine block; the truck left battery cable starts at the battery
  and routes above the frame rail; and the truck rear inner and outer calipers
  sit next to their rotors (the outer calipers are thinner to fit between the
  dual wheels and the leaf spring). The car bellhousing is also an on-axis tube
  with the flywheel inside. The layouts remain concept-level, and the air-brake
  chambers and slack adjusters stay inboard on the axle to clear the frame.
- The 2026-12-30 follow-up fixed motion collisions without zeroing joint travel:
  bicycle front fender stays moved outboard (y +/-0.075 m) and fork steer set to
  +/-0.40 rad; kickstand fold limited to -1.50..0.00 rad to clear the rear tyre;
  car steering-wheel spin axis aligned with the rim tube (x); front and rear
  door joints now pivot at front-edge hinge solids, door trim/speakers/window
  motors move with their doors, the front fender was shortened to clear the
  hinge swing, rear doors shortened 20 mm, latches moved inboard, driveshaft
  levelled, differential detached from the driveshaft subtree, front springs
  raised and rear springs kept at base height with +/-0.02 m suspension travel;
  car heater core moved to x=2.06 m to clear the input shaft. Truck
  steering-wheel spin axis aligned with the rim tube, cab doors now pivot at
  front-edge hinge solids with armrests parented to the doors, half shafts and
  centre bearing fixed to the transmission case, suspension travel set to
  +/-0.015 m, fan blades shortened to 0.10 m to clear the shroud, and cab
  heater core moved to x=2.35 m to clear the seat cushion.
  Measured in the 2026-12-30 Gate G6 run: bicycle joints 9, touching contacts
  5, unexpected-contact warnings 3; car joints 17, touching contacts 14,
  unexpected-contact warnings 13; truck joints 17, touching contacts 22,
  unexpected-contact warnings 15. Default interference has 0 overlap pairs and
  0 missing required mates for all three packs. The STEP motion screen passes
  all three with 0 collision pairs and clearance estimates 0.002986 m
  (bicycle), 0.0 m (car, touching-only closest approach) and 0.002010 m
  (truck). Rod/tube joint origins use the member midpoint.
- The generator self-check now includes attachment regression checks (AABB gap
  limits of 0.01 m for pedals, brake pads, headset cups, steering ring/column
  and spokes, rear links, calipers/rotors, brake booster/master cylinder,
  dipstick/block, and wheel-speed sensors; 0.02 m for the battery cable; 0.06 m
  for the exhaust connector to the stack).
- A `wheel` has one `material_id`; these packs use `rubber_tire` for the whole
  wheel, so the BOM mass approximates a tyre-plus-wheel assembly rather than
  separating rim alloy from rubber.
- Engine internals, gear sets, and some suspension and body parts were
  separated or relocated into clear bands to remove solid overlaps. The packs
  pass the default `assembly_interference` check with zero overlap, but they
  are still representative concept solids, not valid for service loads or
  kinematic motion.
- Body and cargo skins are thin solid boxes. They are not stamped, formed, or
  ruled panels. Interior trim, seals, hoses, wiring branches, and bearings are
  represented only by the listed components. Fasteners are representative
  families only; there is no complete fastener schedule, preload, thread
  engagement, or locking detail.
- Fluids, fuel, oil, coolant, cargo, riders, passengers, and luggage are not
  added to the BOM mass.
- No 3D interference, fastener engagement, crash, fatigue, NVH, aero, or
  manufacturing (DFM) check has been run by the generator. They fit the
  declared envelope by analytic geometry only.
- The generator's self-check verifies schema keys, parameter rules, class
  envelope limits, required subsystems, instance counts, analytic bounds,
  analytic volume, mass budget, unique ids, parent references (same subsystem,
  no cycles, exactly one root per subsystem), hierarchy depth, joint keys,
  types, axes, limits, child uniqueness, parent references, resolved-tree
  cycles, and the exact qualification plate component. Real CadQuery STEP
  build, independent QA, interference scan, and kinematics are separate loop
  stages.

## Reproduce

```bash
python3 examples/vehicles/generate_road_vehicles.py
```

The script is deterministic and uses only the Python standard library. The
three JSON files regenerate byte-for-byte from the same script.

## Planner and detail additions

`examples/vehicles/vehicle_planner.py` is a deterministic starter planner. It
takes a vehicle class, optional envelope, optional subsystem list, and mass
budget, then emits a minimal valid `loop.assembly-spec.v1` JSON with required
subsystems, one qualification plate bracket, hierarchy, joints, and geometry
that reaches the declared envelope. Template defaults live in
`examples/vehicles/vehicle_planner_template.json`. Extra subsystems are allowed
for road classes only. Generated starter packs are concept geometry for the
loop gates, not release data. Example:

```bash
python3 examples/vehicles/vehicle_planner.py --class car \
  --envelope 5.2 2.0 1.6 --out .runs/planner/car.json
```

The road generators now add representative hub bearings, headset and crank
seals, an oil-pan gasket, a coolant pump, extra wiring branches, hydraulic
brake lines, and rack/cargo/body fastener rows. Each new part is placed by an
analytic AABB free-slot search with positive clearance, so the output stays
clash-free without widened tolerances. The generators also write
`examples/vehicles/road_fastener_schedules.json` with bolt, nut, washer, rivet,
and lockbolt counts derived from the component pattern counts, and the self-check
rejects any schedule whose quantities or totals differ from the BOM/geometry
instances. Fastener schedules remain representative only; they are not a
complete OEM schedule, preload, or thread-engagement model.

## Joint-mate mounts and motion clearance cleanup (2026-12-30)

The interference adapter now ties every required mate to the resolved joint
parent using exact solid distance. Joint parents must stay in the same
subsystem, so the road generators add or redirect real same-subsystem mounts:

- Bicycle: the cassette is parented to the derailleur hanger (same drivetrain
  subsystem), and the rear derailleur hangs from the chainring.
- Car: front door hinges attach to the A-pillar, rear hinges to the B-pillar
  (B-pillar moved 40 mm to meet the hinge), and the differential has a
  dedicated mount bracket below the floor pan. Front shock lower points were
  raised slightly to clear the floor pan while meeting the lower arm. The
  windshield and sun visors were moved clear of the steering-wheel and
  hand-wheel sweep. Rear doors and mirrors were shortened/placed to clear
  adjacent parts through travel.
- Truck: cab door hinges attach to new static hinge-mount brackets on the
  front lower panel; outer dual wheels are jointed to the inner dual wheel
  (which is jointed to the axle); the steering wheel is jointed to the column;
  the differential is jointed to the left half shaft; the fan hub is jointed
  to the radiator and its clearance shifts were removed. Lug bolts on all
  wheels were moved to the outer wheel face and their old clearance shifts
  removed, so wheel spin no longer sweeps bolts through suspension and brake
  parts.

Verified on the final regenerated packs with the current adapters (2026-12-30):
default interference passes for bicycle, car and truck with 0 overlaps,
0 missing required mates. Touching pairs are 5 / 14 / 22. Unexpected contacts are flagged as
warnings: 3 / 13 / 15. The STEP motion screen passes all three with
0 collision pairs and 5-sample travel screening (45 / 85 / 85 samples).
Clearance estimates are 0.002986 m (bicycle), 0.0 m (car, touching-only
closest approach), and 0.002010 m (truck).
These remain concept screens, not mechanism dynamics or road-legality data.
