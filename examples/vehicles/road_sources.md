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

## Current pack totals (2026-12-28, phase 3)

| Pack | Component types | Instances | Extents L x W x H (m) | BOM mass (kg) | Budget (kg) | Roots / parent links / max depth | Joints | Qualification plate |
| --- | ---: | ---: | --- | ---: | ---: | --- | --- | --- |
| Bicycle | 89 | 101 | 1.80 x 0.62 x 1.10 | 14.395 | 20 | 5 / 84 / 8 | 9 revolute | `frame.mounting_plate` (`BIKE-PLT-001`) |
| Car | 299 | 341 | 4.70 x 1.85 x 1.45 | 1,626.642 | 2,000 | 11 / 288 / 5 | 13 revolute, 4 prismatic | `body.mounting_plate` (`CAR-PLT-001`) |
| Truck | 366 | 533 | 8.50 x 2.50 x 3.40 | 10,515.422 | 12,000 | 14 / 352 / 6 | 13 revolute, 4 prismatic | `chassis.mounting_plate` (`TRK-PLT-001`) |

## Hierarchy, joints, and qualification bracket

- Every component except one root per subsystem has a `parent` field. Each
  subsystem root is the designated component in the generator (for wheels, the
  axle beam) and all other components form a multi-level tree inside that
  subsystem. Parent links stay inside one subsystem and are acyclic. Maximum
  depth is 8 (bicycle), 5 (car), and 6 (truck). New parts use functional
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
  links and single-joint range-of-motion inputs for the kinematics adapter; no
  dynamics, clearances, or swept-volume checks are included.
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
