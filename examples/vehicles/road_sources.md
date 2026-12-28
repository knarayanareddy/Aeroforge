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

- Bicycle: diamond frame tubes, fork, 24-spoke wheels, rotors, chainring,
  cranks, pedals, chain runs, cassette, derailleurs, brake calipers, levers and
  cables, saddle, grips, lights, reflectors, rack, fenders, stays, bolts, and
  one steel mounting plate bracket (`frame.mounting_plate`) for qualification.
- Car: body panels, bumpers, roof, glass, lights, mirrors, hinges, latches, door
  hardware, four wheels with 5-spoke rims, rotors, calipers and hoses, control
  arms, springs, shocks, subframes, anti-roll bars, steering, engine block and
  internals, transmission gears, driveshaft, differential, exhaust, cooling,
  electrical, fuel system, cabin parts, and one steel mounting plate bracket
  (`body.mounting_plate`) for qualification.
- Truck: ladder frame, crossmembers, gussets, mounts, bolts, cargo box panels,
  doors, bows, ribs, rails, hinges, lights, cab shell, glass, doors, mirrors,
  steps, air horns, six wheels, rotors, calipers, slack adjusters, brake
  chambers, leaf springs, hangers, shocks, U-bolts, steering, engine and
  internals, transmission, driveshaft, axle, exhaust stack, cooling, fuel and
  air tanks, batteries, seats, sleeper bunk, dashboard, lighting, and one steel
  mounting plate bracket (`chassis.mounting_plate`) for qualification.

## Current pack totals (2026-12-28, phase 2)

| Pack | Component types | Instances | Extents L x W x H (m) | BOM mass (kg) | Budget (kg) | Roots / parent links / max depth | Qualification plate |
| --- | ---: | ---: | --- | ---: | ---: | --- | --- |
| Bicycle | 77 | 80 | 1.80 x 0.62 x 1.10 | 15.246 | 20 | 5 / 72 / 1 | `frame.mounting_plate` (`BIKE-PLT-001`) |
| Car | 240 | 268 | 4.70 x 1.85 x 1.45 | 1,702.545 | 2,000 | 11 / 229 / 1 | `body.mounting_plate` (`CAR-PLT-001`) |
| Truck | 304 | 437 | 8.50 x 2.50 x 3.40 | 10,951.281 | 12,000 | 14 / 290 / 1 | `chassis.mounting_plate` (`TRK-PLT-001`) |

## Hierarchy and qualification bracket

- Every component except one root per subsystem has a `parent` field. The root
  is the first component generated for that subsystem; all other components in
  the same subsystem point to that root. Parent links stay inside one subsystem
  and are acyclic.
- Each pack has exactly one `plate` bracket, made of `steel_1018_nominal`, with
  the contract plate dimensions 0.12 x 0.08 x 0.012 m and four 8 mm through
  holes. Its position is inside the existing envelope, so it does not change
  the pack extents or scale ratio. It exists so the real plate CAD -> QA -> FEA
  -> drawing -> CAM chain can qualify a physical part from each vehicle pack.
- The bracket added about 0.88 kg to each pack's BOM mass. All pack masses
  remain below their budgets.

## Simplifications and known limits

- Geometry uses only the eight generic assembly kinds in
  `docs/ASSEMBLY_CONTRACTS.md`. Detailed parts are built from real closed
  solids, not loaded meshes.
- A `wheel` has one `material_id`; these packs use `rubber_tire` for the whole
  wheel, so the BOM mass approximates a tyre-plus-wheel assembly rather than
  separating rim alloy from rubber.
- Engine internals, gear sets, and some suspension parts are overlapping
  representative solids inside their housings. They contribute volume and mass
  but are not valid for service loads or kinematic motion.
- Body and cargo skins are thin solid boxes. They are not stamped, formed, or
  ruled panels. Interior trim, seals, hoses, wiring branches, fasteners, and
  bearings are represented only by the listed components.
- Fluids, fuel, oil, coolant, cargo, riders, passengers, and luggage are not
  added to the BOM mass.
- No 3D interference, fastener engagement, kinematics, crash, fatigue, NVH,
  aero, or manufacturing (DFM) check has been run on these packs. They fit the
  declared envelope by analytic geometry only.
- The generator's self-check verifies schema keys, parameter rules, class
  envelope limits, required subsystems, instance counts, analytic bounds,
  analytic volume, mass budget, unique ids, parent references (same subsystem,
  no cycles, exactly one root per subsystem), hierarchy depth, and the exact
  qualification plate component. Real CadQuery STEP build and independent QA
  are separate loop stages.

## Reproduce

```bash
python3 examples/vehicles/generate_road_vehicles.py
```

The script is deterministic and uses only the Python standard library. The
three JSON files regenerate byte-for-byte from the same script.
