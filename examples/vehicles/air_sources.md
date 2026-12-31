# Airliner concept packs: sources, scope, and self-check

These two packs are **preliminary concept geometry** for the loop engine's
multi-part assembly layer. They are not OEM drawings, not airworthy, not
manufacturing data, and have no certification value. They use only public,
approximate reference dimensions. No Airbus or Boeing proprietary geometry,
loads, material data, or drawings were used.

## Files

- `schemas/examples/assemblies/boeing_757_200.json` — 757-200 concept pack.
- `schemas/examples/assemblies/airbus_a380_800.json` — A380-800 concept pack.
- `examples/vehicles/generate_airliners.py` — deterministic generator and
  contract self-check (standard library only).

Regenerate and check:

```bash
python3 examples/vehicles/generate_airliners.py
```

## Public reference data used

| Item | 757-200 | A380-800 | Public source |
| --- | ---: | ---: | --- |
| Overall length | 47.32 m | 72.72 m | Boeing ACAP, EASA TCDS, Airbus ACAP; public summaries |
| Wingspan | 38.05 m | 79.75 m | same |
| Tail height | 13.56 m | 24.09 m | Boeing 757 specifications; Airbus ACAP / public summaries |
| Fuselage width | 3.70 m | 7.14 m | Boeing / public summaries; Airbus facts |
| MTOW | 115,680 kg | 575,000 kg | Boeing 757 / Eurocontrol; Airbus ACAP weight variant |
| Typical 3-class / 2-class seating | 200 (2-class) | 555 (3-class) | Boeing 757 two-class data; Airbus ACAP standard seating |
| Engines | 2 | 4 | EASA TCDS; Airbus facts |
| Landing-gear wheels | 6 (2 nose + 4 main) | 22 (2 nose + 20 main) | public summaries; gear layout is a concept arrangement |

Notes:

- Public sources differ slightly by weight variant and rounding (for example
  A380 MTOW 560 t, 573 t, or 575 t; A380 height 24.09 m or 24.1 m). The packs
  use the 575,000 kg A380 ACAP weight variant and 24.09 m height.
- Seating on the A380 is arranged as 555 modeled seats: 12 first, 60 business,
  56 premium economy, and 280 economy on the main deck; 84 business and 63
  premium economy on the upper deck. Real airline layouts differ.
- The 757 is arranged as 32 premium and 168 economy seats (200 total).

### Links

- Boeing, *757-200/-300 Airplane Characteristics for Airport Planning* (Rev H,
  December 2024): https://www.boeing.com/content/dam/boeing/v2/airports/acaps/757_Rev_H.pdf
- Boeing, *757-200 and 757-300* general arrangement / payload-range sheet:
  https://www.boeing.com/content/dam/boeing/v2/company/startupboeing/historical/757_passenger.pdf
- EASA, *Type-Certificate Data Sheet EASA.IM.A.205 Boeing 757* (Issue 06):
  https://www.easa.europa.eu/en/downloads/7246/en
- 757 specifications (public fan reference): https://www.757.org.uk/757/specifications.html
- EUROCONTROL Aircraft Performance Database, B752:
  https://contentzone.eurocontrol.int/aircraftperformance/details.aspx?ICAO=B752
- Airbus, *A380 Aircraft Characteristics — Airport and Maintenance Planning*
  (December 2026): https://mediaassets.airbus.com/pm_38_947_947448-2ahmdopq8d.pdf?fileName=airbus-commercial-aircraft-ac-a380-dec-2026.pdf
- Airbus, *A380 Facts and Figures* (February 2022):
  https://www.airbus.com/sites/default/files/2025-01/airbus-a380-facts-and-figures-february-2022.pdf
- Skybrary, *Airbus A-380-800*: https://skybrary.aero/aircraft/a388
- Public A380 22-wheel and seating summary:
  https://flyawaysimulation.com/ask/answers/airbus-a380-dimensions-capacity-layout

## Model self-check results (2026-12-31)

`python3 examples/vehicles/generate_airliners.py` prints two JSON reports and
ends with `SELF-CHECK PASSED`. Current values:

| Metric | 757-200 concept | A380-800 concept |
| --- | ---: | ---: |
| Component types | 306 | 508 |
| Expanded instances | 1,376 | 3,001 |
| Envelope (L x W x H) | 47.32 x 38.05 x 13.56 m | 72.72 x 79.75 x 24.09 m |
| Analytic bounds (L x W x H) | 47.32 x 38.05 x 13.56 m | 72.72 x 79.75 x 24.09 m |
| Scale ratio (L / W / H) | 1.0 / 1.0 / 1.0 | 1.0 / 1.0 / 1.0 |
| Measured STEP volume (G6) | 57.049 m3 | 224.471 m3 |
| Analytic BOM mass | 89,852.3 kg | 372,693.9 kg |
| Mass budget | 115,680 kg | 575,000 kg |
| Mass margin | 25,827.7 kg | 202,306.1 kg |
| Required subsystems | all 8 present | all 8 present |
| Hierarchy parent links / max depth | 298 / 8 | 500 / 11 |
| Explicit joints (moving) | 31 (31) | 51 (51) |
| Joint types | 21 revolute, 10 prismatic | 27 revolute, 24 prismatic |

Instance counts by subsystem:

| Subsystem | 757 | A380 |
| --- | ---: | ---: |
| fuselage | 173 | 328 |
| wing | 188 | 302 |
| empennage | 78 | 93 |
| propulsion | 60 | 120 |
| landing_gear | 38 | 80 |
| cabin | 731 | 1911 |
| systems | 56 | 75 |
| payload | 52 | 92 |
| **Total** | **1,376** | **3,001** |

## What the packs include

- Fuselage: nose/radome shell, constant or double-deck barrel shells, tail
  cone, wing-body and dorsal fairings, crown stringers, navigation/tail lights,
  anti-collision beacons, pitot probes, static ports, and angle-of-attack vanes.
  Hollow elliptical lofts with explicit wall thickness.
- Wings: left and right tapered, aft-swept (positive sweep moves the leading
  edge aft as span increases), dihedral hollow wing panels with NACA 00xx
  sections; spars (tubes) with upper and lower flange caps over the inboard
  wing span; rib groups (boxes); leading-edge slats (inboard/outboard); flaps;
  upper-surface spoilers; ailerons; flap track fairings; wingtip fairings
  (winglets on the 757, tip fairings on the A380); leading-edge stringers; and
  stepped wing-root fairings bridging the elliptical fuselage side to the flat
  wing root. The A380 pack includes inboard and outboard ailerons and flap
  boxes. Spar flange caps use the same carbon-fibre material as their spars.
- Empennage: left and right horizontal stabilisers, vertical fin, ribs, fin and
  stabiliser spars, elevators, rudder, elevator and rudder trim tabs, tip
  fairing, actuator.
- Propulsion: 2 engines (757) or 4 engines (A380), each with hollow nacelle,
  fan disk, spinner, exhaust nozzle, pylon, thrust-reverser cascades, accessory
  gearbox, compressor disk and second compressor stage, turbine disk and second
  turbine stage, engine mounts, and fuel-feed line.
- Landing gear: nose, body, and wing gears as applicable; struts, axles, bogie
  beams, torque links, drag/side braces, doors, brake assemblies, nose-gear
  shimmy damper and steering actuator, and the full wheel count (6 for 757;
  22 for A380). Brake assemblies are representative `steel_1018_nominal`
  concept solids. Each wheel is a fused tire, rim, hub, and spoke model.
- Cabin: main/upper window rows, passenger/service/cargo doors, cockpit
  glazing, floor beams, frames, overhead bins, galleys, lavatories, and 200 or
  555 seats. Every seat has a cushion, backrest, and headrest.
- Payload: lower-hold loaded containers, cargo floor beams, barriers, cargo
  doors.
- Systems: avionics racks, air-conditioning packs and ducts, oxygen bottles,
  hydraulic lines, electrical trays, buses and wiring harnesses, flight-control
  actuators, fuel lines, fuel vents, wing fuel-tank bladders, APU shell and
  exhaust, weather radar, antennas, batteries, and (A380) ram-air inlet.
- Representative fastener families: wing lower-skin rivet rows and upper-skin
  lockbolt rows; flap hinge bolts; stabiliser skin rivets and fin-spar rivets;
  cabin and upper-deck window plug lockbolts; passenger/main/upper-deck door
  hinge pins; overhead-bin attachment bolts; cargo floor and container
  tie-down bolts; pylon mount bolts and locknuts on every engine; and hydraulic
  line clamp bolts. They are modeled as small `rod`/`box` families, not a
  complete aircraft fastener list.
- Joints: explicit revolute joints drive the ailerons, elevators, rudder,
  flaps, slats, spoilers, elevator/rudder trim tabs, landing-gear retraction,
  engine fans, and passenger/main/upper-deck doors (31 on the 757, 51 on the
  A380). The A380 also has four prismatic landing-gear shock joints on the body
  and wing bogie beams. Every joint has a same-subsystem parent, finite axis
  and limits, one child instance, and a connected acyclic resolved instance
  tree.
- Qualification bracket: one `plate` component per pack (`cabin.mounting_plate`,
  `B752-PLT-001` / `A388-PLT-001`) with the fixed phase 2 mounting-plate
  parameters, inside the cabin envelope. It is a real bracket for the
  `qualify-component` plate loop, not a structural aircraft part.
- Hierarchy: every component except one root per subsystem has a `parent` in
  the same subsystem: 259 links and max depth 6 for the 757; 445 links and max
  depth 8 for the A380. The roots remain the first component of each subsystem.
  The tree follows real assemblies such as wing side -> spar -> flange cap,
  wing side -> spar -> rib -> rivet, fuselage barrel -> tail -> fairing, cabin
  seat column -> back -> head, engine nacelle -> pylon -> mount -> bolt, and
  elevator/rudder -> trim tab. Weather radar hangs from the avionics rack,
  landing-gear brakes from their bogie beam, and lights/probes from their
  fuselage nose or shell station. It is still a concept-level tree, not a full
  zone/installation breakdown.

## Known limits and honest notes

- **Not real aircraft data.** The shapes are generic concept geometry from the
  allowed `box`, `tube`, `rod`, `wheel`, `wing`, `fuselage`, and `nacelle`
  kinds. They are not suitable for aerodynamic, loads, flutter, crash, or
  certification work.
- **Mass is a roll-up, not a weight statement.** The model mass is analytic
  volume x nominal material density x quantity. It excludes fuel and does not
  use OEM material allowables. The A380 result (about 377 t) is in the order of
  a loaded but not full-fuel aircraft; the 757 result (about 95.0 t) is in the
  order of empty-plus-payload weight. Both are below the MTOW budget.
- **Loaded cargo containers are solid boxes.** They are payload proxies, not
  real ULD tare/payload models.
- **Wheels use one material per fused component.** The entire wheel is declared
  as `rubber_tire`; the rim, hub, and spokes are geometry inside that component,
  not separately costed aluminum or titanium parts.
- **Loft and shell approximations.** Fuselage and nacelle lofts are straight
  ruled lofts between two elliptical sections; there is no cockpit-window
  cutout, door cutout, or wing-fuselage blending surface.
- **No complete wiring, piping, fasteners, or systems routing.** These are
  representative components and arrays, not a full manufacturing bill of
  materials.
- **Checks run for this pack update.** `python3 examples/vehicles/generate_airliners.py`
  self-check passes for both packs, and two consecutive runs produce identical
  JSON bytes. The self-check verifies schema fields, exact kind parameters, volume
  and mass formulas, instance budget, required subsystems, envelope bounds,
  multi-level parent hierarchy, joint schema and resolved-tree acyclicity, and
  the qualification bracket. It also checks attachment gaps for root fairings,
  shell-mounted windows/doors (position, rotation, and row offset), window plug
  rows, engine gearboxes, fuel lines, mounts, landing-gear mechanisms, trim tabs,
  spar flange caps, and wingtip lights, and runs a negative gearbox-detach check.
  The full seven-stage assembly gate and strict interference gate both pass
  for the final packs; see `tests/gates/ASSEMBLY_GATE.md` and
  `tests/gates/STRICT_INTERFERENCE.md` for the recorded results.
- **Clearance and attachment fixes, still not certified.** The wing, tail and
  attached parts use the correct aft-sweep convention: ribs, spars, flange
  caps, slats, flaps, ailerons, spoilers, flap fairings, winglets/tip fairings,
  lights, fasteners, fuel system parts, and engines/pylons follow the swept
  wing. Doors, cargo doors, cockpit windows, and window rows are thin plates
  mounted tangent to the curved fuselage with small gaps and updated hinge
  pins. Stepped wing-root fairings bridge the fuselage side to the wing root.
  Engine gearboxes sit 5 mm below the nacelle loft at their forward face, fuel
  lines start on the inboard gearbox face, engine mounts meet the pylon faces
  with a 1 mm clearance, and body gear doors meet their struts. Window plug rows
  start 1-2 mm outside the shell skin.
  The generator self-check now computes attachment regressions for root
  fairings, shell-mounted windows/doors, trim tabs, spar flange caps, and
  wingtip lights, so a detached part fails the self-check even when overlap is
  zero. Fan blade rows, fuselage pressure bulkheads beyond the existing frames,
  and separate brake discs/calipers are not modeled; those remain future detail
  work. Fasteners are representative families, not a complete bill of
  materials. No airworthiness, certification, or OEM approval is claimed.
- **The mounting-plate bracket uses steel 1018 nominal** so the existing plate
  qualification loop can analyze it. It contributes about 0.9 kg and does not
  change the envelope. It is not sized for aircraft loads.

## Planner and detail additions

`examples/vehicles/vehicle_planner.py` also supports the `airliner` class. It
emits a minimal starter concept with a hollow fuselage shell, two aft-swept
wings, one nacelle, landing-gear wheels, subsystem markers, explicit joints,
one qualification plate bracket, and geometry that reaches the declared
envelope. The airliner subsystem list must be exactly the required list. The
same script and template serve all four classes; see `road_sources.md` for the
CLI example.

The airliner generators now add representative gearbox input seals and housing
gaskets, pylon-mount washers, fuel boost pumps, cabin door seals, cargo door
gaskets, wiring and hydraulic branches, and landing-gear hub bearings. Placement
uses the same analytic AABB free-slot search with positive clearance. The
generators write `examples/vehicles/air_fastener_schedules.json` and the
self-check verifies every schedule quantity and total against the component
pattern counts and BOM/geometry instances. Fastener counts remain
representative only, not a complete OEM schedule or preload model.

## Motion and contact cleanup (2026-12-30)

The moving joints now pass the STEP-based motion screen on both airliners
(`motion_geometry_checked=true`, `motion_collision_free=true`, 0 collision
pairs; 155 samples for the 757-200 and 255 for the A380-800). Fixes:

- Flap track/fairing bodies are parented to the wing torsion box, not to the
  moving outboard flap, so they stay with the wing during flap travel.
- Engine fan rotors use a centred `wheel`-kind disk instead of a `rod`. Rod
  components carry a zero position marker, so a revolute joint on a rod rotated
  about the global origin; the centred disk rotates about the real shaft axis.
- Passenger, main-deck, and upper-deck doors use a prismatic outward plug
  translation (0.30-0.35 m) with fixed hinge pins, instead of a rotation about
  the door centre that swung half the panel through the cabin.
- Spoilers use a small upward prismatic deployment (0.12-0.15 m), and landing
  gear shock travel is modelled as downward bogie extension (0.25 m).
- A380 oxygen bottles stop below the seat-cushion plane, and the
  air-conditioning packs sit clear above the cargo barrier.

Default `assembly_interference` passes with 0 overlap and 0 missing required
mates. Touching pairs are 156 (757-200) and 328 (A380-800); contacts are
classified as 16 intended plus 140 flagged unexpected warnings (757-200) and 44
intended plus 284 flagged unexpected warnings (A380-800). Unexpected contacts
are relation gaps in the concept hierarchy and are reported as warnings, not
waived. These are concept-level motion and contact screens, not mechanism
dynamics or airworthiness evidence.

Further fixes after the stricter motion review (2026-12-30):

- Nose gear doors are fixed to the landing-gear root instead of being carried
  by the retracting drag brace. The nose gear retract joint is screened over a
  collision-free partial range of 0.45 rad instead of the full 1.45 rad:
  because a revolute joint pivots about the strut midpoint, the full sweep
  moved the drag brace into the nose shell. Full stowage needs a multi-link
  gear model and is a documented limit, not a hidden waiver.
- The 757-200 and A380-800 generators were regenerated after these changes; the
  self-check still passes and repeated runs are byte-identical.

## Planner and independent BOM cross-check

The airliner planner wing now uses a higher span/chord ratio and a stiffer
starter skin so the geometry-derived frame model selects it as a lifting
surface with non-root stations and screens inside the nominal yield/buckling
limits. All four planner classes have a real seven-stage engine test in
`examples/vehicles/test_vehicle_planner.py`.

Fastener schedules are checked twice: against the spec-side pattern counts and
independently against the real `assembly_build` output (`assembly-meta.json`
and `bill-of-materials.json`) by rebuilding each checked-in pack in
`test_checked_in_fastener_schedules_match_real_builder_bom`. Counts remain
representative concept data, not an OEM schedule or preload model.

## Joint-mate mounts and gear trunnions (2026-12-30)

Required mates now bind to the resolved joint parent, and joint parents must be
in the same subsystem. The generators add static landing-gear trunnions:
757-200 main-gear wing trunnions and A380-800 body-gear fuselage trunnions and
wing-gear side trunnions. Main/body/wing gear joints now parent to those
mounts instead of the nose wheels. A380-800 main-deck door rows 3-4 and
upper-deck rows 2-3 parent to the aft fuselage barrel where they physically
attach; the forward rows stay on the forward barrel.

Verified on the final 757-200 and A380-800 packs in the 2026-12-31 Gate G6
run (final hashes): default interference passes with 0 overlaps, 0 missing
required mates, 156 / 328 touching pairs, and 140 / 284 unexpected contacts
flagged as warnings. The STEP motion screen passes both with 0 collision pairs
over 155 / 255 samples. These are concept screens, not airworthiness or OEM
data.
