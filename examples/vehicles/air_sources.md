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

## Model self-check results (2026-12-28)

`python3 examples/vehicles/generate_airliners.py` prints two JSON reports and
ends with `SELF-CHECK PASSED`. Current values:

| Metric | 757-200 concept | A380-800 concept |
| --- | ---: | ---: |
| Component types | 184 | 342 |
| Expanded instances | 979 | 2,319 |
| Envelope (L x W x H) | 47.32 x 38.05 x 13.56 m | 72.72 x 79.75 x 24.09 m |
| Analytic bounds (L x W x H) | 47.32 x 38.05 x 13.56 m | 72.72 x 79.75 x 24.09 m |
| Scale ratio (L / W / H) | 1.0 / 1.0 / 1.0 | 1.0 / 1.0 / 1.0 |
| Analytic volume | 58.941 m3 | 212.903 m3 |
| Analytic BOM mass | 88,640.5 kg | 321,021.0 kg |
| Mass budget | 115,680 kg | 575,000 kg |
| Mass margin | 27,039.5 kg | 253,979.0 kg |
| Required subsystems | all 8 present | all 8 present |

Instance counts by subsystem:

| Subsystem | 757 | A380 |
| --- | ---: | ---: |
| fuselage | 90 | 193 |
| wing | 44 | 44 |
| empennage | 21 | 21 |
| propulsion | 22 | 44 |
| landing_gear | 26 | 54 |
| cabin | 715 | 1,875 |
| systems | 31 | 42 |
| payload | 30 | 46 |
| **Total** | **979** | **2,319** |

## What the packs include

- Fuselage: nose/radome shell, constant or double-deck barrel shells, tail
  cone, wing-body and dorsal fairings. Hollow elliptical lofts with explicit
  wall thickness.
- Wings: left and right tapered, swept, dihedral hollow wing panels with NACA
  00xx sections; spars (tubes); rib groups (boxes); ailerons; flaps or flap track
  fairings; wingtip fairings.
- Empennage: left and right horizontal stabilisers, vertical fin, ribs, spars,
  elevators, tip fairing, actuator.
- Propulsion: 2 engines (757) or 4 engines (A380), each with hollow nacelle,
  fan disk, spinner, exhaust nozzle, pylon, thrust-reverser cascades, accessory
  gearbox, engine mounts, and fuel-feed line.
- Landing gear: nose, body, and wing gears as applicable; struts, axles, bogie
  beams, torque links, drag/side braces, doors, and the full wheel count (6 for
  757; 22 for A380). Each wheel is a fused tire, rim, hub, and spoke model.
- Cabin: main/upper window rows, passenger/service/cargo doors, cockpit
  glazing, floor beams, frames, overhead bins, galleys, lavatories, and 200 or
  555 seats. Every seat has a cushion, backrest, and headrest.
- Payload: lower-hold loaded containers, cargo floor beams, barriers, cargo
  doors.
- Systems: avionics racks, air-conditioning packs and ducts, oxygen bottles,
  hydraulic lines, electrical trays, buses and wiring harnesses, flight-control
  actuators, fuel lines, fuel vents, wing fuel-tank bladders, APU shell and
  exhaust, antennas, batteries, and (A380) ram-air inlet.
- Qualification bracket: one `plate` component per pack (`cabin.mounting_plate`,
  `B752-PLT-001` / `A388-PLT-001`) with the fixed phase 2 mounting-plate
  parameters, inside the cabin envelope. It is a real bracket for the
  `qualify-component` plate loop, not a structural aircraft part.
- Hierarchy: every component except one root per subsystem has a `parent` in
  the same subsystem (176 links for 757, 334 for A380; depth 1). The roots are
  the first component of each subsystem. This is a simple two-level assembly
  tree, not a full zone/installation hierarchy.

## Known limits and honest notes

- **Not real aircraft data.** The shapes are generic concept geometry from the
  allowed `box`, `tube`, `rod`, `wheel`, `wing`, `fuselage`, and `nacelle`
  kinds. They are not suitable for aerodynamic, loads, flutter, crash, or
  certification work.
- **Mass is a roll-up, not a weight statement.** The model mass is analytic
  volume x nominal material density x quantity. It excludes fuel and does not
  use OEM material allowables. The A380 result (about 321 t) is in the order of
  a loaded but not full-fuel aircraft; the 757 result (about 88.6 t) is in the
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
- **Only the analytic contract check has run here.** The real CadQuery build,
  independent STEP re-import QA, assembly manifest, and assembly gate are run
  by the parent agent after all packs are integrated. The self-check verifies
  schema fields, exact kind parameters, volume and mass formulas, instance
  budget, required subsystems, envelope bounds, parent hierarchy, and the
  qualification bracket against the contract.
- **The mounting-plate bracket uses steel 1018 nominal** so the existing plate
  qualification loop can analyze it. It contributes about 0.9 kg and does not
  change the envelope. It is not sized for aircraft loads.
