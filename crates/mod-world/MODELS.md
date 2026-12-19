# mod-world: models

This crate mostly connects library crates to the simulation platform. The physics is in
`crates/terrain/MODELS.md`, `crates/vehicle/MODELS.md` and `crates/drone-build/MODELS.md`.
What this crate adds itself:

| What | Method | Simplifications | Checked |
|---|---|---|---|
| Built-in fixture tiles | The two committed terrarium PNGs, decoded with `terrain::decode_terrarium_png`, bilinear between pixel centres (nearest value at the edge of the two tiles). | Zoom 11, about 55 m pixels, Ajax area only. | Equal to `terrain::TerrariumCache` on the same files at four points within 1e-6 m (`tests/scenarios.rs`). |
| Real-data share | Share of the elevation grid points (and of each profile's samples) answered by a GeoTIFF or tile source rather than the fill. | Sampled at grid points only. | 100 % on the fixture area, 0 % away from it. |
| Planning profile | `terrain::profile` + `terrain::curvature::los_clearance` (effective earth radius `k`, first Fresnel zone, 60 % rule). | Bare earth; one sample per about 30 m. | The library's own tests; here only that the outputs are finite and consistent. |
| Mission terrain check | Straight legs between waypoints sampled every 25 m, altitude minus terrain. | Ignores the vehicle's turn and climb dynamics; skips the take-off zone. | Test: a level flight north from the lake shore over rising land is flagged at t = 0 and again in flight. |
| Power from a build, kinematic backend | Build's level-flight power curve at the current airspeed (linear interpolation) + `m g v_climb / drive efficiency`. | Climb term is an upper estimate; no saving in descent. | Hover endurance in the simulation follows the build report: 40 % of a pack lasts 538 s at +20 C, 496 s at 0 C, 338 s at -20 C. |
| Power from a build, point-mass backend | `vehicle::Propulsion` with the build's disk area and an efficiency chosen so that hover draws the build's hover power. | Momentum theory in hover only (see the vehicle crate). | Same test: 541 s, 500 s, 341 s. |
| Battery landing | At `land_at_pct` the backend is replaced by a kinematic vertical descent to the terrain below, carrying the remaining charge. | Starts from rest; no glide, no return home. | Test: the cold vehicle ends within 2 m of the terrain surface. |
| Cold-weather capacity | From `drone_build::evaluate`; an approximation, not fitted to measured pack data (see its MODELS.md section 5). | As stated there. | Not checked independently here. |
