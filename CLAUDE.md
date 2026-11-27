# UMBRA MECHANICA — JV three-projection shadow sculpture

## 0. Mission and operating instructions

You are Claude Code acting as a principal computational geometry engineer, optical engineer, mechanism designer, and additive-manufacturing engineer. Implement a fully reproducible, physically buildable, parametrically modeled desktop sculpture using Python and CadQuery. This is a real FDM manufacturing project, not a static illustration or a web application.

Build ONE rigid, predominantly black PLA+ shadow-casting sculpture that reveals:
- 0 degrees: JARED, correctly readable left to right.
- +90 degrees: VOGLER, correctly readable left to right.
- A third, optically feasible, mechanically indexed orientation: an actual dark-on-light QR code encoding exactly https://jaredvogler.com.
- A hand-cranked mechanical drive moves the sculpture between these states, with positive dwell/indexing and a synchronized light shutter that hides transitional shadows. The preferred drive is a mathematically generated cam plus gears; use a better mechanism if engineering evidence supports it.
- A stationary small-emitter white LED, a controlled optical path, and a matte screen or wall create the real shadows. No display, digital projector, printed label masquerading as a shadow, or software rendering is allowed as the final effect.

The owner's available material is black PLA+ and 12.7 mm diameter x 3.175 mm thick neodymium disc magnets. Basic wiring, LEDs, battery/USB power, optional NFC tags, commodity bearings, screws and shafts are permitted. The mechanism must not depend on a motor or microcontroller to operate; those can be optional upgrades.

Be creative about geometry and industrial design, but do not compromise optical fidelity, printability, or mechanical reliability. Work autonomously through the phases below; write and run code, generate artifacts, inspect actual results, iterate. Do not stop after writing a plan. Do not pretend a CAD file, image, simulation, or test exists unless it has actually been produced. Do not assert that a single rigid sculpture is feasible until the optical solver verifies it. Preserve failed candidates and explain blockers. Prefer a demonstrated two-word prototype plus a documented QR feasibility failure over a fake three-projection success. Do not silently replace the requested sculpture with separate shadow masks, interchangeable sculptures, or a screen.

## 1. Requirements and priorities

Hard requirements:
1. Exact uppercase words JARED and VOGLER at output yaw 0 and +90 degrees, using a consistent legible bold typeface, projected in the correct reading orientation.
2. Third state must decode to exactly https://jaredvogler.com using a real QR decoder on the rendered or physically photographed shadow, not by reading source data.
3. One rigid shadow-casting body, mechanically retained on a turntable. It may be assembled from printable subparts if they become one rigid body and do not change relative positions during operation.
4. A physical hand crank and mechanically driven output, stable dwell at each state, synchronized mechanical shutter during transitions. Manual rotation of the sculpture alone is not the primary solution.
5. Black PLA+ printed structure and mechanism; small commodity hardware is acceptable.
6. Deliver source CAD, printable meshes, assembly, instructions, bill of materials, simulation evidence, test results, and a clear readiness status.

Priority order: optical feasibility and scan robustness; legibility; structural integrity and safety; mechanical repeatability; visual quality; compactness and cost. QR-critical geometry must not be smoothed or altered without revalidation.

Design targets (adjust with evidence, not hard limits):
- Sculpture envelope starting around 100 x 100 x 100 mm; allow wider or taller geometry if optical optimization requires it.
- Mechanism base starting at 160 mm diameter or 160 x 160 mm; height 35–60 mm excluding light and screen. Prefer a compact desktop footprint; allow modular base pieces.
- Initial configurable build envelope 180 x 180 x 180 mm; document any parts that require a larger bed and provide a split alternative.
- Projected text width 150–300 mm; QR active area roughly 80–140 mm if compatible with optical layout; independent framing/scale for each target is allowed but the actual shared hardware geometry must be respected.
- 0.4 mm nozzle, 0.16–0.20 mm layers, 0.42–0.48 mm extrusion width as starting settings.
- Minimum load-bearing walls 1.6–2.4 mm, optical ligaments initially 1.2 mm or greater; thinner features only if coupon-proven.
- All dimensions are mm, angles in degrees at user-facing interfaces and radians internally where appropriate.
- No dependence on proprietary software, cloud APIs, or an external CAD application for generation. Python scripts must regenerate the design.

## 2. Critical optical feasibility — do this BEFORE the mechanism

### 2.1 Coordinate system and physical optics
Define a right-handed coordinate system with vertical Z and turntable rotation about Z. Define 0 degrees as the actual sculpture alignment producing JARED. Define the sign of positive yaw and screen image axes. Explicitly transform each object pose into the fixed source/screen frame. Include source center, source emitting area, screen plane, sculpture center, offsets, and distance parameters in a config. Use a perspective point-source model first, then sample a finite emitter to estimate penumbra. A small emitter, aperture and lens are different optical systems: model whichever is actually selected. Avoid arbitrary screen scaling that hides physical conflicts.

IMPORTANT: For collimated light, yaw 180 is the same set of parallel rays as yaw 0 in reverse, so its silhouette is a mirror rather than a freely independent target. With a finite point source the relationship changes but an opposing view is not automatically independent. Do not hard-code 180 as the QR state. Start with yaw 135 as a candidate, then sweep other distinct directions and optimize the angle. A third horizontal view can be highly constrained by the two word silhouettes. Do not claim feasibility merely because a visual hull can be generated. If same-axis yaw is infeasible, test a QR state with a mechanically tilted rigid sculpture or a second fixed light direction with different elevation and a linked shutter. Preserve 0 and +90 yaw for the name states. A tilt-axis alternative must remain one rigid sculpture and be justified by simulations, not assumed.

### 2.2 Generate real target masks
Generate high-resolution binary masks using Pillow or vector glyph outlines with a redistributable bold sans-serif font (record source/license). Compare several font weights, spacings, offsets and aspect ratios; preserve exact text. Consider stencil-like modifications only when needed for structural connectivity. Align vertical extents intelligently: independent horizontal silhouettes share Z rows under orthographic projection, so row coverage can strongly constrain feasibility. Make QR via a standard QR library using the exact HTTPS URL. Evaluate QR versions, encoding and error correction levels, and all mask patterns as appropriate; choose the simplest valid symbol whose geometry is robust, not blindly the highest ECC level. Preserve the 4-module quiet zone on all sides. Generate canonical PNG/SVG and decode immediately as a baseline. The quiet zone must remain actually illuminated in the final physical geometry, not merely white in a reference file. Never replace QR finder/timing/alignment patterns with decoration.

Save assets/targets/jared.png, vogler.png, qr.png, qr.svg, and metadata recording font, masks, dimensions, payload, QR version, ECC, mask pattern and coordinate mappings.

### 2.3 Implement a reproducible multi-view inverse solver
Use NumPy/SciPy, optionally OR-Tools or scipy.optimize.milp, and OpenCV; select scalable sparse implementations. CadQuery is the final parametric CAD engine, not the only numerical tool. Use a coarse-to-fine voxel grid with a configurable budget; begin approximately 2 mm then refine towards 0.6–1.2 mm where necessary. Align resolution with physical QR-module size and nozzle capability.

For target view i and screen pixel/ray r, precompute the voxels intersected by that ray (or equivalent calibrated forward map).
- Define binary occupancy x_v for each voxel.
- Every ray that must stay bright excludes any opaque voxel along its path (allow explicitly reported tolerances only in soft text edge bands, never quietly violate QR quiet zone).
- Every ray required to be dark must hit at least one selected occupied voxel.
- Build the maximal allowable visual hull by intersecting the back-projected silhouettes. Reproject it and measure dark-ray coverage; if a required dark ray has no allowable voxel, the exact target combination is infeasible on this grid/configuration.
- Report infeasible rays by view and by QR module, not just a combined loss. Repeat at higher resolution before declaring a true geometric conflict. Bound memory and runtime; record seed/config/solver status.
- For viable hulls, solve a set-cover / constrained occupancy optimization selecting sufficient opaque material with objectives for connectivity, support, minimum feature size, mass, silhouette fidelity and robustness. Consider graph-based connectors, mixed integer optimization, greedy coverage followed by local search, or topology optimization. Hard QR structure and bright rays outrank aesthetics.
- Test every connector, support, base stem, dovetail, fastener and smoothing operation against every projection. Add no structural bridges through critical bright QR rays. If exact 3D connectivity is infeasible, use rigidly assembled components supported below the illuminated region or explore a physically clear support only if explicitly labeled as an optional non-PLA material departure. Do not rely on floating voxels.
- Optimize pose variables, target offsets/scales, font and spacing, QR mask/ECC/version, sculpture aspect ratio, optical distances and candidate yaw. Start at 135 degrees; sweep nonredundant yaw directions e.g. 15–165 degrees excluding 0/90 and near-degenerate directions. Test elevated QR rays or tilt only if needed. Record the full Pareto tradeoff and why the chosen design won.

For finite source simulation cast multiple rays over the emitter aperture with distances and intensity weighting, estimate edge blur, and render grayscale intensities. Include background/ambient illumination and plausible camera perspective. Add angle perturbations, source/screen misalignment, shrinkage, and manufacturing offsets. Do not mistake the ideal binary mask for an optical rendering.

### 2.4 Gates and alternatives
Gate A: 0/90 name-only rigid body generates both readable shadows with good connectivity. Produce the smallest useful prototype and report metrics.
Gate B: QR-only optical coupon projects a code that decodes in simulation across reasonable perturbations; supply a real printed bench test procedure.
Gate C: integrated three-state sculpture, actual generated geometry, all three projections pass nominal digital tests and robustness thresholds. Only after this gate freeze the output angles and build final cam.
If Gate C fails: investigate alternative targets/layouts, then independently oriented QR illumination or a tilt cam. An alternative that changes the rigid geometry during operation is NOT compliant. A shared enclosure with multiple masks is NOT compliant. If no compliant candidate works, report exact evidence, provide best two-view printable proof of concept and experimental QR assets, and do not label it production-ready.

## 3. Mechanical architecture

Preferred architecture: hand crank -> one-revolution motion-program cam -> follower/rack -> sector pinion/turntable, plus a separate coaxial shutter cam. The output must be mechanically driven both forward and back (a captured groove/positive return follower or other demonstrated return system, not an unreliable spring assumption). Design alternative geared indexer if this is more compact/reliable.

### 3.1 Motion law
Use the QR output yaw theta_q selected by the optical solver, not a fixed number. Initial illustrative sequence for theta_q = 135 degrees:
- Input crank 0–40 degrees: output dwell at 0 (JARED).
- 40–110: smooth transition 0 to 90.
- 110–150: dwell at 90 (VOGLER).
- 150–215: smooth transition 90 to theta_q.
- 215–270: dwell at theta_q (QR).
- 270–340: smooth return theta_q to 0.
- 340–360: dwell at 0 and wrap seamlessly.
A user can stop cranking at any dwell as long as necessary to scan QR. Adjust timing and gear ratio to reduce pressure angle/torque and fit package. Use cycloidal or quintic smoothstep s(u)=10u^3-15u^4+6u^5 for smooth velocity/acceleration boundary conditions. Compute output angle, derivatives, velocities and acceleration analytically or numerically and plot. An input revolution represents a complete exhibition cycle; if this is impractical, use multi-turn gear reduction and document it. Reverse operation should be safe or physically prevented and marked.

### 3.2 Cam design
Evaluate a captured radial face cam with translating follower, or a barrel cam, comparing package and fabrication. Derive follower displacement from output rotation: for rack/pinion pitch radius R, travel = R * delta_theta_rad. Include rack gearing and any reduction in the calculation. Generate cam centerline from inverse kinematics in the rotating cam frame; do not simply use arbitrary radial waveform without accounting for follower placement. Generate groove via swept roller envelope with tool/roller radius and clearances. Use a replaceable metal pin/roller or small commodity bearing where practical. Evaluate pressure angle, curvature radius, undercut, groove self-intersection, minimum material between adjacent track segments, follower travel, forces and binding. Target pressure angle below ~30 degrees during powered travel, justify deviations. If infeasible, change cam size, motion allocation, gear ratio, or mechanism. Constrain follower against rotation and lift, include positive axial retention. Build a visible cutaway or inspection windows without exposing dangerous pinch points during normal use.

### 3.3 Gears, turntable and indexing
Use real involute spur gear geometry (e.g. validated CadQuery gear library or generated involute profiles) with configurable tooth count, module, pressure angle, backlash, face width and shaft dimensions. Start with module 1.25–2 mm and 20-degree pressure angle, avoiding undercut for low tooth counts or using corrected profiles. Set shaft center distances analytically. Rack and pinion must match module and pressure angle. Do not use rectangles as fake gears. Check mesh at multiple angular samples. Allow backlash compensation at dwell with detents, mechanical stops or preload. Support turntable on a central bearing plus a broad thrust surface or distributed rollers. Avoid cantilevered fragile printed shafts. Prefer 608 bearings (8 x 22 x 7 mm) or suitable small bearings if useful; design printable bushing alternative. Allow disassembly for service.
Integrate 12.7 x 3.175 mm neodymium magnets in stationary/rotating structures as detents. Target only three useful states, not equal 90-degree detents when QR is at another angle. Initial pockets 12.9–13.1 mm diameter and 3.3–3.5 mm deep; validate with calibration coupons. Use captive mechanically retained caps or an enclosed screw-fastened cover, not friction or glue alone. Specify polarities and orientation. Ensure detent torque does not overload the cam or cause skipping. Avoid redundant hard constraints that jam the mechanism. Separate NFC from magnets, consider ferrite-backed tags and verify with a phone.
Add engraved angle marks, JARED/VOGLER/QR state indicators outside the optical path, and keyed datum features so the sculpture cannot be installed at an unintended yaw.

### 3.4 Mechanical light shutter
A second cam on the common input shaft controls a small opaque flag or iris between LED and sculpture. Close fully BEFORE each transition; open only AFTER output settles and alignment is within tolerance. Keep a guard interval on either side. The shutter must remain open indefinitely when crank is stopped at a dwell. Model clear/open and blocked envelopes and quantify stray rays. Use a positive return or spring with known operating range and mechanical retention. Prevent shutter material from contacting hot LED components. If an opaque flag would overheat, use appropriately rated material/shield or an optional cam-actuated microswitch in the low-voltage LED circuit instead; still mechanically synchronize the gating. Do not label the microswitch version a physical optical shutter.

### 3.5 Kinematic and load verification
Implement a motion simulator sampling input at <=1 degree intervals, with finer sampling near transitions and potential collisions. Verify angular trajectories, follower engagement, rack travel, gear meshes, shutter timing, minimum clearances, assembly constraints and interference of all moving parts. Include backlash/tolerance sensitivity and estimate hand torque under plausible friction and detent loads. Account for actual sculpture mass/inertia from CAD. Report assumptions and analytical bounds, not fictitious force simulations. Aim for output repeatability of +/-0.5 degrees initially and tighten to the optical solver's measured permissible window. Design hard stops and safe crank ergonomics. No unguarded finger-accessible gear pinch points in final operating configuration.

## 4. Optics and electrical hardware

Use a low-voltage white LED with a small emitting die and adjustable, matte-black baffle/aperture. Prefer a readily available LED module with current limiting or a properly specified driver. A large COB may cause blurred edges; quantify finite-source penumbra and brightness before choosing. Starting bench geometry: source 150–300 mm upstream of sculpture, screen 150–400 mm downstream; these are test ranges, not frozen dimensions. For a point source, magnification is approximately source-to-screen/source-to-object at the relevant plane; account for depth-dependent distortion. Estimate penumbra from emitter size and geometry, then verify via simulation and physical test.

Provide a fold-out or modular adjustable LED arm with distance, height and pitch adjustment, lock screws and scale marks. Design optional matte white card holder/screen (paper/card is allowed; no need for white filament). Keep base, arm, wires and shutter out of active projection rays. Support actual LED heat sinking and ventilation; do not place a high-power LED directly against PLA. Specify low-voltage USB 5 V supply or a protected commercially enclosed battery pack, correct LED current regulation, wire gauge, switch, polarity, strain relief and connectors. No exposed laser needed. No direct charging of bare lithium cells or improvised battery management. Optional NFC tag opens the exact website independently; it must be labeled as backup and never counted as QR success. Optional Hall sensor/stepper upgrade is separate from base manual mechanism.

## 5. CadQuery manufacturing implementation

Use parametric Python files, not manually authored STL-only geometry. Implement robust shape validity checks and exception reporting. Where the optical volume is too complex for a practical BREP, use a validated voxel-to-mesh pipeline (marching cubes or watertight surface extraction), retain its exact provenance, and build mounting, support, turntable and mechanism in CadQuery. Try contiguous voxel run merging, optimized extrusions or regularized solids to reduce Boolean overhead. Do not force millions of individual cube Boolean operations or claim a mesh is an editable STEP solid. Explicitly distinguish BREP and mesh deliverables. Preserve optical silhouette after decimation, smoothing or hole filling by rerendering every exported artifact. If optical sculpture is mesh-only, deliver STEP for all compatible mechanical parts and a documented editable generation pipeline for the optical body.

Design separated printable parts: optical sculpture or keyed rigid modules, mounting stem, turntable, base shell and cover, cam disc or barrel, follower, guides, rack, pinion, other gears, crank arm/handle, shafts/bushings, magnet retainer caps, shutter, shutter cam/follower, LED arm/baffle, guards and optional screen stand. Add fillets where mechanically helpful without compromising optical edges. Print parts so critical strength follows layer direction. Avoid unnecessary supports inside intricate optical channels. If unavoidable, segment the sculpture into keyed subassemblies with accessible support removal and mechanically locked alignment. Re-simulate the assembled seams and joints.

FDM calibration: generate a small coupon set covering 0.15/0.20/0.25/0.30/0.35 mm per-side running clearances, bearing bores, magnet cavities, shaft fits, rack tooth engagement, minimum optical struts, and a QR module edge test. Use coupon results to update config, not hard-coded fit assumptions. Design for typical PLA creep and brittle cross-layer failure: avoid permanent high-strain snap fits; prefer retained fasteners and replaceable wear parts. Specify orientation, perimeter count, layer height, supports, brim, infill, and any postprocessing per part. Keep grease off optical surfaces. Avoid trapped inaccessible magnets. List parts that need nonprinted pins/screws or heat-set inserts; do not require heat inserts if ordinary nuts work.

## 6. Repository structure and reproducibility

Create (adapt if a better structure is justified):
```
README.md
CLAUDE.md
pyproject.toml
environment.yml                 # or reproducible alternative, pin verified versions
configs/default.yaml
configs/prototype_name_only.yaml
configs/prototype_qr.yaml
assets/targets/
src/umbra/
  config.py
  targets.py
  optics.py
  solver.py
  connectivity.py
  mesh.py
  cad/
    sculpture.py
    gears.py
    cam.py
    turntable.py
    shutter.py
    base.py
    lighting.py
    calibration.py
    assembly.py
  simulate.py
  validate.py
  cli.py
tests/
scripts/
docs/
  engineering_spec.md
  feasibility_report.md
  optical_calibration.md
  assembly.md
  print_settings.md
  wiring.md
  bill_of_materials.csv
  test_plan.md
  design_decisions.md
  limitations.md
outputs/
  prototypes/
  production/
  step/
  stl/
  3mf/                         # if generation is supported and valid
  renders/
  projections/
  motion/
  validation/
```
Pin versions actually installed and tested; verify CadQuery/OCP APIs against the installed environment. Provide single-command CLI entry points (names may be adapted but document actual commands):
- python -m umbra.cli targets --config configs/default.yaml
- python -m umbra.cli solve --config configs/default.yaml --stage name-only
- python -m umbra.cli solve --config configs/default.yaml --stage qr-only
- python -m umbra.cli solve --config configs/default.yaml --stage integrated
- python -m umbra.cli build --config configs/default.yaml
- python -m umbra.cli simulate --config configs/default.yaml
- python -m umbra.cli validate --config configs/default.yaml
- pytest -q

Use deterministic seeds and artifact manifests with config hash, code revision, units, dimensions, status and checksum. Cache expensive solver intermediates, avoid committing multi-GB voxel arrays or virtual environments. Generated printable files of reasonable size should be retained in repo or documented as reproducible releases; respect repository file-size limits. Provide exact commands for regeneration. No API credentials or paid cloud service required.

## 7. Test requirements and objective acceptance

Implement automated tests before calling anything complete:
- Canonical QR generation and decoding; exact URL assertion. Verify real decoder output for simulated exported geometry using OpenCV and ideally a second independent decoder (e.g. ZXing binding if available). Never pass a reference bitmap to the decoder in the final projection test.
- Known geometry optical forward-projection unit tests; sign and mirrored-text tests; finite emitter and screen perspective tests.
- Feasibility reporting with uncovered rays, per-view intersection-over-union (IoU), bright-ray contamination, QR module error maps and connectivity.
- Target nominal text silhouette IoU >=0.90 and clear human legibility; aim higher. No flipped or missing letters. OCR as supplementary evidence, not sole truth.
- QR must decode nominally in rendered images derived from final exported sculpture with supports/mounts included. Test a documented perturbation suite (starting +/-0.5 and +/-1 degree pose, plausible source alignment shifts, blur, intensity, camera perspective and print feature offset). Aim for >=95% decode rate over the defined operating envelope, but report actual results and each failure, not invented pass percentages. If the envelope is narrower than mechanism repeatability, redesign.
- Evaluate four-module illuminated quiet zone, finder/timing patterns and module contrast. Include full projection images for all nominal and stressed states.
- All STL meshes watertight, consistently oriented, no self-intersections where testable, correct units and dimensions, no unintended disconnected solids. Validate final optical mesh not just the solver voxel grid. CadQuery solids valid and STEP exports round-trip where applicable.
- Kinematic cycle and shutter test as in section 3. Verify exact 0/+90/theta_q dwell angles within measured tolerance. No unintended clashes, rack disengagement, cam groove undercut or unsupported transitions.
- Slicer readiness: if a supported slicer is installed, produce or inspect slices and estimate material/time from actual results; otherwise mark as not sliced and include instructions. Do not invent a slicer estimate. Provide print plate layout and maximum part envelope.
- Physical test plan: print fit coupon; assemble name-only optical prototype; photograph shadows; decode QR-only coupon with multiple phones; then integrated body. Measure actual LED distance, emitter type, angle, projection size and repeatability. Cycle crank >=100 times as initial wear screen and inspect for cracks, magnet loosening, binding and backlash. Perform physical QR scan attempts at each dwell after multiple cycles; record actual success counts, not simulated claims. No physical tests can be marked complete unless actually performed by the user or available hardware.

Deliver a validation.json or equivalent machine-readable report with each requirement tagged PASS, FAIL, NOT_RUN or PHYSICAL_TEST_REQUIRED, actual metrics, and artifact references. Release status must explicitly distinguish conceptual, simulated, print-ready geometry, and physically validated. A simulation pass is not a physical pass.

## 8. Visual presentation and deliverables

Make the design look intentional in monochrome: compact industrial/scientific instrument, visible carefully arranged mechanism, matte black surfaces, engraved UMBRA or JV branding outside the shadow path, refined knurled crank, no decorative clutter. Use structural geometry and shadows, not color. Provide a dimensioned assembly and exploded view with numbered parts, a top-view optical layout, a cutaway showing cam/gear engagement, a crank timing chart, and orthographic views of the sculpture. Generate actual rendered images of the final CAD/mesh in all three states and a short GIF/MP4 motion preview if rendering tools are available. Simulation images must come from actual geometry and distinguish projected shadows from ordinary render lighting. If no rendering engine is available, use honest geometry-derived plots and state limitations.

For each manufacturing part include filename, quantity, material, dimensions, orientation, support requirements, fasteners and mating tolerances. Include full assembly and teardown sequence, magnet polarity diagram, wire routing, optical setup and alignment procedure, calibration checklist, QR scan troubleshooting, and maintenance notes. Supply BOM with quantity, component specification, alternatives and estimated prices clearly labeled as estimates if not verified. No requirement to buy unspecified expensive hardware.

## 9. Execution phases (perform, do not merely restate)

Phase 0: Inspect repo; preserve existing work. Set up environment, tests, config and decision log.
Phase 1: Implement targets and ray engine; validate simple known primitives; solve and export name-only proof.
Phase 2: QR-only optical coupon, finite-emitter analysis and decode suite.
Phase 3: Multi-view search and feasibility gates; connected rigid sculpture; freeze actual optical coordinates and angles only on success.
Phase 4: Generate cam/gear/shutter and base around verified optical requirements; if optical gate fails, create modular test mechanism only, not falsely final gearing. Optimize geometry, simulate motion, test fits and safety.
Phase 5: Assemble CAD/mesh, reproject from final exports including mounts and guards; iterate. Generate calibration coupons, print profiles, BOM, renders and documentation.
Phase 6: Run all automated tests; publish artifacts and explicit blockers; provide physical validation instructions. Commit coherent phases locally with useful messages; do not overwrite unrelated files, force-push, or claim a remote push unless actually performed and authorized.

At each phase maintain a concise engineering log: hypothesis, measured result, failure modes, decisions, and next action. Use subagents where helpful but independently integrate and verify their outputs. If an environmental dependency cannot be installed, provide a reproducible setup command and continue on independent work rather than fabricating results. The final response should summarize actual completed assets, measured performance, how to print/assemble, unresolved risks and the exact next physical test.

The measure of success is not a visually plausible render. It is a real, mechanically indexed, manufacturable rigid sculpture whose three actual projected shadows can be independently verified.
