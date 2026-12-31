# Scow: design summary for a naval architect


**New against loop 50:** draft with keels raised is 1.07 m at today's weight and trim, not 0.94; battery vents went under at 67 degrees of heel (moved to the cabin roof in loop 51: 116); cockpit counted as open to the sea changes the righting moment by under 1 kNm; without lift from the cabin the boat rights itself only from 104 degrees; light condition 10,131 kg.

## Status and what is asked

**This is a design study. Nothing may be built from it until a professional naval architect has approved it.** It was worked out by the owner, John Peach, with an AI assistant (Claude), over 50 rounds of calculation and a FreeCAD model. No professional has checked any of it, and no tests have been done.

The naval architect is asked to:

1. Replace the assumed loads, above all the 20 kPa water pressure on the bottom frames, with those of the standard that applies.
2. Check the stability and flooding figures independently.
3. Judge the parts whose margin is below 2, and the details still open.
4. Say which tests and certificates are needed.

The text of ISO 12215 was not used at any point. Pressures come from published class rules for small vessels, partly read in extracts, and from assumptions marked as such.

In this document a **margin** is strength divided by load. The aim was 2 in normal use and 1 in a rare accident. The strengths are mostly assumed values, not test results.

## The boat

A 39 ft plywood scow (a sailing boat with a broad, blunt bow) for a couple: coastal cruising first, possibly the Great Loop, no ocean passages. The construction method is stitch and glue: plywood strips joined at the edges with epoxy and glass.

*Image: General arrangement: side view with sails, view from the port bow, and plan*

| Dimension | Value | Remarks |
| --- | --- | --- |
| Hull length, beam | 11.98 m, 4.74 m | Anchor adds 0.43 m ahead of the bow; swim platform adds 0.95 m astern when folded down |
| Waterline, full load, keels down | 10.4 m long, 3.74 m wide | Waterplane 32.9 m² |
| Weight, full load | 10,519 kg | Ceiling set at 10,600 kg |
| Ballast | 2,000 kg of lead | In the lower part of the two keels |
| Draft, keels down | 2.62 m |  |
| Draft, keels raised | 1.07 m | Rudders swung back; with rudders down 1.53 m |
| Mast top above water | 19.0 m (62.3 ft) | Before aerials; mast lowers on a hinge at the cabin roof |
| Sails | Mainsail 51.9 m², jib 31.2 m² | Three reefs |
| Drives | Two Oceanvolt ServoProp 15 | 48 V, 41 kWh battery, no engine |

**Layout, bow to stern:** anchor locker; bow storage; owner’s cabin with a double bed, two steps down; saloon with inside helm, toilet room, galley to port and sofa to starboard; cockpit with two wheels under a hardtop; swim platform in the transom.

**Ways out:** the aft door, a 0.70 × 0.70 m hatch over the bed, and two windscreen panes that tilt open.

## Structure

Plywood panels on plywood frames and timber stringers carry the hull; the largest single loads come in at the mast foot and the two keel cases. Distances are in metres from the bow. All glue is epoxy.

| Part | Construction |
| --- | --- |
| Bottom | Plywood 18 mm forward of about 9.0 m, 12 mm aft of it |
| Bilge strips | 9 + 9 mm forward, 6 + 6 mm aft of 9.0 m |
| Topsides, side decks, transom, cockpit floor | 12 mm |
| Foredeck, cockpit sides, saloon floor | 9 mm; the saloon floor on bearers 30 × 60 mm every 0.30 m |
| Bottom frames | At 2.40, 3.25, 5.02, 5.39, 7.73, 9.41 and 11.10 m; layers of 12 mm, 12 to 48 mm in all, with a timber edge 45 × 70 mm |
| Full walls | At 4.15 m (step to the owner’s cabin) and 8.29 m (cockpit); bow storage and anchor locker ahead |
| Stringers in the bottom | 60 × 95 mm forward of 4.15 m, 45 × 95 mm to 10.20 m, 45 × 70 mm aft |
| Cabin roof | Two 4 mm plywood skins on 42 mm foam, carried by three timber arches at 5.39, 6.79 and 8.19 m |
| Windows | Acrylic: side panes 15 mm, all others 12 mm |

**Keels.** Two swinging keels stand side by side, each in a case 3.1 m long under the saloon floor. Each fin holds a duplex stainless steel box, 350 × 90 mm. A 100 mm shaft and a hydraulic ram swing the keel. A relief valve opens at 24 kNm, so the keel folds back when it strikes the bottom. The cases cut through the frame at 7.73 m, so the water load between them passes along the inner case walls to the frames at 5.39 and 9.41 m.

**Rig.** The mast is a round carbon tube, 280 mm in diameter with a wall of 5 to 10 mm, without spreaders or backstay. One 14 mm shroud a side goes to the hull at 6.09 m; the forestay is 12 mm. The mast stands on the cabin roof over a post that carries its load to the bottom. An electric winch lowers it.

**Rudders.** Two rudders lean outward on aluminium shafts, 130 × 18 mm tube. The blades kick back when a pin breaks. Each wheel has its own steering cable to its own rudder, and two more cables tie the rudders together.

**Watertight spaces.** The saloon floor is tight, with walls below the floors at 4.15, 6.03, 8.29 and 10.20 m. About 1.2 m³ of foam lies under the saloon floor.

## Weight and stability

With its keels down the boat rights itself from 114°; with them raised, only from 97°. Both figures need the cabin to stay shut.

| Condition | Weight, kg | Righting moment at 18 / 30 / 45 / 60 / 90°, kNm | Rights itself from | Metacentric height, m |
| --- | --- | --- | --- | --- |
| Full load, keels down | 10,519 | 72 / 97 / 114 / 105 / 45 | 114° | 2.37 |
| Full load, keels raised | 10,519 | 61 / 80 / 90 / 76 / 12 | 97° | 2.06 |
| Light (crew, anchors and raft only), keels down | 10,131 | 69 / 94 / 110 / 102 / 44 | 114° | 2.40 |
| Light, keels raised | 10,131 | 59 / 77 / 86 / 73 / 10 | 96° | 2.07 |
| Full load, keels down, no lift counted from the cabin above the deck | 10,519 | 72 / 97 / 114 / 105 / 40 | 104° | 2.37 |

*Image: Righting moment against heel at full load, keels down and raised*

**How it was calculated.** Trim is held fixed while the boat heels. The cabin counts as buoyant, except in the last row. Counting the cockpit as open to the sea changes no value here by more than 1 kNm, because its rim stays dry to 86°. Free surfaces in tanks are left out; the 381 kg of sea water in the keel cases is included.

**Where water gets in, full load.** The deck edge goes under at 44°. An open side window goes under at 78°, the vents of the drive space at about 103°, and the battery vents on the cabin roof at 116°. The aft door and the hatch over the bed stay above the sea up to 120° in this calculation.

**Centre of gravity, full load, keels down:** 6.41 m from the bow and 1.06 m above the lowest point of the hull.

| Group | kg, with 8% growth |
| --- | --- |
| Lead | 2,000 |
| Hull | 1,817 |
| Systems | 1,325 |
| Cabin | 1,276 |
| Keel gear | 996 |
| Deck | 933 |
| Crew, stores and loose gear, no growth added | 762 |
| Mast, rigging, sails | 609 |
| Furniture | 304 |
| Rudders and steering | 250 |
| Deck gear | 247 |
| **Total** | **10,519** |

Plywood is taken at 500 kg/m³. At 610 kg/m³ the boat would be about 350 kg heavier and well over the ceiling.

**Flooding.** With any one watertight space open the boat stays afloat and keeps at least 93% of its righting moment up to 30°. With a hole at a wall, two spaces fill. The water then stands up to 0.45 m above the waterline, which is above the saloon floor (0.35 m). Boards and sills hold it back. In waves the boards at the step need 0.95 m.

## Loads used

Most of the loads that set the sizes are assumptions; these need to be replaced first.

| Load | Value | Basis |
| --- | --- | --- |
| Whole bottom frame, forward; half of it at the stern | 20 kPa | **Assumed**; sets most frame and keel case sizes |
| Bottom panels, forward / aft | 35 / 28 kPa | Germanischer Lloyd rule for yachts up to 24 m, seen only in an extract |
| Slam on a single stringer, forward | 162 kPa | **Assumed** |
| Topsides and transom | 20 kPa; 50 kPa on a small patch | **Assumed**; Bureau Veritas gives 50 to 80 kPa on a patch 0.6 m wide |
| Decks | 11 kPa | Germanischer Lloyd, same extract |
| Cabin front / sides / roof | 9.3 / 4.7 / 4.1 kPa | Croatian Register of Shipping, vessels under 24 m, 2021 |
| Cabin windows | 10 kPa; 20 kPa when thrown on the side | **Assumed** |
| Hull windows | 25 kPa; 50 kPa on a small patch | **Assumed** |
| Boat resting on its roof | 7.4 kPa on the roof | Calculated from the weight |
| Keel tip stuck, boat pushed sideways | 36 kN at the tip, 81 kNm at the hull | Calculated from the greatest righting moment |
| Rig, knocked flat by a gust | Mast foot 123 kN, shroud 43 kN, forestay 40 kN | Calculated from the greatest righting moment |
| Rudder, one doing all the work, hard over at 14 kn | 16.2 kN | Lift coefficient **assumed** |
| Sea from astern on the stern panel | 20 and 28 kPa | **Assumed** |
| Person against a guard rail | 890 N (200 lb) | US rule for small passenger vessels, 46 CFR 177.900 |
| Waves in a life of 30 years | 10.8 million | **Assumed** |

## Strength margins, weakest first

One known case fails: a keel stuck in the bottom while the boat rolls 15° each way. It is handled by a rule in the manual, not by the structure.

**Rare accidents, aim 1**

| Part and case | Margin |
| --- | --- |
| Fin steel, keel stuck and boat rolling ±15° | **0.7** |
| Fin steel, the same at ±10° | 1.1 |
| Topsides beside the saloon, slap of 50 kPa | 1.06 (0.7 at 80 kPa) |
| Fin steel, keel stuck, steady push: buckling / yield | 1.2 / 1.5 |
| Bottom stringers, slam, shear, 8.29 to 9.41 m | 1.2 |
| Arch leg, boat on its roof | 1.5 |
| Stern panel, sea of 28 kPa from astern | 1.6 |
| Shroud, boom crossing without a preventer, 10 m/s | 1.8 |
| Cabin roof, boat on its roof | 1.8 |

**Normal use, aim 2**

| Part and case | Margin |
| --- | --- |
| Winch while raising the mast in a wake | 1.2 |
| Hull windows, hot pane, 50 kPa | 1.8 |
| Bottom frame under the mast | 1.9 |
| Ends of the bilge stringers | 1.9 |
| Mast tube, gust with full sail or third reef | 1.96, accepted by the owner |
| Forestay plates in the bow | 2.0 |
| Slot edges and strap glue at the keel cases | 2.0 |
| Bottom frame at 9.41 m; wall at 8.29 m | 2.0 |
| Saloon floor bearers | 2.0 |
| Rudder shaft | 2.1 |
| Windscreen uprights | 2.1, on an assumed size |
| Link timbers from the keel cases to the frames | 2.1 |
| Forestay wire / shroud wire | 2.6 / 3.0 |

**Repeated loading.** Rounded notches, tapered frame layers and a rudder shaft without a weld at its lower bearing use at most 4% of their life in 30 years; the lengthwise welds of the fins use 26%. The limit set is 50%. A crosswise weld on the fin near the hull, a sharp notch or wet frames would exceed it. The fatigue method is rough: it ranks the details but does not predict a life.

## Power, drives and systems

The boat is all electric: no diesel, no petrol. Range under motor is short, so the sails and the shore plug matter.

| Item | Value |
| --- | --- |
| Battery | 41 kWh, lithium iron phosphate, 48 V, eight packs in two banks; about 33 kWh usable |
| Solar panels | About 2.0 kW, 6 kWh on an average day |
| Use at anchor | 4.5 kWh a day |
| Drives | Two of 12 kW lasting, 15 kW peak, fixed, with propellers of variable pitch |
| Charging under sail | About 1.0 kW at 6 kn, 1.6 kW at 7 kn |
| Range in calm | 56 nm at 4 kn, 31 nm at 5 kn |
| Range into 20 kn of wind and chop | 17 nm at 4 kn |
| Fresh water | 100 L tank and a watermaker |

**Battery safety.** Each bank sits in its own closed box with a gas sensor, an alarm and a 90 mm vent pipe through the toilet room to the cabin roof. The pipe must be gas-tight and insulated, and that room needs its own gas sensor. This follows summaries of ABYC E-13, not the standard itself.

**Lightning and corrosion.** A copper cable runs from the masthead to a copper strip under the hull, 1.55 m × 60 mm. The strip is large enough for salt water only. How it, the aluminium drives and the steel keels affect one another has not been worked out.

**Pumps.** Six small automatic bilge pumps, one large pump with a hose for every space, and a hand pump in the cockpit.

## Operating limits and building rules

These rules are part of the design: some margins hold only if they are kept.

**For the owner’s manual**

- **Keels raised:** reef early and never carry full sail in more than 15 kn of wind. At 30 kn a squall on full sail exceeds the greatest righting moment.
- **Waves over shallow ground:** raise the keels first; a stuck keel can break.
- **Unknown bottom:** no more than 6 kn. A folding keel stops the boat from 6.0 kn, not from more.
- **Drying out:** never on the raised keels; the rams cannot carry the boat. No beach landings.
- **Reefing (proposed):** first reef at 14 kn of wind, second at 18, third at 22. Reef before 30° of heel, because the rudders lose grip at about 35°.
- **Wind behind:** always rig a preventer, the line that keeps the boom from crossing.
- **At sea:** stern panel, side windows and aft door shut; boards in place at the step and the door.
- **Inland rivers in 25 kn of wind:** sail or anchor; the drives are not meant to work against it.
- **Lifting out:** slings only at the marks, 4.15 m and 9.41 m from the bow.

**For the drawings**

- Round every inner corner of a frame notch to 15 mm and taper the ends of frame layers over 100 mm.
- No weld on a rudder shaft within 0.3 m of its lower bearing. No crosswise weld on a fin within 0.3 m of the hull.
- Seal all end grain. Wet frames fail the check on repeated loading.
- Within 1.6 m of the bow the face grain of the bilge and side strips runs up and down, or the plywood breaks when bent.
- Seal every pipe and cable through a watertight wall, and test each space with water before the foam goes in.

## Open questions, in order of safety

The first seven must be answered by a professional before anyone builds.

1. **Bottom pressure.** Is 20 kPa over a whole frame right for this hull and speed? The frames at 7.73 and 9.41 m, the keel cases and their link timbers depend on it.
2. **Stability.** Does the boat meet the category intended, with keels down and with keels raised? 97° with keels raised may be too little for anything but sheltered water.
3. **Openings that flood.** Are the vents of the batteries (116°) and of the drive space (103°) high enough, and may the battery pipes pass through the toilet room?
4. **Mast.** A mast maker must design the carbon laminate, its fittings and holes, and check a halyard pulled sideways.
5. **Batteries.** Gas, venting and fire by the maker’s rules and the full standard, including a sudden burst of gas.
6. **Earthing and corrosion** between copper strip, aluminium drives, stainless keels and carbon mast.
7. **Swinging keels.** Is a margin of 1.2 against buckling acceptable when a keel sticks, given that waves can push it below 1?
8. **Repeated loading.** Real wave loads and tested details instead of assumed ones.
9. **Plywood.** Which grade and weight? Bend a test piece to the radii at the bow, 1.34 m for the side strip and 2.00 m for the bilge.
10. **Drives.** Oceanvolt states a limit of 16 t for a pair. Does it accept the damp space under the cockpit?

**Drawn or detailed incompletely:** pads behind the steering pulleys, bars in the cockpit outlets, tapers of the frame layers, cleats at beam ends, openings in the cutting plan, all furniture. The plates at the arch feet overlap a wall stiffener.

**Never tested or simulated:** the hull shape in waves, resistance, steering, and capsize recovery. Speeds and ranges come from hand formulas.

## Files available

The owner can supply these on request.

| File | Content |
| --- | --- |
| scow51\_keel\_down.FCStd and four more | FreeCAD model: keels down and raised, mast half down, on its rollers and rolled forward |
| scow\_39ft\_ply\_v8.fef | Hull lines for FREE!ship |
| scow\_39ft\_cutting\_plan\_v8m.dxf | Plywood cutting plan: 460 pieces on 162 sheets |
| scow9.py to scow52.py, with their results | All calculations, in Python |
