# Keyfob Metal Jacket (Faraday Cage)

A Faraday cage/sleeve measured off a lidar scan of a car keyfob. It is a closed rectangular
box open at one end, with fingers to secure the fob in a slip fit. The trapezoidal end with
the key-ring slot sticks out 16 mm, so you can grab it and pull the fob out.

![Finished jacket with the keyfob](media/preview.png)

Folding animation: [`media/keyfob_jacket_fold.mp4`](media/keyfob_jacket_fold.mp4)

## Repository Layout

```
scan/keyfob.stl            lidar scan of the fob (input, mm)
src/jacket/make_jacket.py  parametric generator: measures the scan, builds the flat pattern,
                           shop drawing, fit check and fold kinematics (plain Python)
src/blender/blender_fold.py  Blender: folding animation, folded STL exports
src/freecad/make_fcstd.py    FreeCAD: flat-pattern solid + folded model document
src/analysis/              tab/slot alignment check, CalculiX clamp FEA, tab hand calcs
fabrication/               files to send to the laser and the press-brake shop
models/                    3D models: blender/, freecad/, stl/
analysis/                  check results (JSON) and plots
media/                     animation and images
build/                     intermediates (git-ignored, regenerated)
build.sh                   rebuilds everything
```

## Fabrication Files (`fabrication/`)

| File | Use |
|---|---|
| `keyfob_jacket_CUT.svg` / `keyfob_jacket_CUT.dxf` | **Laser cut file.** Cut contours only, mm, 1:1. Import into xTool Creative Space. |
| `keyfob_jacket_MARK.svg` | Optional: 2 mm tick marks at each end of every bend line. Give them a light fiber *mark* (not a cut) on the same face, so the brake operator can line up the bends. |
| `keyfob_jacket_FLAT.dxf` | Full flat pattern with the CUT, BEND_UP, BEND_DOWN, MARK and NOTES layers. Send this to the press-brake shop. |
| `keyfob_jacket_DRAWING.pdf` | 1:1 shop drawing with the bend table, bend sequence and notes. Print it at 100 % and check the 50 mm bar. |
| `jacket_report.json` | Every derived dimension and the fit-check numbers. |

## Models (`models/`)

| File | Use |
|---|---|
| `freecad/keyfob_jacket.FCStd` | FreeCAD: flat-pattern solid, bend lines, folded jacket and the fob in place. |
| `blender/keyfob_jacket_fold.blend` | Blender folding animation. Open it and press Space. |
| `stl/jacket_folded.stl`, `stl/fob_in_jacket.stl` | Folded jacket and the positioned fob, for fit checks or 3D printing a mock-up. |

![Shop drawing](media/drawing.png)

## Design Summary

* **Material:** 0.50 mm 304 stainless, 2B finish, annealed.
* **Bends:** inside radius R 0.5, K 0.42, so BA90 = 1.115 and BD90 = 0.885.
* **Fob, from the scan:** 66.03 × 36.17 × 14.26 mm.
* **Cavity:** 36.47 W × 14.56 T × 50.30 L. That is 0.15 mm per side across the width and thickness, and 0.3 mm at the closed end.
* **Blank:** 72.5 × 115.4 mm, 5,837 mm². That is 24 % less metal than the first (double-floor) design, and three blanks fit across the F2 Ultra's 220 mm field.

How it goes together (cross-shaped blank, inside face up as drawn):

* **Top panel** (button side, with the thumb notch) sits in the middle. **Side walls** fold up from its left and right edges (B3, B4).
* **Closed end:** the end flap folds down from the top (B5) over two **corner ears** (EA, EB), which fold inward from the side walls. The ears fit into the fob's rounded corners and don't touch it (checked against the scan).
* **Floor:** a single panel, opposite the thumb notch, hinged on the end flap (B6). The side-wall edges sit on its inside face.
* **Floor lock:** one 6 mm tab in the middle of each side-wall edge (TA, TB) passes straight through a 6.80 × 0.80 mm slot in the floor, then is clinched 90° inward, flat under the floor (2 mm leg).
  * The slots have 0.40 mm play at each end, because the floor swings in on an arc. The B6 hinge locates the floor along the length, so this play costs no stiffness.
  * Across the tab the clearance is 0.25 mm on the inner side and 0.05 mm on the outer side. The spring fingers push the walls onto the tight outer edge, so the laser-cut slot sets the wall spacing at the floor.
  * The tab tips have 0.8 mm × 45° lead-in chamfers.
  * Around each slot the floor edge has a local **boss** that leaves a 1.25 mm strip of metal outside the slot. Each boss is 1.35 mm proud, with 45° ramps at both ends so it doesn't snag.
* **Retention:** two lanced spring fingers, one in each side wall at the fob's widest point. Each is set about 2° inward, so the tip sits 0.35 mm in and grips with about 0.2 mm of preload per side. Bend them more or less to tune the pull-out force. They have Ø1 mm stress-relief holes at the roots.
* **Thumb notch:** R 6.5 in the top panel (the button side) at the open end. It stays about 1 mm clear of the small top button.
* **Bend reliefs:** at least 0.5 mm wide, running 0.5 mm past the bend tangents, with rounded ends. Every outside corner is rounded to R 0.3.

## Bend Sequence (shop)

1. **B3, B4:** side walls 90° up on the brake. This makes a U-channel.
2. **EA, EB:** fold the corner ears 90° inward with pliers or a hand seamer.
3. **B5:** fold the end flap 90° over the ears, on the brake with a punch segment no wider than 35 mm (it has to fit between the walls).
4. Slide the **mandrel** in from the open end: a 36.45 × 14.54 mm bar with R0.5 corners, at least 60 mm long. Its end face squares the end flap, and it holds the tight inside size.
5. **B6:** close the floor 90° over the mandrel in a vise. The tabs enter the slots near the end of the swing. If a tab sits on the slot edge, nudge that wall outward; never force it inward against the mandrel.
6. **TA, TB:** clinch each tab 90° inward, flat against the floor, with pliers or a flat punch.
7. **Spring fingers:** set them about 0.35 mm inward. Test the fit.

A closed box's last bend can't be finished on a press brake, because the punch would be trapped inside. That is why the floor closes over the mandrel, which is standard practice for small closed sleeves.

## Engineering Checks (`analysis/`)

Run them with `./build.sh --analysis`. The scripts are in `src/analysis/`.

**Tab and slot alignment** (`tab_alignment.json`, `tab_insertion.png`). This folds the real flat pattern with the animation kinematics and checks each tab against its slot:
* Final position: 0.40 mm clearance at each end of the slot, and about 0.2 mm inner / 0.1 mm outer across the tab.
* Insertion: while the floor swings closed, there is at least 0.38 mm of clearance at the tightest point (about 85°).
* Tolerances: a Monte Carlo run with typical shop errors (3σ: bend location ±0.15, bend angle ±1.5°, plus laser and K-factor error). The tabs drop straight in about 83 % of the time, and always go in if you nudge a wall outward by up to 0.3 mm.

**Hard hand clamp at the open end** (`fea_results.json`, `tab_strength.json`, `fea_*.png`). This is a CalculiX shell model of the folded jacket:
* 100 N on each of two 12 × 12 mm jaw pads, 6 mm in from the opening.
* The tabs are modelled as joints, and the wall edges as compression-only contact on the floor.
* The jacket is empty, which is the worst case.

| Load case | Empty jacket first yields at | Lands on the fob at | Tab joint first yields at |
|---|---|---|---|
| Squeeze the faces | 29 N | 4.8 N | 215 N |
| Squeeze the sides | 13 N | 8.1 N | 553 N |
| Racking (jaws slide sideways) | 12 N | 5.7 N | 79 N |
| Lengthwise shear (jaws slide along the length) | 18 N | n/a | 160 N |

* **With the fob inside**, which is how it's used, the jacket lands on the fob after 5–8 N. At that point every stress is at most about 130 MPa, below the 205 MPa yield of annealed 304. A hard pinch, roughly 50–110 N for an adult, then goes into the fob.
* **The tabs are not the weak link.**
  * Each tab root yields at about 205 N.
  * The 1.25 mm strip of metal outside each slot yields at about 47 N per tab. The original 0.75 mm strip yielded at 17 N.
  * Even on an empty jacket, the 0.5 mm panels yield before the tab joint does. An empty jacket squeezed hard will dent, as any 0.5 mm sleeve would.
* **Corner ears:** tied fully to the end flap, they would stiffen racking at the opening by about 30 % and lengthwise shear by about 5×. As built they only press against the flap, so their real effect lies between those two cases. Lengthwise shear is mainly carried by the end flap (B5/B6).
* **Limits of the model:** linear elastic, with sharp corners and square cutouts at the spring fingers. The peak stresses are therefore conservative.

## Cutting on the xTool F2 Ultra

The F2 Ultra's 60 W MOPA fiber laser can cut thin stainless. Expect 0.5 mm to need many
slow passes. Before cutting the part:

* Run a test cut on scrap 0.5 mm 304 first.
* If it won't cut through cleanly, use **0.4 mm 304**: set `t=0.40, R=0.40` in `src/jacket/make_jacket.py` and rebuild. Every dimension updates.
* Cut with the **inside face up**, as drawn. The dross then ends up on the outside face, where it is easy to deburr, and the smoother entry edge is on the inside where the fob slides.
* Hold the sheet flat and let it cool between passes so heat doesn't warp it. Microjoints (tabs) help stop the part moving on the last pass.
* Kerf is not compensated in the file. On a fiber laser it is about 0.03 mm, which is small next to the 0.15 mm clearance.
* **Calibrate K:** cut a 20 × 40 mm strip, have the shop bend it at 20 mm, and measure both legs. Then change `K` and rebuild. This is the single biggest factor in how well the fit comes out.

## Rebuild

Requirements:
* [FreeCAD](https://www.freecad.org) 1.x. Its bundled Python already has numpy, scipy, shapely and matplotlib.
* [Blender](https://www.blender.org) 4.2 or newer (built with 5.3).

```sh
./build.sh                    # fabrication files, drawing, Blender + FreeCAD models
./build.sh --render           # ... plus the MP4 (takes a few minutes)
./build.sh --render --stills  # ... plus preview stills
./build.sh --analysis         # ... plus the alignment check and clamp FEA (~10 min)
./build.sh --preview          # only the drawing, into build/preview (for design reviews)
```

The defaults are the macOS app paths. On other systems, point the script at your
installs with `FREECAD_BIN=/path/to/freecad/bin BLENDER=/path/to/blender ./build.sh`.
`src/jacket/make_jacket.py` also runs on any Python 3.10+ that has `numpy scipy
shapely>=2.1 matplotlib` installed.

All parameters (clearances, cover length, material, tab sizes) are at the top of
`src/jacket/make_jacket.py`. To fit a different fob, replace `scan/keyfob.stl` (binary STL, mm)
and rebuild.


## Agent Instructions

Model: Opus 5.5

Prompt:
```markdown
You are a CAD designer. Follow best manufacturing processes for a metal sheet templating.

I scanned a small physical object with a lidar scanner and I want to create a simple metal jacket for this object. The object is a keyfob for a major car company. The keybob is mostly rectangular with a trapezoidal end that has a cavity. The trapezoidal end should be the end that slides out of the jacket. The CAD model I want is a flat template that can be sent to a laser cutter. I want the jacket to fold into a rectangular box that should have tight tolerance to allow a snug fit for the keyfob, but allow the keyfob to be pulled out. The CAD model is very accurate. It would be nice if there is a way to animate the folding process. I have FreeCAD and Blender installed.

The keybob stl is @keyfob.stl

Ask me any questions if you want any clarification
```
Runtime: 30 minutes @130k tokens

Notes: It asked me questions about material choice. I also provided the tooling machine I will use ([xTool F2 Ultra](https://www.xtool.com/pages/xtool-f2-ultra-60w-mopa-40w-diode-dual-laser-engraver))