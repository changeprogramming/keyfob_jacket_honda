# Keyfob metal jacket

A sheet-metal sleeve made from a lidar scan of a car keyfob. It is a closed rectangular
box open at one end. The trapezoidal end with the key-ring slot sticks out 16 mm, so you
can grab it and pull the fob out.

![Finished jacket with the keyfob](media/preview.png)

Folding animation: [`media/keyfob_jacket_fold.mp4`](media/keyfob_jacket_fold.mp4)

## Repository layout

```
scan/keyfob.stl            lidar scan of the fob (input, mm)
src/jacket/make_jacket.py  parametric generator: measures the scan, builds the flat pattern,
                           shop drawing, fit check and fold kinematics (plain Python)
src/blender/blender_fold.py  Blender: folding animation, folded STL exports
src/freecad/make_fcstd.py    FreeCAD: flat-pattern solid + folded model document
fabrication/               files to send to the laser and the press-brake shop
models/                    3D models: blender/, freecad/, stl/
media/                     animation and images
build/                     intermediates (git-ignored, regenerated)
build.sh                   rebuilds everything
```

## Fabrication files (`fabrication/`)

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

## Design summary

* **Material:** 0.50 mm 304 stainless, 2B finish, annealed.
* **Bends:** inside radius R 0.5, K 0.42, so BA90 = 1.115 and BD90 = 0.885.
* **Fob, from the scan:** 66.03 × 36.17 × 14.26 mm.
* **Cavity:** 36.47 W × 14.56 T × 50.30 L. That is 0.15 mm per side across the width and thickness, and 0.3 mm at the closed end.
* **Blank:** 138.8 × 77.0 mm.

How it goes together:

* **Cross-section:** the sheet wraps the long way. Floor A (inner) lies on floor B (outer), so there is a full double floor with a lap seam. The seam sits at the bottom corner on the side-A edge, where it is almost invisible. Side wall B is 0.5 mm taller so that floor B passes under floor A.
* **Open end:** a 10 mm wrap tab (H1) on floor A is hemmed 180° around floor B, which clamps the seam so it can't spread. All other open-end edges are continuous bends.
* **Closed end:**
  * Two corner ears fold inward. They fit into the fob's rounded corners and don't touch it (checked against the scan).
  * The end flap folds down over the ears.
  * A 12 mm lock tongue folds under the bottom and clamps the double floor there too.
* **Retention:** two lanced spring fingers, one in each side wall at the fob's widest point. Each is set about 2° inward, so the tip sits 0.35 mm in and grips with about 0.2 mm of preload per side. Bend them more or less to tune the pull-out force. They have Ø1 mm stress-relief holes at the roots.
* **Thumb notch:** R 6.5 in the top panel (the button side) at the open end. It stays about 1 mm clear of the small top button.
* **Bend reliefs:** at least 0.5 mm wide, running 0.5 mm past the bend tangents, with rounded ends. Every outside corner is rounded to R 0.3.

## Bend sequence (shop)

1. **B1, B2:** floor flanges, 90° up, on the brake.
2. **B3:** side A to top, 90° up, on the brake.
3. **B4:** the closing bend. Brake it as far as the tooling allows (about 60°), then close it **over a mandrel**, a 36.45 × 14.54 mm bar with R0.5 corners at least 60 mm long. Floor B must go *under* floor A. The mandrel is what holds the tight inside size.
4. **H1:** hem the wrap tab 180° around the open edge, with the mandrel still inside.
5. **EA, EB:** fold the ears 90° inward with pliers or a hand seamer.
6. **B5:** fold the end flap 90° over the ears, on the mandrel.
7. **B6:** fold the lock tongue 90° under the bottom and flatten it.
8. **Spring fingers:** set them about 0.35 mm inward. Test the fit.

A closed tube's last bend can't be finished on a press brake, because the punch would be trapped inside. That is why steps 3 to 7 finish over the mandrel, which is standard practice for small closed sleeves.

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