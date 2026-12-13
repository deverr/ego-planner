# Rebuild the README visuals

The [three-gate study](../course/README.md) provides the only flight data used here. The source is the [independent validation set](../course/results/confirm). No flight or training run is needed.

- **gate.jpg** renders the corrected vehicle at 9.78 s, before reaching gate 3 on map 10471 with 50 ms extra feedback delay. Solid and dashed paths show the past and subsequent recorded XY positions. Positions and post radii use metres. Height, aircraft mesh, attitude, floor, and lighting are illustrative. The rings on the floor expand the post radii by 0.33 m. The text reports the minimum over each full encounter, not the instant shown.
- **crossings.gif** shows the two simulated paths for the same map. The three panels move in sync by distance from the gate plane, from −180 to +180 mm. This is a spatial comparison. It does not preserve wall-clock speed. Gray regions are the forbidden locations of the vehicle center after expanding each post by the body radius. The line paths interpolate 100 Hz positions. Labels come from 1 kHz simulation scores. The script checks agreement to within 0.15 mm.
- **validation.png** uses the summary and paired effects for all 486 validation maps. The uncertainty interval resamples whole maps within timing and dynamics strata. The two traces in the replay are an example selected for differing outcomes. They are not an estimate of the effect size.

From this directory, use Blender 4.3 with Cycles CPU rendering, DejaVu Sans, Python 3.12, NumPy, pandas and Pillow.

```bash
python3 -m pip install numpy==2.3.5 pandas==2.2.3 pillow==13.0.0
blender -b -t 2 -P scene.py
python3 figures.py
```

To verify the underlying counts without graphics packages, run `(cd ../course && python3 recount.py)`.
