# Native BeaconCC Detector

`native_beaconcc` is the PC-side C harness for the Core1/Core3 beacon BinaryCC path.
The firmware path is integrated as a hot-switchable DetectMode; Core1 still defaults
to Legacy Canny. The harness is a production-algorithm mirror, not bit-exact proof:
it uses host `double` while firmware calculations primarily use `float`.

Pipeline:

1. read recorder PGM frames (`188x120`);
2. keep pixels where `low <= gray <= high`;
3. extract 8-connected components;
4. compute bbox, area, centroid, brightness, second/third moments, Hu[7], eccentricity and fill ratio;
5. optionally reject by area, brightness, peak, eccentricity, fill and Hu distance.

Hu filtering is a second-stage gate. It must not be used to hide threshold breaks.
Far beacons can be single-pixel or short-line components, so `--hu-area-min` defaults
to `4`; smaller candidates are kept for the tracker instead of being rejected by an
unstable shape metric.

Build:

```powershell
powershell -ExecutionPolicy Bypass -File tools\vision_sim\native_beaconcc\build.ps1
```

Example:

```powershell
tools\vision_sim\native_beaconcc\native_beaconcc.exe `
  --input tools\vision_frame_recorder\captures\coreT3_20260706-032234\frames\frame_00001022.pgm `
  --low 40 --high 255 --area-min 1 --area-max 5000
```

Current PC threshold candidate for `coreT3_20260706-032234`:

- `low=40 high=255 area=[1,5000]`
- 577/577 frames processed, all `188x120`
- zero accepted frames: `0`
- longest zero-accepted run: `0`
- accepted count histogram: `{1:18, 2:282, 3:277}`

Hu trial used the area>=4 median template only as a feasibility check:

```text
0.180488205803,0.0079012345679,0.000123277089059,8.01787369286e-06,0,0,0
```

With `--hu-max 60 --hu-area-min 4`, the trial kept zero-accepted run at `0` and
rejected 7 candidates. This is not a final template; negative/light-interference
samples are still needed before HuMax is tightened for firmware defaults.

The newer three-beacon/window-glint recording is intentionally left at the current
40/255/Hu60 profile until layered frame annotations exist. Candidate-count reduction
alone is not accepted as precision evidence; see `../RECORDED_REPLAY_2026-07-15.md`.
