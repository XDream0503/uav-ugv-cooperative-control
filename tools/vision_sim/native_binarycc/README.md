# Native BinaryCC Detector

`native_binarycc` is the PC-side C harness for the core0 BinaryCC pipeline:

1. read one `P5` PGM frame;
2. optionally rotate the frame by 180 degrees to match core0/core1 `image.c`;
3. keep pixels where `low <= gray <= high`;
4. run 8-connected component extraction;
5. compute area, bbox, centroid, brightness, central moments, Hu moments, eccentricity, fill ratio and orientation;
6. print one JSON object to stdout.

Build on Windows:

```powershell
powershell -ExecutionPolicy Bypass -File tools\vision_sim\native_binarycc\build.ps1
```

Single-frame example:

```powershell
tools\vision_sim\native_binarycc\native_binarycc.exe `
  --input tools\vision_frame_recorder\captures\coreT3_20260706-031901\frames\frame_00001865.pgm `
  --scene chevron --capture coreT3_20260706-031901 --frame 1865 `
  --low 230 --high 255 --area-min 15 --area-max 9000 `
  --brightness-min 70 --ecc-max 5.0 --fill-min 0.05 --rotate180 on
```

The core0 firmware now uses the same BinaryCC detection domain by default through `imageProcess()` DetectMode routing and adapts results back to `CONTOUR_DETECTOR_STRUCT`. Legacy Canny remains available for rollback. core1 beacon detection is not part of this harness and remains Canny+om_beacon until a separate PC PASS and firmware integration gate is run.
