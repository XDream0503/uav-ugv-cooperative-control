# Native Canny mirror

This harness mirrors the current Core1 fixed-point Gaussian/Canny implementation for
recorded-input edge comparisons. `src/om_canny.c` keeps the production NMS tie rule,
runtime threshold setter and entry guards synchronized. The command-line harness
defaults to the current Core1 Legacy profile, `low=150` and `high=200`.

It does not include `om_beacon.c`; `run_legacy_beacon_batch.py` currently uses OpenCV
Canny plus the Python beacon mirror and therefore labels its evidence as an
approximation rather than bit-exact firmware replay.

Build:

```powershell
powershell -ExecutionPolicy Bypass -File tools/vision_sim/native_canny/build.ps1
```

The GCC build disables PE timestamp insertion so the tracked executable is
reproducible when the toolchain and sources are unchanged.
