# spectacularAI_unity plugin

## Dependencies

The `spectacularAI_depthaiPlugin` package is required. For non-commercial purposes you can find one here: https://github.com/SpectacularAI/sdk/releases

## Building (Windows)
```
mkdir target && cd target
cmake -Ddepthai_DIR=path\to\spectacularAI_depthaiPlugin_cpp_non-commercial_1.36.0\Windows\lib\cmake\depthai -DspectacularAI_depthaiPlugin_DIR=path\to\spectacularAI_depthaiPlugin_cpp_non-commercial_1.36.0\Windows\lib\cmake\spectacularAI ..
cmake --build . --config Release
```

Replace the existing `spectacularAI_unity.dll` [here](https://github.com/SpectacularAI/unity-wrapper/tree/main/unity-examples/Assets/SpectacularAI/Plugins/Windows).

## Building (Linux)
```
mkdir target && cd target
cmake -Ddepthai_DIR=path/to/spectacularAI_depthaiPlugin_cpp_non-commercial_1.36.0/Linux_Ubuntu_x86-64/lib/cmake/depthai -DspectacularAI_depthaiPlugin_DIR=path/to/spectacularAI_depthaiPlugin_cpp_non-commercial_1.36.0/Linux_Ubuntu_x86-64/lib/cmake/spectacularAI ..
make
```
Replace the existing `libspectacularAI_unity.so` [here](https://github.com/SpectacularAI/unity-wrapper/tree/main/unity-examples/Assets/SpectacularAI/Plugins/Linux_Ubuntu_x86-64).
In arml-sdk it is `arml-unity/Assets/ARML/ARMLCore/Plugins/SpectacularAI/Plugins/Linux_Ubuntu_x86-64/`, next to the
1.39.0 `libspectacularAI_depthaiPlugin.so` and `libdepthai-core.so`: build against the same package version.

The hand tracking code compiles and its unit tests (`./main_hand_tracking`) pass on Linux with the 1.39.0 package
(GCC 13, C++14, Ubuntu 24.04 in WSL, no code changes needed), and the library exports every function the Unity C#
imports. libusb headers are not needed to build it. Build on Ubuntu 22.04, the OS of the ARML (the ARML itself can do
it): a library built on a newer Ubuntu links against a newer glibc (24.04: `GLIBC_2.38`) and does not load on 22.04.
Check with `objdump -T libspectacularAI_unity.so | grep -o 'GLIBC_[0-9.]*' | sort -uV | tail -3` (the stock one needs
2.32). The Unity C# also works with the old `.so`, only without hand tracking.

## Hand tracking

The plugin can run the MediaPipe hand models (palm detection + hand landmarks) on the same OAK-D as the VIO, in the
same DepthAI pipeline. The device can only be opened by one process, so this replaces a separate hand tracking
process. It is a port of the host mode of [depthai_hand_tracker](https://github.com/geaxgx/depthai_hand_tracker):
palm detection runs only when no hand is tracked, otherwise the ROI comes from the previous landmarks. A worker
thread feeds the networks, so Unity's main thread never blocks.

Enable with `ConfigurationWrapper.enableHandTracking` and the paths of `palm_detection_sh4.blob` and
`hand_landmark_full_sh4.blob` (`lite` is faster, less accurate). Models: `depthai_hand_tracker/models`.
Read results with `sai_depthai_session_get_hand_frame` (see `depthai.hpp`). Per hand it returns the landmarks in the
image, in meters in the camera frame, and hand centered. The metric position comes from fitting the model's metric
hand to the 2D landmarks. When `handTrackingUseDepth` is set, stereo depth at the palm calibrates the size of the
user's hand. The OAK-D used for the development (not the standard ARML setup) has an IR-pass lens on its right
camera, so there stereo only works with the IR dot projector (`handTrackingIrProjectorIntensity` > 0); with a
standard right camera try depth with the projector off first. Without depth the size of an average hand is assumed.

Notes
 * The networks share the device with the Spectacular AI pipeline, which keeps the device CPU busy: every network
   call takes about 50-65 ms (about 24 ms on a device running only the hand networks). `fastVio` brings this down.
 * The device heats up. In free air on a desk, Spectacular AI alone settles at about 78 C chip temperature and with
   hand tracking the device reached 100 C within four minutes, after which the networks stopped answering. To limit
   this, palm detection is only run every `searchIntervalMs` (100 ms) while no hand is tracked, and above
   `throttleStartC` (88 C) the work is reduced in three steps. `sai_depthai_session_get_hand_status` reports the
   temperature, the reduction level and whether the networks stalled. Measure the temperature in your enclosure.
 * Projection (ARML, flat full-screen color on the projector, `tools/hand_tracking/projector_bg.sh`, 90 s cued runs):
   black and gray behave like no projection. Under white, open hands are still found, but closed poses (fist, peace,
   pinch) are lost: the palm model still finds the hand (0.5-0.8), the landmark model rejects it (0.0-0.2), and the
   rejection memory then skips it; gestures phase 21 % with a hand (black 100 %). A darker auto exposure
   (`SAI_HAND_AE_COMPENSATION=-3`) brings it back to 98-100 % (2 runs) and removes false palm candidates, but under
   black projection the VIO then gives no output at all, so it is not usable as a fixed setting. 30 s VIO checks, no
   hands: black + -2 or -3 always 0 VIO outputs (7 runs); black + 0, +3, gray -3, white -3 all ~4000; black + -1
   failed in 3 of 7 runs (the failures had color ISO 561-703, the passes 783-926). Not the hand networks, not
   `useColor`, not the color fps; the left mono camera's exposure and brightness are the same. Under white, -1 gave
   86 % in the gestures phase (0: 21 %, -3: 98-100 %). No compensation is safe, so the default stays 0.
 * The palm network can stop answering for good while the VIO and the landmark network keep running (ARML, OAK-D Pro
   W, depthai 2.28.0 in SAI 1.39.0, chip 40-50 C, no device error). Stress test (`tools/hand_tracking/arml_nn_death_runs.sh`:
   idle, rejection memory off, palm threshold 30 %, 120 s runs): with 2 landmark inference threads 7 of 10 runs died,
   with 1 thread 2 of 8. The networks get 8 shaves next to the VIO nodes (`NeuralNetwork allocated resources: shaves:
   [0-7]`), palm 1 x 4 + landmark 2 x 4 oversubscribe them, so the landmark network uses 1 thread by default. Ruled out:
   a hung palm thread (2 palm threads: 2/4 died), XLinkIn pool exhaustion (64 frames: 3/4), a blocked palm output
   (non-blocking: 4/6), the input message type (NNData: 1/2). At a death the palm network receives no more inputs
   (passthrough) while the landmark network still answers. The plugin reports it as stalled after 2 timeouts of 0.5 s;
   the Unity wrapper restarts the session.
   In the ARML player (1 landmark thread, real use with hands and projection) it happened twice in about 4 minutes,
   chip 47-48 C, both recovered by the session restart. Next, to find where the input stops:
   `SAI_HAND_PALM_ECHO=1` (see the table), the device CPU and memory use before and at the stall
   (`SAI_HAND_DEVICE_STATS`), and the firmware log (`SAI_DEVICE_LOG_LEVEL=debug`), one at a time, with
   `AFTER_DEATH_S=20 arml_nn_death_runs.sh` so that the first ten timeouts are logged.
   Results (2026-11-30, VIO on, idle stress, 3 min runs, 2 landmark threads unless noted; host monitor
   `arml_monitor.sh`, timelines with `analyze_stall.py`): 30 fps color 5/6 runs stalled (about 780 palm inferences per
   stall), palm only (threshold 95 %, the landmark network never runs) 2/4 (about 2700), 15 fps color 2/6 (about
   3700), palm output pool 64 instead of 8 (`SAI_HAND_PALM_POOL_FRAMES`) 4/5. At every stall the inputs still leave
   the XLinkIn node (echo) for 7 more sends, then stop: the palm NeuralNetwork node stops taking inputs and the 8
   buffers of the XLinkIn pool fill up its queue. Device DDR, CMX and both heaps stay flat, chip 33-51 C, Leon CSS
   load ~88 % (74 % at 15 fps) and MSS 59 % until the stall, then MSS drops to 27 %; host load, memory, USB 3 link and
   kernel log unchanged; the device firmware log (debug level) shows nothing. Resources: networks shaves [0-7] and
   CMX [0-7], FeatureTracker shaves [12-13], StereoDepth [11], ImageManip [15]. The VIO cannot run without the device
   feature tracker while the color camera is used (Spectacular AI error). So the hang is inside the NeuralNetwork
   node of the depthai 2.28 firmware, more likely with more device load and with landmark activity, but neither is
   needed. Spectacular AI 1.41.2 still ships depthai 2.28. A similar unresolved report: Luxonis forum thread 5797
   (a YOLO node stops next to stereo and feature tracking).
 * The palm model only sees 128 x 128 pixels. In the whole 16:9 frame (letterboxed into a square) a hand at arm's
   length is only ~30 pixels there, and the model often misses it: on a screenshot from an ARML a hand held ~30 cm from
   the camera was not found at all (best palm score 0.59, on a poster on the wall, rejected by the landmark model).
   While no hand is tracked, each palm detection run therefore looks at one 360 x 360 crop of the frame and cycles
   through the center, the left, the right and the whole frame (`searchCrops`, `SAI_HAND_SEARCH_CROPS=0` turns it
   off). The same image is found at the first run with the center crop (palm score 0.73, landmark confidence 0.99).
   A hand is found within one cycle (4 runs, 200 ms apart while idle, `SAI_HAND_SEARCH_INTERVAL_MS`). Once found, the tracking from the previous
   landmarks uses the full image resolution, so it does not depend on this.
 * Spots of a scene (a poster, a shadow) can score above the palm threshold again and again (on the ARML about half of
   the idle palm runs found one, at a palm score of ~0.59, where real new hands score 0.77 on median) and every one
   costs a landmark run of 60-100 ms that rejects it. A candidate that the landmark model rejected is therefore not run
   through it again for 3 s when a candidate shows up at about the same place (within half its size) with a palm score
   that is not more than 0.1 higher (`rejectionMemoryMs`, `SAI_HAND_REJECT_MEMORY_MS`, 0 turns it off). The log field
   `skipped` counts them.

### Environment variables (diagnostics)
| variable | effect |
| --- | --- |
| `SAI_HAND_TRACKING_DEBUG` | print timing statistics and device load every 2 s |
| `SAI_HAND_LOG=path.jsonl` | write every hand result as a JSON line (`palm_best`, `lm_best`, `roi` and `palm_crop` show the best palm and landmark scores, the first ROI and the crop of the palm run, for diagnosing missed hands; `wall` is the wall clock in seconds since the epoch). The file is appended to, so a session restarted after a stall keeps the log of the stall; lines with an `event` field (`session_start`, `palm_timeout`, `landmark_timeout`, `device_stats`) are not results |
| `SAI_HAND_REPLAY=color.raw` | feed recorded frames (see below) instead of the camera, `SAI_HAND_REPLAY_REALTIME=1` paces them, `SAI_HAND_REPLAY_LOOP=1` restarts at the end |
| `SAI_HAND_NO_DEPTH`, `SAI_IR_PROJECTOR=0..1` | examples: disable depth, IR projector intensity |
| `SAI_RECORD_DIR`, `SAI_RUN_SECONDS`, `SAI_RECORD_NO_COLOR` | example: record `color.raw` + `vio.jsonl`, run time, skip the color frames |
| `SAI_USE_COLOR`, `SAI_USE_STEREO`, `SAI_USE_FEATURE_TRACKER`, `SAI_FAST_VIO`, `SAI_LOW_LATENCY` | example: toggle Spectacular AI components |
| `SAI_HAND_REJECT_MEMORY_MS` | how long (ms) a rejected palm candidate is not run through the landmark model again at the same place, default 3000, 0 = off |
| `SAI_HAND_SEARCH_CROPS=0` | palm search on the whole frame only (the old behavior); by default it cycles through crops |
| `SAI_HAND_SEARCH_INTERVAL_MS`, `SAI_HAND_THROTTLE_START_C` | minimum time between palm detections while no hand is tracked (default 200), chip temperature where the work is reduced |
| `SAI_HAND_NN_TIMEOUT_MS`, `SAI_HAND_STALL_TIMEOUTS` | a network answer later than this (default 500 ms; normal answers on the ARML take at most ~150 ms) is a timeout, and this many in a row (default 2) a stall |
| `SAI_HAND_PALM_THREADS`, `SAI_HAND_LM_THREADS`, `SAI_HAND_PALM_NCE`, `SAI_HAND_LM_NCE` | inference threads (default 1 and 1) and NCEs per thread of the networks |
| `SAI_HAND_PALM_PASSTHROUGH=1` | stream the palm network's passthrough; on a palm timeout log how many inputs it received (do not combine with `SAI_HAND_PALM_NNDATA`: that leaks one input buffer per run) |
| `SAI_HAND_PALM_NNDATA=1` | send the palm input as an NNData tensor instead of an ImgFrame |
| `SAI_HAND_XLINKIN_FRAMES`, `SAI_HAND_XLINKIN_MAXSIZE` | pool frames and frame size (bytes) of the two network input nodes (depthai default 8 x 5 MB each; 64 x 256 KB saves ~48 MB device DDR) |
| `SAI_HAND_NN_OUT_NONBLOCKING=1` | the palm output node drops instead of blocking |
| `SAI_HAND_AE_COMPENSATION=-9..9` | auto exposure compensation of the color camera. -3 fixes hands under bright white projection, but under black projection -2 and -3 stop the VIO output completely and -1 sometimes (no error; +3 fine; gray/white with -3 fine; also without the hand networks and with `useColor` off; the mono images are unchanged), so it is off by default. `tools/hand_tracking/arml_ae_vio_runs.sh` is the repro |
| `SAI_DEBUG_MONO=1` | log the left mono camera's exposure, ISO and mean brightness every 2 s (extra stream; the debug stats line also shows the color camera's real fps, exposure and ISO) |
| with `SAI_HAND_TRACKING_DEBUG` | on a palm timeout, send one landmark request and log whether it answers |
| `SAI_HAND_PALM_ECHO=1` | a copy of every palm input as it leaves the XLinkIn node on the device (non-blocking extra stream); the palm timeout lines then show how many inputs were sent and how many left the XLinkIn node. The first ten timeouts are logged one by one. At a stall: echoes stop at once = the input never gets through XLink / the XLinkIn node; echoes go on for a few more sends and then stop = the network stopped taking inputs and its input queue filled up (it then blocks the XLinkIn node); echoes go on = the network's input queue drops them |
| `SAI_HAND_PALM_POOL_FRAMES` | output message pool of the palm network (depthai default 8); 64 did not prevent stalls |
| `SAI_HAND_DEVICE_STATS=seconds` | log the device CPU load (Leon CSS/MSS), DDR, CMX and heap use and the temperature every N seconds (also logged once at the first palm or landmark timeout, always) |
| `SAI_DEVICE_LOG_LEVEL=trace\|debug\|info` | more of the device firmware log (default warn) |
| `SAI_HAND_BENCH`, `SAI_HAND_DUMP_NODES`, `SAI_HAND_NO_PREVIEW` ... | pipeline experiments, see `depthai.cpp` |

### Testing without a camera in front of you
`tools/hand_tracking` has scripts for a record, replay and compare workflow:
 1. `run_recording.ps1 -OutDir rec` runs `main_depthai` with spoken instructions and records the color frames
    (`color.raw`), the VIO poses and camera intrinsics.
 2. `ref_python_tracker.py rec rec/ref.jsonl --lm full` runs the original Python tracker on the same frames.
 3. Replay the recording through the plugin with `SAI_HAND_REPLAY=rec\color.raw SAI_HAND_LOG=rec\native.jsonl`
    (`main_depthai.exe palm.blob landmark.blob`) and compare with `compare_tracks.py rec/ref.jsonl rec/native.jsonl`,
    or look at it with `render_overlay.py`. On a 55 s recording both trackers agree to ~0.85 px mean landmark error.
 4. `main_hand_tracking.exe` runs the unit tests of the algorithms.
 5. Live tests with spoken prompts and analysis: `guided_tests.ps1` (`-Part vio|player|world`: stationary VIO noise,
    Unity player hands test, static hand and ruler distance test), `analyze_player.py`, `analyze_world.py`,
    `thermal_runs.ps1` (chip temperature over time), `run_replay.ps1`. Their paths are set with environment
    variables, see the top of `guided_tests.ps1`.
 6. On the ARML (harness built there, see the scripts for the paths): `arml_hand_session_cue.ps1 <name>` (from the
    Windows PC over SSH) runs `arml_hand_session.sh` with a fixed 90 s pose protocol and speaks the cues,
    `analyze_hand_session.py` summarizes it per phase; `arml_nn_death_runs.sh` repeats idle stress runs and records
    when the palm network stops answering.
    `pinch_session.ps1 -OutDir pinch1` is a spoken session of pinches and other poses (13 poses, 2.5 min) and
    `analyze_pinch.py pinch1` compares thumb-index features and thresholds for the pinch gesture.
    `arml_isolation_runs.sh` (run on the ARML with the Linux `main_depthai`, device still, no hands in view) records
    VIO only / VIO + hand tracking runs of 4 minutes, and `analyze_isolation_runs.py` summarizes IMU warnings, VIO
    outputs and drift of each. Env: `SAI_VIO_TRACKER_MASKS`, `SAI_MAPPING=1` (mapping API, off like in Unity).

## Skeleton tracking

One person's skeleton (17 joints, MoveNet SinglePose Lightning, `movenet_singlepose_lightning_U8_transpose.blob` from
[depthai_movenet](https://github.com/geaxgx/depthai_movenet)) on the same OAK-D, next to the VIO and the hand
tracking. Enabled with `enableSkeletonTracking` + `skeletonTrackingModelPath` in the configuration (appended fields).
A worker thread (`SkeletonTracker`) sends a 192 x 192 crop around the person to the network and decodes the joints;
the crop follows the person like in depthai_movenet's host mode (Google's "crop region" logic, `skeleton_tracking.cpp`,
unit tests `main_skeleton_tracking`) and goes back to the whole frame when the torso is not visible.

Colour frames are read once by `FrameDispatcher` and handed to the hand and skeleton trackers (and to Unity); it also
watches the chip temperature for both. `sai_depthai_session_set_tracking(session, handsOn, skeletonOn)` switches each
tracker on or off while the session runs, without restarting it: a tracker that is off sends nothing to its networks.

Exports: `sai_skeleton_tracking_float_stride` (57), `sai_depthai_session_get_skeleton_frame` (person found, torso
score, crop, 17 x (x, y, score) normalised to the colour image; the person's own left/right),
`sai_depthai_session_get_skeleton_status` (stalled), `sai_depthai_session_get_color_info` (intrinsics and size of the
frames the trackers see).

Environment (diagnostics): `SAI_SKELETON_LOG` (JSON lines per result), `SAI_SKELETON_BGR=1` (swap the input colour
order), `SAI_SKELETON_NN_TIMEOUT_MS`. Harness `main_depthai`: `SAI_SKELETON_MODEL=<blob>` enables the skeleton (draws
it in the Windows preview), `SAI_TRACKING=hands|skeleton|both|none` (start), `SAI_TRACKING_TOGGLE_S=<n>` (switch
between hands and skeleton every n s).

Measured on the ARML (2026-12-01, VIO on, colour camera 30 fps): skeleton only ~20 results/s, latency ~97-100 ms
(frame arrival -> joints). A cued 70 s recording of one person at 2-3 m (`arml_skeleton_session.sh rec 70 1` with
`skeleton_cues.ps1` speaking the movements on the PC): person found in 1240 of 1269 results, no timeouts.

Model check (`compare_openvino.py`: the same frames and crops through MoveNet FP32 with OpenVINO on the ARML's CPU,
joints with a score >= 0.6): OAK vs OpenVINO-RGB median 0.020 (image widths), vs OpenVINO-BGR 0.023, while
OpenVINO-RGB vs -BGR differ by only 0.004; no systematic offset (<= 0.003); hips and wrists 0.004-0.012, face and
ankles ~0.03. So the crop and decoding are right, the colour order (RGB, the default) matters little, and the rest is
most likely the FP16 blob vs the FP32 model. Movement tuning on the same recording: `analyze_movements.py` (measures per
cue window) and `simulate_movements.py` (the Unity detector rules); the PC and ARML clocks differed by 2.0 s
(`--offset`).

Stall test with section switching (`arml_skeleton_stress_runs.sh`, idle stress, 120 s runs): hand section with the
skeleton network built in but idle 2/5 runs stalled (palm), switching hands/skeleton every 10 s 1/5 (the skeleton
network, 34 s): switching does not make the stall more likely, and the skeleton network can hang too.

Live preview for recordings: `SAI_PREVIEW_FILE=/dev/shm/sai_preview.ppm` (harness) + `preview_stream.py` (ARML) +
`remote_preview.py` (viewer on a Windows PC, over ssh): camera image, skeleton, the crop (yellow), a green/red border
for person found or not, status line.

## Run C++ examples (for debugging/testing)
1. Live example with DepthAI devices. Connect DepthAI device and then run
```
.\Release\main_depthai.exe path\to\palm_detection_sh4.blob path\to\hand_landmark_full_sh4.blob
```
A window shows the camera image with the tracked hands. The terminal prints hand tracking latency and the position
of the device. Without the blob arguments only the VIO runs.

2. If you have recorded datasets, then you can replay them using
```
.\Release\main_replay.exe path\to\recording
```
The position of the device should be printed in your terminal.
