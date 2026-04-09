# Web Playback Pause Step Implementation Plan

> **For agentic workers:** REQUIRED: Use superpowers:subagent-driven-development (if subagents available) or superpowers:executing-plans to implement this plan. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add `Pause` and `Step` controls to the web UI so file-playback mode can pause SLAM processing and advance exactly one `odom.update(...)` frame at a time.

**Architecture:** Keep the change localized to file-playback mode by introducing a dedicated playback-control state in `WebServer`, exposing lightweight HTTP endpoints for pause/resume and step-once, and gating `runMainLoop()` before `getSyncLidarImuData2(...)` / `odom.update(...)`. Reuse `/api/status` polling to keep the frontend button labels and enabled state synchronized with the backend.

**Tech Stack:** C++17, CMake, existing socket-based `WebServer`, vanilla HTML/CSS/JavaScript frontend.

---

## Chunk 1: Backend Control State

### Task 1: Add a failing test for playback control semantics

**Files:**
- Create: `src/test/test_web_playback_control.cpp`
- Modify: `CMakeLists.txt`
- Test: `src/test/test_web_playback_control.cpp`

- [ ] **Step 1: Write the failing test**

```cpp
WebServer server(0, "./web");
server.setPlaybackControlEnabled(true);
server.setPlaybackPaused(true);
assert(server.isPlaybackPaused());
assert(!server.consumePlaybackStepRequest());
server.requestPlaybackStep();
assert(server.consumePlaybackStepRequest());
assert(!server.consumePlaybackStepRequest());
assert(server.isPlaybackPaused());
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON -DUSE_MIMALLOC=OFF -DUSE_NATIVE_ARCH=OFF && cmake --build build --target test_web_playback_control -j4`
Expected: build failure because playback-control methods/target do not exist yet

- [ ] **Step 3: Write minimal implementation**

Add a small playback-control API to `web/web_server.h` and `web/web_server.cpp`, then register the new test target in `CMakeLists.txt`.

- [ ] **Step 4: Run test to verify it passes**

Run: `cmake --build build --target test_web_playback_control -j4 && ./build/test_web_playback_control`
Expected: PASS with exit code `0`

### Task 2: Gate the main loop for file playback only

**Files:**
- Modify: `src/app/main.cpp`
- Modify: `web/web_server.h`
- Modify: `web/web_server.cpp`

- [ ] **Step 1: Update web server construction and setup**

Enable playback control only when `FileData* file_data_ptr` is non-null.

- [ ] **Step 2: Add pause/step gating before frame consumption**

In `runMainLoop()`, when playback control is enabled and paused with no step pending, sleep and continue without calling `getSyncLidarImuData2(...)`. When a step is pending, consume one request, process exactly one frame, then remain paused.

- [ ] **Step 3: Extend status and HTTP endpoints**

Expose:
- `POST /api/playback/pause`
- `POST /api/playback/step`
- extra `/api/status` fields: `playbackControlEnabled`, `paused`, `stepPending`

- [ ] **Step 4: Rebuild target**

Run: `cmake --build build --target fastlivo-fmi -j4`
Expected: build succeeds

## Chunk 2: Frontend Controls

### Task 3: Add playback buttons and UI sync

**Files:**
- Modify: `web/static/index.html`
- Modify: `web/static/visualization.js`

- [ ] **Step 1: Add the controls markup**

Insert `Pause` and `Step` buttons into the existing controls panel and add a compact playback status text row.

- [ ] **Step 2: Add frontend API calls**

Add `pause/resume` and `step` fetch helpers and wire them to the buttons.

- [ ] **Step 3: Sync the UI from `/api/status`**

Use existing status polling to:
- switch button label between `Pause` and `Resume`
- disable `Step` unless playback controls are enabled and currently paused
- display `Running` / `Paused`

- [ ] **Step 4: Sanity-check the static assets**

Run: `cmake --build build --target copy_web -j4`
Expected: web assets copied without error

## Chunk 3: Verification

### Task 4: Run focused verification

**Files:**
- Test: `src/test/test_web_playback_control.cpp`
- Test: `src/app/main.cpp`
- Test: `web/web_server.cpp`
- Test: `web/static/index.html`
- Test: `web/static/visualization.js`

- [ ] **Step 1: Re-run focused test**

Run: `./build/test_web_playback_control`
Expected: exit code `0`

- [ ] **Step 2: Rebuild the main binary**

Run: `cmake --build build --target fastlivo-fmi -j4`
Expected: build succeeds

- [ ] **Step 3: Report residual risk**

Call out that runtime browser verification against a real playback dataset was not performed unless the environment provides suitable data and the app is launched manually.
