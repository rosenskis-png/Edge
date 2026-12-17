> **Windows game development** · [Start with the local Unreal and Rust handoff](HANDOFF.md). The live Windows build is in `C:\Ski` and is ahead of this public branch. Preserve the existing workspace.

# EDGE game development handoff | Windows | 2026-12-14

**Resume the existing Windows build in C:\Ski.** The live Unreal game is ahead of this GitHub branch. This is a documentation checkpoint, not a backup of the latest implementation. A fresh clone of this branch alone cannot run the Unreal build. If the Windows workspace is absent, request access to it before rebuilding anything.

## Where to work

| Path relative to C:\Ski | Purpose |
| --- | --- |
| Edge | Rust repository. Inspect git status, diff, staged diff, remotes and latest commit before edits. Work on local codex/pc-launch or an experimental child. Base b76f938 includes changes beyond the public playable baseline ede451a. Preserve local edits and untracked files, especially descent/src/bridge.rs. |
| Edge/pc | Read NEXT.md, check.py and scene.py. Also read CLAUDE.md, descent/README.md, docs/validation.md and docs/controls.md. Historical branch instructions are superseded for Windows game work. Leave main and reference results alone. |
| Unreal/EdgeGame | Separate C++ project outside Rust Git. Start with Larkspur.md, EdgeGame.uproject, Source/EdgeGame, Config/DefaultInput.ini and Tools. Do not recreate the project or overwrite maps. |
| Unreal/EdgeGame/Content/EdgeReplay | Larkspur.umap, 90 imported meshes, materials and motion.csv. Project default map remains unchanged. Course is planar at 26 degrees with 22 gates, 6.5 m openings and 600 m downslope. |
| Unreal/EdgeGame/Saved/Logs | EdgeLiveTest.log, EdgeLive.log, EdgeSnow.log, Replay.log and timestamped EdgeTiming CSVs. Inspect locally. Do not publish raw logs or machine-specific credentials. |
| Edge/target | Disposable builds and validation outputs including Edge-report.txt, motion.csv, Larkspur.blend, Larkspur.fbx and line-windows.json. Preserve prior reports before running check.py. |

## Build and test

Windows 11 x64. Git 2.56.1.windows.2, rustc/Cargo 1.100.1 MSVC, Python 3.15.3, Blender 4.5.17 LTS, UE 5.8.4, Visual Studio 18 Community with x64 MSVC 14.52.37032 and SDK 10.0.26100.0. UE warns this compiler is newer than preferred. Resolve Python under %LOCALAPPDATA%\Python\pythoncore-3.15-64, Blender under %ProgramFiles%\Blender Foundation\Blender 4.5, and UE under %USERPROFILE%\Epic Games\UE_5.8. No cloud art service required.

1. From Edge run Python on pc/check.py --flight with the installed interpreter. Use locked release builds. Compare both worker counts against bench/golden.txt. Do not bless changes. The native bridge test compares each frame with direct Rust and checks invalid input, reset and thread ownership.
2. Close the game and editor before linking. From Unreal/EdgeGame use Tools/BuildLive.ps1 to test, build and copy edge_descent.dll to Binaries/Win64, compare its output through Tools/check_bridge.py and build EdgeGameEditor via Tools/BuildReplay.ps1. The latter uses UE's bundled dotnet, project-local UBA storage, no detours and two compile actions. Do not change global settings.
3. Run Ski.cmd for live play. It prepares the groom material if absent, runs the Unreal worker against all 125 reference poses, then opens a window paused. TestSki.cmd also captures the game viewport at 1.5 and 3.5 simulated seconds. Larkspur.cmd verifies the original recorded playback against Blender. In a restricted session UE may fail before logging at Windows MachineId access. Use the normal Windows launcher and inspect logs yourself. Keep the cursor visible, NoCapture and DoNotLock in both modes.
4. Keep the matched Blender reference and motion data together. Tools/reference.py evaluates frames 1, 61 and 125. Tools/compare.py uses Tools/Blender.csv and Saved/Replay.csv. Prior maximum deck error was 0.001019 cm. The DLL reproduced all 125 x 62 preview values over 5,313 native steps. The scripted opening crossed gates at +8.0830 and -4.3081 m and repeated bit-for-bit after reset. The last Rust pass had 50 workspace plus 2 performance-suite tests, all four golden cases at 1 and 4 workers, and 470 roller digests with reload on step 421. These are reproducibility checks, not proof of physical accuracy.

## Runtime and controls

Rust owns the solver. descent/src/bridge.rs exports edge_v1_create/reset/step/destroy. A thread-bound token advances one native step (750 or 1500 Hz), publishing 97 doubles. EdgeLive.cpp owns the simulation thread and passes complete snapshots to LarkspurReplay.cpp. Use simulation time. Never skip solves or feed visual transforms back into the physics. Ski.cmd selects four workers. Visual and timing changes stay outside the solver.

| DualSense | Keyboard | Live intent |
| --- | --- | --- |
| Cross | Space to start, R to reset | Start or resume from pause. Cross while skiing resets to paused start. |
| Options | Space or Enter | Pause or resume |
| Left stick X | A/D or left/right | Edge in ski coordinates |
| L2 / R2 | Q / E | Proportional left / right rotary input |
| Right stick Y | Up / down | Stiffen / compress |
| Triangle | C | First-person / chase |
| Hold R3 | Hold B | Look back |

EdgePad.cpp reads standard USB DualSense reports. Use Unreal's gamepad fallback when native input is absent. Apply the stick dead zone once. See docs/controls.md for the longer-term design. Only one ski is solved with two cosmetic decks. Opposed triggers currently cancel. A real wedge, pressure latch, full skier balance, jump and airborne posture need the corresponding physics. Do not fake them with visual splay or impulses.

The first-person camera uses travel direction, ski slip and suspension. Eye height is provisional. Groom.hlsl and the track ribbons are presentation only. Timing covers the game-thread sample to the first camera/mesh update using that sample, plus queue and worker durations. It excludes USB polling before sampling and GPU/display delay. Measure those separately. Prioritize testing input order and high-edge pacing, then improve snow and camera feel before changing terrain. Document any solver changes with convergence evidence and provenance.

## Windows test checkpoint

- A physical USB DualSense was recognized in Unreal. The player confirmed controls worked throughout. The earlier log included transient reconnects. The reader now ignores unrelated reports and retains a timeout for stale input. Bluetooth and force feedback remain unverified.
- The first interactive timing run produced 6,106 distinct samples. Median sample-to-pose was 3.280 ms, p95 4.051 ms, maximum 871.535 ms. The long outlier was outside worker computation. Pause handling changed afterward. Repeat with Tools/timing.py after a fresh interactive run. Never mix the older screenshot stress run with controller timings.
- TestSki.cmd is now automated and closes itself. A capture stall previously held a stale steering command. The corrected test chooses inputs at each Rust step by position, waits for each requested pose, and cleared both opening gates. Check EdgeLive.log for 2/2, status 0. Demo time is frame-stepped and unsuitable for latency claims. Interactive mode pauses across focus loss or a frame gap above 250 ms.
- EdgeHorizon.cpp and Tools/horizon.py provide provisional scenery outside the piste. Tools/snow.py and Groom.hlsl create a separate groom material. Keep the visual meshes out of the physics. Inspect Saved/EdgeView1.png and EdgeView2.png after TestSki.cmd. The final live chase framing and ridge adjustments need a fresh visual check. The replay camera stays independent.
