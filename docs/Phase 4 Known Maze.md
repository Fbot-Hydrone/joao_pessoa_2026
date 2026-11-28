---
tags: [hydrone, phase4, mission]
---
# Phase 4 Known Maze

Back to [[Hydrone]]. This is the Phase 4 mission flown **on the rulebook map, by the maze walls**. LIO stays out of the loop inside. The rulebook draws the whole structure, and flying a place whose walls you know is simpler and less error-prone than exploring it. Built on [[Confined Navigation]]. The generic [[Phase 4 Maze Explorer]] stays as the fallback and as the no-map mode.

## Why not LIO inside
LIO degenerates in a maze of 1 m rooms. The Mid-360's 0.25 m blind zone eats the near walls, and a corridor gives no constraint along itself. The FCU's velocity loop runs on whatever pose feeds its EKF, so a sliding LIO drags the drone even when the mission logic is fine. So inside, the EKF is fed a pose computed from the walls:

- a handful of **virtual range beams** (the Mid-360 levelled by the FCU attitude, the nearest return within ±3° of each of 24 angles, in a thin band at the drone's height)
- matched against the **known map** by a small particle filter

LIO keeps running and only predicts between scans. On the way out, LIO is re-anchored to the map and flies to the arena-middle pad.

## Pipeline
```
Mid-360 ─┬─> FAST-LIO ─> lio_odom_adapter ─> /hydrone/lio/odom ──────┐
         │                                                           v
         └─> beam_localizer_node (beams vs rulebook.yaml) ──> pose_mux_node ─> /hydrone/nav/odom
              ~/beams ~/sectors ~/status        ^ /hydrone/nav/source   │
                  │                             │                      ├─> vision_odom_bridge ─> EKF
                  └──────────> phase4_known_node┘ ─> MAVROS velocity   └─> phase4_known_node
```
- `pose_mux_node` always outputs **LIO through an anchor**, in the map frame from the first message. The map pose never reaches the EKF directly: it pulls the anchor, fast (τ 0.3 s) from the entrance to the exit and slowly outside, matched against LIO at the scan's own timestamp. That keeps the flight smooth and stops LIO from wandering: a LIO sliding at s m/s stays within about s × 0.3 s of the walls.
  - Feeding the raw map pose made the drone swing 0.8 m around a passage in BiguaSim: 10 Hz, ±5 cm jitter, ~100 ms late, plus steps whenever the source switched.
- `phase4_known_node` asks for `map` from the entrance to the exit crossing, and `odom` otherwise. The mux refuses a stale or unhealthy map pose on its own.

## The map: `hydrone_mission/config/phase4/known_maps/rulebook.yaml`
Frame "maze": the arena corner behind the takeoff pad. x runs along the structure, y out into the arena, z up from the floor. Arena [0,8]², takeoff pad 2 × 1.5 m in the corner (yaw 90°: facing the arena), structure [2,8] × [0,2] × 1.5 m, landing pad at (4, 4).

- **Walls** are hard and come from Fig. 6.
- **Passages** between rooms are only drawn in the Fig. 5 render. Those measured in BiguaSim (built to the rules; merged `/cloud_registered` from `maps/bags/maze2..6`) are:
  - entry → L: a **low hole** 0.05–0.77 m high
  - L → b1: a low hole
  - b1 → b2: a window
  - the door
  - the entrance window

  The ones past s ≈ 5 m (b2→t2, t2→r5, r5→r6) are read off the render and marked `soft: true`.
- **Rooms:** entry, l_low, l_top (the two arms of the L), b1, b2, t2, r5, r6. It's one chain: entry → L → b1 → b2 → t2 → r5 → r6 → exit.

Heights differ per passage: holes are passed at 0.41 m, windows at 1.1 m, doors at the cruise height of 0.75 m. The planner and the beams always look at the band the drone is in.

## The mission (`phase4/known_mission.py`, `route.py`)
1. **TAKEOFF** to 1.1 m. It waits up to 6 s on the pad for a healthy map pose, then goes anyway on odometry (logged).
2. **TO_ENTRY / ENTRY_HOLD**: fly outside to 0.9 m in front of the entrance and ask for the map pose. If it never becomes flyable (8 s), enter on odometry (logged).
3. **The tour**: a depth-first walk over the room graph, nearest first, the exit room last. At each look point it turns once around (0.8 rad/s) so a camera sees every wall. Long rooms get two look points.
   **Known QR positions** (`qr:` in the map, optional), with the explorer fallback off (the real drone): only the rooms holding a code get looks, one per code, 0.7 m in front of it (kept 0.35 m off the room's other walls), turning to face it and holding 3 s (`qr_hold`) for the reader. Rooms without a code are only flown through. On the rulebook map with the organisers' positions (2026-11-28) this cut the sim tour from ~210 s to ~148 s, all 5 read, min clearance 0.16 m. With the fallback on it keeps the full spins: the explorer maps from them, and without them it hit the entry wall after taking over from a walled-up passage.
4. **Passages**:
   - **ALIGN** 0.45 m in front, at the passage's own height.
   - **VERIFY**: the beam straight through, and the beams 15° to either side, must all see ≥ 0.3 m past the wall line. One beam alone can pass along the edge of a gap the body won't fit through.
   - **CRAWL** through at 0.15 m/s.
   - **SEARCH** if VERIFY fails, or if a crawl times out twice: sweep the wall at pass height from −0.6 to +0.6 m in 0.2 m steps, then centre on the middle of the longest open stretch. If nothing is open, the passage is walled up and the route is replanned without it. (The first version took the first offset where one beam saw through, found a passage shifted by 0.4 m at −0.2 m, and crawled into its jamb forever.)
5. **QR**: every code read counts once. With `qr_target` (5) read, the rest of the tour is dropped for the shortest way out.
6. **Exit** window → **GO_LAND** on re-anchored LIO → land on the pad.
7. **No route left** on the known map (the prior is wrong): the generic explorer takes over. It has been fed the scans all along, registered through the flying pose.

All velocities go through the beam guard. Planning inside uses the map rasterised at the drone's band, inflated by 0.2 m, with the forbidden door walled up.

## Running it
- **Headless, no ROS:** `python3 tools/phase4/sim_known.py [--degen 0.15] [--closed b2_t2] [--yaw-error 12] [--viz] [--realtime]`
- **ROS on the simple backend:** `ros2 launch hydrone_bringup phase4_simple.launch.py [closed:="['b2_t2']"] [degen_rate:=0.15]`
- **BiguaSim:** `ros2 launch hydrone_bringup phase4_sim.launch.py mission:=known [viz_host:=<ip>]`
- **Viewer:** [[Maze Viewer]]
- **Tests:** `src/hydrone_mission/test/test_phase4_known.py` (slow)

## Results (kinematic sim, rulebook world, 5 QR codes)
| Run | Result |
|---|---|
| nominal | done in 205 s, all 5 QR, min clearance 0.175 m, landed 0.08 m from the pad centre, no fallback |
| LIO sliding 0.15 m/s inside | done in 205 s, all 5 QR, min clearance 0.182 m, landed 0.09 m off; map pose error while flying on it: mean 0.03 m, max 0.115 m |
| start pose 12° / 15 cm off the prior | done, all 5 QR, landed within 0.1 m |

| moved passage (r5→r6 0.5 m off the map) | the sweep found it open from +0.4 to +0.6 m and centred at +0.50; done, all 5 QR, landed 0.19 m off |
| LIO dead 40 s mid-maze, back 2.8 m off | flew on the map pose alone, re-anchored when LIO returned; done, all 5 QR, landed 0.08 m off, pose error max 0.118 m (2026-09; no longer holds, see Known limits) |
| passage walled up (no route left) | blocked by VERIFY/SEARCH, the explorer took over; no contact (min clearance 0.044 m), landed inside (the maze is a chain, so the exit was unreachable) |

### BiguaSim (machine 1, `biguasim.yaml`, 2026-09-30)
The **whole mission**, run 8: takeoff, entrance window, all 8 rooms with a turn at each look point, every passage at its own height (three low holes at 0.45 m, windows at 1.02–1.1 m, a door at 0.75 m), exit window, back on LIO, landed and disarmed on the pad. It took **361 s**, and no QR codes were read (BiguaSim has neither a camera nor codes).
- Flying pose vs ground truth inside, with the world→map frames fitted: **mean 0.043 m, p95 0.105 m, max 0.15 m**. z within ±1 cm while indoors.
- Touchdown 0.17 m from the pad centre.
- LIO alone was 0.06 m mean in this run: it didn't degenerate in this sim. The value of flying by the walls shows in the degeneracy runs above.

Run 11, with the LIO-failure handling below, was the same: 365 s, mean 0.041 m (p95 0.108 m), touchdown 0.13 m from the pad centre.

**LIO does fail for real in BiguaSim.** In b2 (a 1 × 1 m room) FAST-LIO went "No Effective Points" and diverged in two of the runs (steps of ~2 m every 0.1 s):
- Run 9: the mux went silent with it, the EKF lost external nav, failed safe to LAND and the drone crashed.
- Run 10: the mux followed its velocity, and the EKF swung the drone 1.5 m back and forth until the localizer lost it.

The mux now treats any odometry step or velocity faster than 1.2 m/s as lying. It flies on the map pose alone (**map-only**), never passes that velocity on, and trusts LIO again only after 1 s of sane steps. The localizer believes odometry steps only up to 0.8 m/s, and re-spreads over every room when lost.

Two more runs died for reasons outside the stack: somebody at machine 1's desktop closed the UE window (the engine exits with `ViewportClosed`), so runs there are now headless.

Getting there took these fixes:
- the EKF feed (see Pipeline)
- a start gated on the FCU home (a takeoff sent while AHRS is still on DCM is accepted, then not flown)
- the mission wanting the map pose from the entrance on
- r5↔r6 is a low hole, not the door the render suggested: the drone couldn't crawl under its lintel at 0.75 m

Localizer: 34 ms/scan mean on this laptop (CPU clamped to powersave). The mission step is ~76 ms, most of it the explorer fallback's background grid: `explore_fallback:=false` drops it on a Nano/RPi5.

## On the real Kopis (Jetson Nano)

One command on the Nano: `nano_flight/run_phase4.sh` (competition folder;
`nano_flight/deploy.sh 4` puts `cbr/phase4` in `~/cbr2026/jp_phase4` and
builds `hydrone-jetson-lio:phase4`). The drone sits on the takeoff pad first:
the LIO origin is where the stack starts.

```bash
NOGO=1 ./run_phase4.sh      # rehearsal: every check, never starts
./run_phase4.sh             # the run
```

`phase4_real mission:=known lio_map:=false` + LEDs + `qr_reader_node`, then
`scripts/start_gate.py`: READY (FCU home, disarmed, fresh EKF and LIO, still),
gyro cal + the FCU's PreArm check, countdown, the checks again, then
`/hydrone/phase4/start`. No bag; logs in `~/nano_flight/logs/p4_<date>/`.

**QR** (`hydrone_vision/qr_reader.py`, `qr_reader_node`): the node opens the
front camera itself (`qr_rate`, 2 Hz: at 5 Hz it took ~40% of a Nano core next to the LIO), finds square high-contrast blobs and decodes each
as an upscaled crop with OpenCV's wechat_qrcode, then publishes each letter
once on `/hydrone/qr` (`[FASE 4] QR LIDO: A` in the log). `/hydrone/qr/seen`
holds everything read so far (`2/5: A C`), latched, so `ros2 topic echo
/hydrone/qr/seen` answers at any time. Each new read also saves the frame with
the letter written on it to `qr_save_dir` (`/ws/maps/qr_reads` = the Nano's
`~/cbr2026/jp_phase4/maps/qr_reads/<HHMMSS>_<letter>.jpg`). On the rulebook's
own codes (Fig. 11, `test/qr_codes/`) drawn as the C270 sees them
(`scripts/qr_bench.py`): 100% to 1.0 m front-on, 80% at 1.25 m, 60% at 45°
to 1.25 m, nothing past 1.5 m, and a 7 px motion blur kills it past 0.5 m.
Nano: 17 ms a frame with no code, 39 ms with one. The Nano's OpenCV has no
quirc, so `cv2.QRCodeDetector` there finds codes but never decodes them.
The kinematic sim's fake reader assumes 70° and 1.3 m: the real one is
shorter (~60° HFOV, ~1.0-1.25 m), so the look points may be too far.

**CPU** (NOGO on the bench, 2026-11-26, before takeoff): ~6% idle with
super_lio 87%, beam_localizer 80%, phase4_known_node 78%. py-spy put most of
beam_localizer in `wall_yaw` (111 angles over every return) and most of the
known node in the explorer fallback's opening detection while it only
observes. Both cut: `wall_yaw` scores every angle of a pass in one numpy go and picks the degree on a 1000-point stride, refining on all points (a stride alone pushed the nominal map error to 0.151 m; ~1.8x faster on the Nano, same yaw), `observe()` perceives
every 3 s (`observe_perceive_s`) and afresh at `take_over`.

**2026-11-27 flight**: took off, then the height swung ±0.6 m in front of the
entrance (rangefinder-confirmed) and it hit the window wall. The mission step
was 200-400 ms on the Nano under flight load (explorer fallback), plus ~1 s the
first time each planner raster was built, so the velocity reached the FCU at
2-5 Hz with 1 s gaps and the glue replayed stale commands for up to 2 s.
`phase4_real` now runs the known node with `explore_fallback: false` and
`stale_s: 0.5`, and both rasters are built at start: 2-6 ms a step on the Nano
(no walled-up-passage fallback on the real drone).

**2026-11-28 warmup**: height held (1.09-1.12 m) but the entrance looked
closed: its beam read 0.12 m, the localizer's `min_range`. Likely the lidar
seeing the Kopis' own guards/camera, which also kept the beam guard pushing
the drone off itself. The wall sweep found nothing and the replan from outside
did `plan_tour(None)`: `KeyError`, the node died with the drone in the air.
The rangefinder also showed the LIO z ~0.2 m low in the air (nav 1.10 = 1.30
true, over the pad and the floor alike), so the second run went in high and
touched the window top.
Now on the real drone:
- `min_range: 0.22` on the localizer, and the mission ignores beams under 0.25 m.
- `z_bias: 0.2`: heights are flown on nav z + 0.2. `z_bias_rng:=true` learns
  it from the rangefinder instead (away from the pad edges), starting at 0.2.
- **Never lands on its own inside** (rules: walls cost nothing, landing off
  the pad ends the attempt). A passage still closed after the search, or with
  no route left, is crossed at its map position anyway (`forced:<name>` in
  `fallback_used`); the entrance gets one retry from ENTRY_HOLD first. No
  route at all: HOLD. A mission step that raises hovers for that tick and
  tries again. Only the landing pad after the exit lands.

## Known limits
- In `biguasim.yaml`, the teleport survey only half worked (scans from different poses disagree by up to ~1 m). Every BiguaSim passage has now been flown through, which confirms its passages. The rulebook's soft passages at the competition are handled online (VERIFY / SEARCH, crawl retry, explorer fallback).
- The explorer-handover scenario (a passage walled up) exposed the explorer flying into a window sill at its 0.75 m band. It now uses 0.40 / 0.90 m for the handover.
- The soft passages are guesses from a render. VERIFY/SEARCH copes with a shifted passage, and a missing one ends in the explorer. A BiguaSim teleport survey gives the exact sim layout.
- The fake QR detector assumes a forward camera with 70° FOV reading up to 1.3 m. The real camera's mount and range will set `spin` and the look points.
- Outside, beyond ~3 m from the structure, the map pose weakens (few walls in view) and flying is back on re-anchored LIO. That's by design.
- **Start placement.** The drone only has to sit roughly on the takeoff pad, nose as in the map: the localizer starts from the map's takeoff pose with ~0.25 m / 20° of doubt and finds the real spot from the walls. The pad check before takeoff (refuse if the pose moves > 0.15 m while sitting) used to watch the flying pose, so that correction looked like a broken LIO and a drone set down 15 cm off refused every takeoff (`test_start_pose_off_the_prior`, failing since the check went in on 2026-09-30). It now watches the raw LIO odometry (2026-11-26).
- **LIO dying inside.** `test_lio_dying_inside_is_flown_through_on_the_map` fails: with the LIO gone for 40 s, the map pose alone drifts to ~0.7 m. Accepted for the CBR (2026-11-26): the fallback is weaker than the table above says.
