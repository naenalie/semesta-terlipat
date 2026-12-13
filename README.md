# Semesta Terlipat

**A lidar robot that works out the shape of its own world.**

Live demo: **https://naenalie.github.io/semesta-terlipat/** (the page is in Bahasa Indonesia)

![Semesta Terlipat screenshot](docs/screenshot.png)

The floor of the robot's world is one square tile, but its edges are secretly glued together. Glue left to right and you get a cylinder. Glue left to right and top to bottom and you get a torus. Glue left to right *with a flip* and you get a Möbius strip, and add top to bottom on top of that and you get a Klein bottle. The robot is told none of this. To its wheels and its lidar the world feels like an endless flat floor.

The robot explores with lidar SLAM, and from its own unrolled map it works out which of the five surfaces it is living on: plane, cylinder, torus, Möbius strip or Klein bottle. Then it draws that surface in 3D with its own map painted on it.

Everything runs in the browser, with no libraries and no build step.

---

## 1. Background

Mobile robots build maps under one silent assumption: the floor is a piece of the flat plane. Loop closure in SLAM asks "have I been here before?", but the answer is always about a *place*, never about the *shape of the space* the places live in.

There are good reasons to ask the second question:

- **Wrap-around arenas and corridors.** Ring corridors, carousels, conveyor loops, warehouse aisles that connect at both ends, and video-game or simulation worlds with periodic boundaries all behave like glued tiles for a robot that cannot see the seam.
- **Repetitive buildings.** Identical floors, identical rooms and repeated shelving make a map "repeat". A robot that can tell *"this is the same place again"* from *"this is a different place that looks the same"* has to reason about the global shape of its space.
- **Teaching topology.** Students meet the torus, the Möbius strip and the Klein bottle as paper-folding diagrams. Here they can watch a robot discover each one the hard way, from noisy sensor data.

The research question of this project is:

> Can a robot with only a 2D lidar and odometry, starting with no knowledge of the world, recognise which closed or open surface its floor is glued into (plane, cylinder, torus, Möbius strip or Klein bottle), using only the map it builds itself, while that map is still noisy and incomplete?

## 2. Related work and how this project is different

| Work | What it does | Difference from this project |
|---|---|---|
| Kuipers & Byun (1991), the Spatial Semantic Hierarchy; Dudek, Jenkin, Milios & Wilkes (1991), "Robotic exploration as graph construction" | Topological maps: places as nodes, paths as edges | The "topology" there is a graph of places in a flat world. Nobody asks which surface the floor itself is. |
| Savelli & Kuipers (2004), "Loop-closing and planarity in topological map-building" | Uses planarity of the place graph to accept or reject loop closures | Planarity is used as a *constraint* to rule out bad maps, assuming the world is planar. Here, non-planar worlds are the *answer* to be found. |
| Weinstein & LaValle (2024), "Equivalent environments and covering spaces for robots" (in *Topology and AI*, EMS Press) | Theory: when two environments look the same to a robot, using covering spaces | Pure theory, no detector, no SLAM, no classification of specific surfaces. This project builds the detector and measures it. The theory also explains its limit (see section 6). |
| Laflaquière, O'Regan, Terekhov et al. (2018), "Discovering space" (arXiv 1806.02739) and "Unsupervised emergence of spatial structure from sensorimotor prediction" (arXiv 1810.01344) | Agents learn that they live in a space, and its dimension and structure, from raw sensorimotor data | Learns that space exists and its properties, not which glued surface a robot's floor is. No SLAM, no lidar, no surface classes. |
| Gardner et al. (2022), "Toroidal topology of population activity in grid cells" (Nature) | Finds a torus in the firing of grid cells in the brain | The torus is inside the neural code, not the shape of the world. |
| Jeff Weeks, *Torus Games*; Wolfram Demonstrations "Mazes on Various Surfaces"; itch.io non-Euclidean and Klein-bottle games | Humans play or solve mazes on a torus or Klein bottle | The surface is given to the player. Nothing has to be discovered by a robot. |
| Particle-filter SLAM and frontier exploration (Thrun, Burgard & Fox, *Probabilistic Robotics*; Yamauchi 1997) | Localisation and mapping in an unknown world | Standard parts used here. They assume a flat world and say nothing about its global shape. |

**Where I looked before starting.** General web search; GitHub (code and repositories); Google Scholar and arXiv; itch.io; CodePen; Product Hunt; YouTube; Reddit and Hacker News; app stores; Indonesian university thesis repositories (one large repository refused automated access, so it could only be searched through web search); and searches in four languages, for example *robot labirin pita Möbius botol Klein* (Indonesian), *robot lidar SLAM torus Klein bottle topology detection* (English), *机器人 莫比乌斯带 克莱因瓶 迷宫 建图* (Chinese) and *メビウスの帯 迷路 ロボット SLAM* (Japanese). I found theory about covering spaces, games where a human walks on a known torus or Klein bottle, and topological maps of flat worlds, but no robot that discovers which glued surface it lives on from its own SLAM map. The earlier idea for this project (a robot exploring a maze drawn on paper) was dropped because close matches already exist.

## 3. Contribution

1. **A shape detector for SLAM maps.** It finds every rigid motion under which the robot's own occupancy map repeats itself, both plain shifts and shift-plus-mirror ("glide reflections"), with FFT cross-correlation, then checks each candidate directly against the map.
2. **A rule that turns repeats into a surface.** From the repeats that survive it names the surface: no repeat in a closed map is a plane, one shift is a cylinder, two independent shifts make a torus, a glide reflection is a Möbius strip, and a glide reflection plus a shift that crosses it is a Klein bottle.
3. **Topology-aware SLAM and exploration.** Once a gluing is confirmed, everything the robot saw is copied through it into a "view" map. The particle filter localises against that view, and the explorer stops wasting time on places that are only copies of places already seen.
4. **A 3D picture of the answer.** The robot's map is folded onto a parametric model of the guessed surface and drawn in 3D, together with its path.
5. **An evaluation** on 50 random worlds with noise, wheel slip and gyro drift, plus ablations (section 5).

## 4. Method

### 4.1 The world (hidden from the robot)

`js/world.js`. One 32 × 32 tile of random blocks, short walls and crosses (connected, never symmetric). The robot lives in the *universal cover*: an unbounded plane where every point is folded back onto the tile. Each edge pair is a solid wall, glued straight, or glued with a flip.

| Shape | Left/right edges | Top/bottom edges |
|---|---|---|
| Plane (bidang) | wall | wall |
| Cylinder (silinder) | glued | wall |
| Torus | glued | glued |
| Möbius strip (pita Möbius) | glued with a flip | wall |
| Klein bottle (botol Klein) | glued with a flip | glued |

### 4.2 Robot and sensors

`js/robot.js`, `js/sense.js`.

- **Differential drive.** Each wheel has a PID speed loop and motor lag. The simulated wheels slip (5 %) and the encoders are calibrated slightly wrong (0.6 %). Heading comes from a gyro with bias and noise.
- **Bumper.** A hit marks the spot in a separate bump layer used only for planning, and the robot backs off.
- **2D lidar.** 90 beams, 13-cell range, distance noise of 0.05 + 1 % of the range, 3 % dropped beams, and a random angular offset per sweep.

### 4.3 SLAM

- **Mapping.** A log-odds occupancy grid of 160 × 160 cells, updated by walking each beam through the grid.
- **Localisation.** A particle filter of 120 particles. It uses the odometry motion model and a likelihood-field sensor model (σ = 0.6 cells, every second beam), and resamples when the effective sample size drops below 35 %.

### 4.4 Exploration

`js/plan.js`, `js/control.js`.

- **Cost grid.** Walls are inflated by the robot's radius, and unknown cells cost extra.
- **Choosing where to go.** Frontier detection picks a goal with Dijkstra, weighing path cost against frontier size.
- **Driving there.** The path is smoothed and followed with pure pursuit.

### 4.5 Finding the gluings

`js/topo.js`.

**Search.** If the floor is glued, the robot's unrolled map must contain the same walls again somewhere else, either shifted or shifted and mirrored. For a motion *g*, the detector counts how many walls at *p* also have a wall at *g(p)* wherever the map knows both. All shifts are scored at once with FFT cross-correlation of map layers:

- walls;
- walls grown by one cell;
- "surely free" cells with a 2-cell margin;
- known cells.

The search runs three times: once for plain shifts, once after mirroring the map over a horizontal line, and once after mirroring over a vertical line. A candidate survives only if all of these hold:

- at least 120 wall cells overlap;
- at least 85 % of them match;
- at most 6 % of walls land on surely free floor;
- the shift is at least 8 cells (a pure mirror cannot be a gluing).

**Direct check.** The best 24 candidates are checked again directly on the map. The walls that match must not all sit on one straight line. This rule matters: two long parallel walls line up under almost any shift along them, which proves nothing. So the detector measures how far the matched walls spread across that line, and rejects candidates where the spread is under 3.5 cells.

**Memory.** A gluing has to be seen in two checks before it counts. One the map later argues against is dropped.

**Naming the surface.** From the confirmed motions:

| Found | Surface |
|---|---|
| a glide reflection and a shift that crosses its axis | Klein bottle |
| a glide reflection | Möbius strip |
| two shifts in different directions | torus |
| one shift | cylinder |
| nothing, and the map is closed (exploration finished) | plane |

The guess is reported as *so far* until exploration ends, because a cylinder may still turn out to be a torus, and a Möbius strip a Klein bottle.

### 4.6 Using the answer

The confirmed motions copy every known cell into a second map, the *view*, three passes deep. The particle filter weighs particles against the view, and the explorer plans on it. The shape check itself only ever reads the real map, so the robot cannot fool itself with its own copies.

### 4.7 Drawing the surface

`js/surface.js`. The robot's map is folded onto (u, v) coordinates of the guessed surface: along the gluing, and across it, with the flip for odd copies on the Möbius strip and the Klein bottle. Each bin turns into a wall or floor quad on a parametric surface:

- flat square;
- cylinder;
- torus;
- Möbius band;
- figure-8 Klein bottle.

The quads are drawn with the painter's algorithm and two-sided Lambert shading on a plain 2D canvas.

## 5. Evaluation

**Setup.** Five shapes × ten random worlds (seeds 10 to 19). Each run lasts up to 300 simulated seconds, or ends when exploration finishes. The detector runs every 2 simulated seconds. Noise settings are the page defaults (lidar noise 1 %, slip 5 %, gyro bias 0.0003 rad/s).

Reproduce with `node tools/evaluate.mjs bidang,silinder,torus,mobius,klein 10,11,12,13,14,15,16,17,18,19 300`.

### 5.1 Main result: correct final answer in 49 of 50 worlds

| True shape | Correct final answer | First confident correct guess (median, range) |
|---|---|---|
| Plane | 10 / 10 | when exploration ends (about 10 to 35 s) |
| Cylinder | 10 / 10 | 39 s (28 to 154 s) |
| Torus | 10 / 10 | 77 s (56 to 122 s) |
| Möbius strip | 10 / 10 | 40 s (34 to 52 s) |
| Klein bottle | 9 / 10 | 76 s (64 to 140 s) |

*Confident* means the same answer in two checks in a row.

**The one miss.** In one Klein-bottle world the robot only ever found the straight gluing (a "cylinder so far") and never saw enough of the flipped side within 300 s to prove the twist.

**No wrong surface was ever claimed with confidence.** Every confident wrong answer during the runs was a *partial* one that is correct so far:

- a torus first looks like a cylinder;
- a Klein bottle first looks like a cylinder or a Möbius strip.

That is why the page marks guesses as "sejauh ini" ("so far") until exploration ends.

### 5.2 Ablations

The same 40 folded worlds (cylinder, torus, Möbius, Klein; seeds 10 to 19, 300 s) were run again with one part switched off.

| Setting | Correct final answer | Final answer that names a wrong surface | Ended with no answer | Median position error (cells): cylinder / torus / Möbius / Klein |
|---|---|---|---|---|
| Full system | 39 / 40 | 0 | 1 | 0.9 / 1.85 / 1.2 / 6.9 |
| No folded view map (gluings found, but not used to fill the map for SLAM and planning) | 36 / 40 | 1 (a Klein bottle called a torus) | 2 | 1.55 / 3.15 / 2.05 / 5.15 |
| No SLAM (wheel odometry and gyro only) | 37 / 40 | 2 (a torus called a Klein bottle, a Möbius strip called a cylinder) | 1 | 3.0 / 8.15 / 2.65 / 6.5 |

The remaining miss in "no folded view map" was a cylinder that ended as "plane", which is a less folded answer rather than a wrong one.

What this shows:

- **Without SLAM the robot names the wrong surface more often.** Drift bends the map, so a straight copy can look flipped, or the other way round.
- **Using the gluings it has found makes the map more accurate.** Folding the seen cells into the unseen ones gives the particle filter more walls to match, so position error drops on three of the four shapes.
- **Ten worlds per shape is a small sample.** The differences (39 vs 36 vs 37) point the same way but are not statistically strong. The Klein bottle is the hardest case in every setting: its position error stays high because the robot keeps crossing flipped seams.

Reproduce with `node tools/evaluate.mjs silinder,torus,mobius,klein 10,11,12,13,14,15,16,17,18,19 300 '{"useGluing":false}'` and the same command with `'{"slam":false}'`.

### 5.3 Tests

`node --test tests/*.test.mjs` runs 8 tests:

- folding with plain and flipped gluings;
- a lidar ray crossing a seam;
- an FFT round trip;
- naming every surface from its motions;
- glide-reflection maths;
- finding both torus shifts in a perfect map;
- a full robot run that must find a cylinder on its own.

## 6. Limitations

- **A torus is not provable, only the simplest answer.** A robot inside a torus receives exactly the same sensor data as a robot on an infinite plane whose walls repeat perfectly. This is the covering-space equivalence that Weinstein & LaValle describe. No sensor can tell the two apart. The robot picks the simplest world that explains what it saw (Occam's razor): one tile glued to itself rather than infinitely many identical tiles. The same holds for every glued shape here.
- **The robot needs to see a repeat.** It has to travel at least one tile length, and see the same walls twice, before it can claim a gluing. Worlds with few walls take longer.
- **Position error is measured in the unrolled plane.** Once the view map is folded, the particle filter may lock onto an equivalent copy of the right place. That is correct on the surface, but it counts as a large error in plane coordinates, which is why some Klein-bottle runs show large numbers.
- **Simulation only.** It has not been tested on a physical robot. The noise models are simple (Gaussian range noise, constant gyro bias).
- **Only these five surfaces,** all built from one square tile glued edge to edge. Other gluings (the projective plane, tiles with rotated gluings, non-square tiles) are not covered.

## 7. How the robotics parts fit together

```
lidar + wheel odometry + gyro
        │
        ▼
particle filter ──► pose estimate ──► occupancy grid (real map)
        ▲                                   │
        │                                   ▼
   view map ◄── copy through gluings ◄── FFT search for repeats + direct check
        │                                   │
        ▼                                   ▼
frontier explorer ──► pure pursuit ──►  surface name ──► 3D surface
```

## 8. Running it locally

It is a static site. Serve the folder with any web server, for example `python3 -m http.server`, and open `http://localhost:8000`. Run the tests with `node --test tests/*.test.mjs` (Node 20 or newer).

## 9. Files

| File | What it holds |
|---|---|
| `js/world.js` | Hidden tile, gluing rules, folding, ray casting |
| `js/robot.js` | Differential-drive robot, PID, slip, gyro |
| `js/sense.js` | Lidar, occupancy grid, particle filter |
| `js/plan.js`, `js/control.js` | Cost grid, frontiers, Dijkstra, path smoothing, pure pursuit |
| `js/topo.js` | FFT search for repeats, direct check, surface naming, folding onto (u, v) |
| `js/sim.js` | The loop that ties it all together |
| `js/surface.js` | 3D surfaces on a 2D canvas |
| `js/render.js`, `js/app.js` | The page |

## License

MIT, see [LICENSE](LICENSE).
