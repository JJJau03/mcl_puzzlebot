# Monte Carlo Localization (MCL) for Puzzlebot

## Overview

This package implements **Monte Carlo Localization (MCL)**, a particle filter algorithm that estimates a robot's position in a known environment using laser scan data and odometry measurements. Instead of maintaining a single position estimate, MCL maintains a cloud of particles (hypotheses) that converge toward the robot's true location.

---

## Running MCL

Launch the complete MCL simulation stack:

```bash
ros2 launch puzzlebot_localization mcl.launch.py
```

This starts:
- **Gazebo** — warehouse or obstacles world with simulated Puzzlebot
- **MCL node** — particle filter localization algorithm
- **RViz2** — visualization (particles, estimated pose, laser scan)
- **Teleop** — keyboard control (arrow keys to drive)

### Launch Arguments

Tune MCL parameters at runtime:

```bash
ros2 launch puzzlebot_localization mcl.launch.py \
  n_particles:=1000 \
  keep_fraction:=0.3 \
  sigma_xy:=0.01 \
  sigma_theta:=0.02
```

See [Key Parameters](#key-parameters) for full list and descriptions.

---

## Algorithm

### Core Concept

MCL is a recursive Bayesian filter that alternates between two phases:

**Measurement Update (when a laser scan arrives):**
1. **Score** each particle against the laser scan using a likelihood field
2. **Filter** — keep only particles with high scores
3. **Resample** — probabilistically duplicate good particles, discard bad ones

**Motion Update (continuously):**
4. **Propagate** particles according to odometry with added Gaussian noise

This creates a feedback loop where particles cluster around likely positions and spread out under motion uncertainty.

---

## Implementation Details

### 1. The Map (Likelihood Field)

The environment is represented as a **300×300 pixel grid** at 0.02 m/pixel resolution, covering a 6×6 meter room.

**Generation** (`generate_obstacles_world_map`):
- Walls: 4 boxes, 0.2 m thick, at x=±3m and y=±3m
- Obstacles: 4 rotated boxes at (±1.5, ±1.5)
- Binary image: 0 = occupied, 255 = free space

**Likelihood Field** (`build_likelihood_field`):
- For each free-space pixel, compute the **distance to the nearest obstacle**
- Apply Gaussian smoothing with σ = 0.2 m (parameter: `sigma_field_m`)
- Result: a smooth probability surface where cells near obstacles have lower probability

This allows fast scoring: for each laser ray endpoint, just lookup the likelihood value at that location.

### 2. Particle Representation

Each particle is a **3-tuple: (x, y, θ)** representing a potential robot pose in the world.

**Initialization** (`sample_free_particles`):
- Sample N particles uniformly at random from free space
- Default: 500 particles (tunable: `n_particles`)

### 3. Measurement Update (Scoring)

When a laser scan arrives:

**Ray Projection** (`score_particles`):
- For each particle p at pose (x, y, θ):
  - Transform each laser ray from sensor frame → world frame using p's pose
  - Trace each ray: `range * cos(angle + θ)` and `range * sin(angle + θ)`
  - Look up likelihood value at ray endpoint in the likelihood field
  - **Score(p) = sum of likelihood values** across all valid rays

**Why this works:**
- If particle is correctly positioned, scan aligns with obstacles → high likelihood
- If particle is misaligned, scan aligns with empty space → low likelihood

**Implementation detail:** Process every Nth ray (parameter: `ray_step`, default 5) to reduce computation.

### 4. Filtering (Resampling)

After scoring, particles vary widely in quality:

**Low Variance Resampling** (`filter_particles`):
1. Keep top `keep_fraction` of particles by score (default 50%)
2. Weighted resample: good particles → duplicated; bad particles → discarded
3. Result: N particles, clustered near high-likelihood areas

**Effect:** Converges the particle cloud toward the robot's true location.

### 5. Motion Update (Propagation)

Between scans, integrate odometry and add uncertainty:

**Dead-Reckoning** (`integrate_odometry`):
- Subscribe to wheel velocities: `/wr`, `/wl` (rad/s)
- Compute motion: `v = r*(ωr + ωl)/2`, `ω = r*(ωr - ωl)/L`
- Accumulate: `Δs`, `Δθ` over time (20 Hz integration)

**Particle Motion** (`propagate_particles`):
- For each survivor, apply motion: `x' = x + Δs*cos(θ)`, `y' = y + Δs*sin(θ)`, `θ' = θ + Δθ`
- Add Gaussian noise: `σxy` for position (default 0.02 m), `σθ` for heading (default 0.05 rad)
- Resample to maintain N particles

**Why noise matters:**
- Reflects uncertainty in wheel encoders and dynamics
- Allows particles to spread and explore, not collapse to a single point
- Calibrate via `sigma_xy` and `sigma_theta` to match real sensor/motor noise

### 6. Pose Estimation

After filtering, estimate the robot's pose:

**Weighted Mean** (`estimate_pose`):
- Weight each survivor by its score
- Compute weighted mean: `x̂ = Σ(xi * wi) / Σ(wi)`
- Result: **single (x, y, θ) estimate published as `/mcl_pose`**

Also publish all particles as `/particles` for visualization.

---

## Key Parameters

| Parameter | Default | Role |
|-----------|---------|------|
| `n_particles` | 500 | Number of particles (more = better localization, slower) |
| `sigma_field_m` | 0.2 m | Smoothing width of likelihood field (wider = more forgiving to pose error) |
| `ray_step` | 5 | Process every Nth laser ray (smaller = more accurate but slower) |
| `keep_fraction` | 0.5 | Fraction of particles to keep each cycle (lower = faster convergence, more particle depletion) |
| `sigma_xy` | 0.02 m | Position noise per cycle (calibrate to odometry error) |
| `sigma_theta` | 0.05 rad | Heading noise per cycle |

---

## Coordinate Frames

```
odom (MCL estimates here)
  ↓
base_link (robot center)
  ├→ lidar_link (laser frame)
  ├→ wheel_{left,right}_link
  └→ camera_link
```

- **World coordinates**: x right, y up (ROS convention)
- **Image coordinates**: col right, row down (image convention, flipped at conversion)
- **Laser frame**: emanates along +X (Gazebo convention)

---

## Failure Modes

**Kidnap Recovery:**
- If no scan aligns well (best score ≤ 0), increment `_zero_score_count`
- After 30 consecutive failed scans, reinitialize all particles randomly
- Allows recovery if robot is physically moved while running

**Particle Depletion:**
- If `keep_fraction` is too aggressive, all particles may concentrate in one region
- High `sigma_xy`, `sigma_theta` mitigate by keeping particles spread
- Tune parameters to balance convergence speed vs. exploration

---

## Code Structure

```
puzzlebot_localization/
├── mcl_node.py              Main MCL algorithm loop
├── map_utils.py             Map generation, likelihood field, scoring, resampling
├── tf_broadcaster.py        Broadcasts TF from /mcl_pose
├── velocity_bridge.py       Converts real encoder topics to /wr, /wl
└── launch/
    ├── mcl.launch.py        Simulation (Gazebo + MCL + controllers + RViz)
    └── mcl_real.launch.py   Real hardware (velocity bridge + MCL + RViz)
```

### Data Flow

```
/scan (LaserScan)    Score particles against map
     ↓
  mcl_node ----→ /particles (PoseArray, for visualization)
     ↑
  /wr, /wl (wheel speeds)
     |
  Propagate & accumulate motion
```

---

## Tuning Guide

**Robot is not localizing (particles scattered):**
- Increase `n_particles` (more coverage)
- Decrease `sigma_xy`, `sigma_theta` (less uncertainty, particles stay focused)
- Check laser scan alignment with map in RViz

**Convergence is too slow:**
- Decrease `keep_fraction` (more aggressive filtering)
- Decrease `sigma_field_m` if map is well-known (sharper likelihood surface)
- Increase `ray_step` to process more rays (slower but more accurate scoring)

**Particles are jumping around:**
- Increase `sigma_xy`, `sigma_theta` (calibrate to actual odometry error)
- Check that `/wr`, `/wl` values match actual wheel speeds

**Kidnap recovery not triggering:**
- Lower `_KIDNAP_THRESHOLD` (currently 30 failed scans)
- Check that laser is publishing and TF is available

---