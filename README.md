# Orbital Collision Detection Systems (Spatial Indexing)

A Python-based orbital collision detection system comparing a brute-force baseline against spatial indexing data structures—**2D Quadtrees** and **3D Hierarchical Triangular Mesh (HTM) trees**—to efficiently monitor and detect potential collisions between moving objects in space.

---

## Overview

As orbital space becomes increasingly congested with satellites and debris, checking every pair of objects for collisions becomes computationally expensive ($O(N^2)$). This project implements three progressively advanced approaches to collision detection given a collision threshold (`CT`):

1. **Naive Collision Detection (`NaiveCDS`)** — Brute-force pairwise distance checking in 3D space across time-stepped simulations.
2. **2D Quadtree (`QuadTree`)** — Recursive spatial partitioning of a 2D square plane into quadrants (`NE`, `NW`, `SW`, `SE`) with dynamic insertion, deletion (including collapsing false internal nodes), and adjacent-cell pruning.
3. **3D Hierarchical Triangular Mesh (`HTMTree` & `SphereCDS`)** — Extends spatial partitioning to a fixed-radius orbital sphere using 8 root spherical triangles (`trixels`: `N0`–`N3`, `S0`–`S3`), recursively subdivided into 4 child trixels (`C0`, `C1`, `C2`, `MID`).

---

## Key Features

- **Time-Stepped Simulation (`NaiveCDS`)**
  - Advances objects along free-motion or circular-orbit trajectories using `advance(dt)`.
  - Detects all distinct colliding pairs within distance `< CT` (using squared distance to avoid unnecessary square root operations).
  - Records collision warnings across simulation steps `0, dt, 2dt, ..., total_time`.

- **2D Spatial Partitioning (`QuadTree`)**
  - **`add(p)`**: Traverses the tree and recursively splits leaves when occupied, stopping when child box width would fall below `CT` (*indivisible leaves*).
  - **`remove(p)`**: Removes an object by ID and cleans up *false internal nodes* (internal nodes reduced to size 1) back into leaves without rebuilding the tree.
  - **`selection(p)`**: Prunes distant regions and returns only objects in the same leaf or touching adjacent boxes.
  - **`warnings()`**: Uses `selection(p)` to report each colliding pair exactly once.

- **3D Spherical Partitioning (`HTMTree` & `SphereCDS`)**
  - Maps the orbital sphere onto an octahedron (8 root trixels) with deterministic boundary resolution.
  - Supports cross-root neighbour lookup in `selection(p)` so objects near root boundaries (e.g., across the equator between `N3` and `S0`) are accurately checked.
  - **`SphereCDS.warnings(CT)`**: Builds an `HTMTree` for the given radius and threshold to efficiently report all colliding orbital pairs.

- **Visualization & Inspection**
  - Built-in `niceStr()` tree printing and Matplotlib `plot()` utilities for both `QuadTree` (2D boxes and points) and `HTMTree` (shaded spherical patches with trixel arcs).

---

## Project Structure

- `CDS.ipynb` — Core implementation containing:
  - Vector and polar/Cartesian coordinate utilities (`unit`, `cross`, `dot`, `toPolar`, `fromPolar`, etc.)
  - Data models: `SpaceObject`, `OrbitObject`, `Box`, `Trixel`, `QNode`, `HTMNode`, `ArrayList`
  - Collision detection implementations: `NaiveCDS`, `QuadTree`, `HTMTree`, `SphereCDS`

---

## Quick Usage

### 1. Naive 3D Simulation
```python
bodies = [
    SpaceObject("A", 0, 0, 0, 1, 0, 0),
    SpaceObject("B", 10, 0, 0, -1, 0, 0),
    SpaceObject("C", 0, 10, 0, 0, 0, 0),
]
cds = NaiveCDS(bodies)
warnings_over_time = cds.run(total_time=8, dt=2, CT=4)
print(warnings_over_time)
```

### 2. 2D Quadtree
```python
q = QuadTree(Box((-50, -50), (50, 50), "R"), CT=10)
q.add(SpaceObject("E", 1, 1))
q.add(SpaceObject("F", 2, 2))
print(q.warnings())   # [('E', 'F')]
q.plot(ids=True)
```

### 3. 3D Orbital Sphere (HTM)
```python
R = 7000  # orbital radius in km
bodies = [
    OrbitObject.fromPolarCords("C", R, 0, 45),
    OrbitObject.fromPolarCords("D", R, 1, 46),
    OrbitObject.fromPolarCords("E", R, -1, 46),
]
sphere_cds = SphereCDS(bodies, R)
print(sphere_cds.warnings(CT=500))  # [('C', 'D'), ('C', 'E'), ('D', 'E')]
print(sphere_cds.warnings(CT=200))  # [('C', 'D'), ('C', 'E')]
```

---

## Requirements

- Python 3.x (uses standard `math` library)
- `matplotlib` (optional, only required for `.plot()` visualizations)

---

## Notes

- Units used throughout the system: **km** (distance), **s** (time), **km/s** (velocity).
- Designed as part of the *ECS529U Algorithms and Data Structures* module at Queen Mary University of London.
