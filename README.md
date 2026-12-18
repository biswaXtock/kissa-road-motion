# Kissa Road Motion

A small, dependency-free Python library for generating perspective-aware walking trajectories for illustrated 2D characters. It was extracted from a practical animated storytelling workflow, where a character must walk **along a curved painted road**, grow or shrink with depth, and keep each planted foot fixed on the ground rather than slide across the image.

This library is engine-agnostic. It exports coordinates for a renderer, cutout rig, or inverse-kinematics system; it does not generate artwork or video, and it does not promise a natural final pose without a good rig.

## Quick start

Python 3.10 or newer. Clone and run from the repository root, or install locally with `python -m pip install .`.

```python
from roadstep import Road, Waypoint, sample_walk

road = Road([
    Waypoint(115, 565, 1.0),
    Waypoint(320, 520, 0.87),
    Waypoint(440, 425, 0.65),
    Waypoint(590, 405, 0.57),
    Waypoint(735, 320, 0.37),
])

for frame in range(169):
    state = sample_walk(road, frame / 24, duration=7,
                        step_length=62, hip_width=12, lift=13)
    # Use state["root_x"], state["root_y"], state["scale"] for the body.
    # Bind each leg's foot end-effector to the separate world-space targets:
    left, right = state["left_foot"], state["right_foot"]
```

Run the CSV demonstration:

```sh
python curved_path.py > motion.csv
python -m unittest -v test_motion
```

## API

| Component | Purpose |
|---|---|
| `Waypoint(x, y, scale)` | Ground-centre point in screen coordinates, with relative depth scale. |
| `Road(points)` | Sampled Catmull–Rom centreline; arc length adjusted for perspective. |
| `road.at(distance)` | Interpolated location at foreground-equivalent path distance. |
| `road.ground(distance, lateral)` | Ground position offset perpendicular to the road. |
| `sample_walk(road, t, duration, ...)` | Root, scale, direction cue, foot targets, contact flags and hip-bob value. |
| `route_inside_mask(road, contains)` | Test sampled path centreline against a caller-defined walkable region. |

Distances such as stride length, hip width and lift are foreground-equivalent pixels. The returned foot/ground coordinates are screen pixels; the clock is seconds. The visual direction is a hint, not a command to flip a sprite every frame.

## Design and limitations

- Each stance foot remains at a fixed ground position until its swing phase. Swing feet follow the curve and lift smoothly.
- The default gait has overlapping stance phases (no airborne running phase).
- Scale is supplied by the artist, not inferred from an image. Mark waypoints on actual walkable terrain.
- The mask check tests the sampled centreline, not the entire character footprint; sharp spline bends may overshoot their control polygon. Review foot targets and scene geometry.
- The library does not solve leg joints, draw characters, or synthesize a gait turn. A renderer must bind two separate limbs, handle depth order, and avoid flipping the character mid-step. Short paths may need explicit start/stop animation.
- No images, voices, accounts, or external services are necessary.

## Contributing

Useful contributions include better spline constraints, additional camera/depth examples, gait transition support, and regression tests for planted feet. Please describe a reproducible issue and add a test for changes.

## License

MIT. See LICENSE.
