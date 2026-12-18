"""Write an original curved-path example to stdout as CSV (no external assets)."""
import csv
import sys
from roadstep import Road, Waypoint, sample_walk

road = Road([
    Waypoint(115, 565, 1.0),
    Waypoint(320, 520, .87),
    Waypoint(440, 425, .65),
    Waypoint(590, 405, .57),
    Waypoint(735, 320, .37),
])
writer = csv.writer(sys.stdout)
writer.writerow(["frame", "root_x", "root_y", "scale", "left_x", "left_y", "left_planted", "right_x", "right_y", "right_planted"])
for frame in range(169):
    w = sample_walk(road, frame / 24, 7, step_length=62, hip_width=12, lift=13)
    l, r = w["left_foot"], w["right_foot"]
    writer.writerow([frame, w["root_x"], w["root_y"], w["scale"], l["x"], l["y"], int(l["planted"]), r["x"], r["y"], int(r["planted"])])
