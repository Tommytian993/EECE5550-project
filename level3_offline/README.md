# Level 3 — dynamic blockage
Proof of concept for level 3.
The A* grid has 5 cm cells, eight-connected motion without corner cutting,
and conservative circular footprint inflation (0.449 m). Unknown cells
are treated as blocked. The new 1 m × 1 m box is placed at (5.5, 1.0) m
after the first goal. The remaining costs are recomputed from that goal,
using its cell center as the robot position. Nearest neighbor plus 2-opt
compares remaining orders; the baseline retains the original order but
recalculates obstacle-aware paths. Distance includes the completed prefix.
These are predicted geometric distances, not measured Gazebo robot motion.
No lidar, turning cost, acceleration, time or physical collisions simulated.
The map-based runs use the existing three goals, not nine. 
## Run
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python level3.py
python level3.py --start 10 0 --output results/start_b
python test_level3.py

The results directory contains calculated costs and route diagrams.
The controlled unit test changes one cost: retaining B -> C costs 12,
whereas C -> B costs 8. This is test data, not orchard results.
The map runs show that reoptimization can legitimately retain the same order.
Full Nav2 and Gazebo integration remains future work.
