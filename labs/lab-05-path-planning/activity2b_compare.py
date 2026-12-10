import time
import numpy as np
import matplotlib.pyplot as plt
import activity2_rrt
from activity1_astar import a_star_search
from activity2_rrt import rrt_nd

# ==============================================================================
# Activity 2b: A* and RRT on the Same Map
# ==============================================================================
# Goal: run both planners on Activity 1's map and compare path length, the work
#       each one does (cells explored / tree nodes) and run time.
#
# A* works on grid CELLS (row, col). RRT works on continuous POINTS (x, y).
# To use the same map, RRT needs a collision check that turns a point into
# the cell it lies in:   x = column,  y = row.
#
#      col 0   col 1   col 2
#     +-------+-------+-------+  y = 0
#     |       |       |       |
#     +-------+-------+-------+  y = 1      the point (x, y) = (1.5, 0.5)
#     |       |       |       |             lies in cell (row 0, col 1)
#     +-------+-------+-------+  y = 2
#   x = 0   x = 1   x = 2   x = 3
#
# Complete TODO 1 and TODO 2, then run the file once for each seed.
# ==============================================================================

activity2_rrt.SEED = 42          # change this for each run

# Activity 1's map: 20 x 20 cells, 1 = obstacle (the same map as activity1_astar.py)
grid = np.zeros((20, 20))
grid[5:15, 5] = 1
grid[5, 5:15] = 1
grid[15, 10:18] = 1
grid[10:18, 15] = 1


def grid_collision(q):
    """
    True if the point q = (x, y) is outside the grid or inside an obstacle cell.

    x is the column and y is the row: cell (row, col) covers
    col <= x < col + 1 and row <= y < row + 1.
    """
    x, y = q[0], q[1]
    # TODO 1: return True if (x, y) is outside the 20 x 20 grid,
    #         otherwise return True only if its cell is an obstacle.
    # 💡 Hint: int(3.7) is 3, so int(x) is the column. Index the grid as grid[row, col].
    return False


# --- Check TODO 1 before planning ------------------------------------------
if grid_collision((2.5, 2.5)):
    print("❌ TODO 1: (2.5, 2.5) is in free cell (2, 2) but grid_collision says it collides.")
elif not grid_collision((5.5, 9.5)):
    print("❌ TODO 1: (5.5, 9.5) is in wall cell (9, 5) but grid_collision says it is free.")
elif not grid_collision((-0.5, 3.0)) or not grid_collision((20.0, 3.0)):
    print("❌ TODO 1: points outside the grid must count as collisions (20.0 is already outside).")
else:
    print("✅ TODO 1: grid_collision passes the checks.")

# --- A*, timed ---------------------------------------------------------------
t0 = time.perf_counter()
path_a, explored = a_star_search(grid, (2, 2), (18, 18))
time_a = time.perf_counter() - t0

# --- RRT from the centre of cell (2, 2) to the centre of cell (18, 18), timed ---
t0 = time.perf_counter()
path_r, nodes = rrt_nd(start=[2.5, 2.5], goal=[18.5, 18.5], collision_fn=grid_collision,
                       bounds=[(0, 20), (0, 20)], step_size=0.5, goal_bias=0.10, max_iter=5000)
time_r = time.perf_counter() - t0

# TODO 2: path lengths, in cells.
#   A*  : the number of MOVES along path_a (a path through 3 cells has 2 moves).
#   RRT : path_r is a list of points; add up the lengths of the straight
#         segments between neighbouring points.
# 💡 Hint: np.linalg.norm(np.array(b) - np.array(a)) is the distance from a to b.
len_a = 0
len_r = 0.0

# --- Check TODO 2 ------------------------------------------------------------
if path_a and len_a in (0, len(path_a)):
    print("❌ TODO 2: len_a should be the number of moves along path_a, not 0 and not the number of cells.")
elif path_r and len_r < np.linalg.norm(np.array(path_r[-1]) - np.array(path_r[0])):
    print("❌ TODO 2: len_r is shorter than the straight line from start to goal; add up every segment.")

print(f"A*  : length {len_a} cells, {len(explored)} cells explored, {time_a * 1000:.1f} ms")
if path_r:
    print(f"RRT : length {len_r:.2f} cells, {len(nodes)} tree nodes, {time_r * 1000:.1f} ms")
else:
    print(f"RRT : no path in 5000 iterations ({len(nodes)} tree nodes, {time_r * 1000:.1f} ms)")

# --- Both paths on the map (given) ---------------------------------------------
plt.figure(figsize=(6, 6))
plt.imshow(grid, cmap="Greys", extent=(0, 20, 20, 0))
for n in nodes:
    if n.parent is not None:
        plt.plot([n.parent.config[0], n.config[0]], [n.parent.config[1], n.config[1]],
                 color="#AED6F1", lw=0.6)
plt.plot([c + 0.5 for r, c in path_a], [r + 0.5 for r, c in path_a],
         color="#E74C3C", lw=2.5, label=f"A* ({len_a} cells)")
if path_r:
    plt.plot([q[0] for q in path_r], [q[1] for q in path_r],
             color="#27AE60", lw=2.5, label=f"RRT ({len_r:.1f} cells)")
plt.legend(loc="upper right")
plt.title(f"A* and RRT on the same map (seed {activity2_rrt.SEED})")
plt.savefig(f"compare_seed{activity2_rrt.SEED}.png", dpi=120, bbox_inches="tight")
# activity2_rrt switches matplotlib to file-only output, so open the saved image to see the plot
print(f"[VIZ] Saved → compare_seed{activity2_rrt.SEED}.png (open it to see both paths)")
