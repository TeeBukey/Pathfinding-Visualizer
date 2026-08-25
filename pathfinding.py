from collections import deque
import heapq
import matplotlib.pyplot as plt


# ============================================================
# CREATE A 20 x 20 GRID
# ============================================================

ROWS = 20
COLS = 20

grid = [['.' for _ in range(COLS)] for _ in range(ROWS)]

grid[0][0] = 'S'
grid[19][19] = 'G'


# ============================================================
# OBSTACLES
# ============================================================

obstacles = [
    # Row 1
    (1, 1), (1, 2), (1, 3), (1, 4),
    (1, 6), (1, 7), (1, 8), (1, 9),
    (1, 11), (1, 12), (1, 13), (1, 14),
    (1, 16), (1, 17), (1, 18),

    # Row 2
    (2, 4),
    (2, 9),
    (2, 14),
    (2, 18),

    # Row 3
    (3, 4), (3, 5), (3, 6), (3, 7),
    (3, 9), (3, 10), (3, 11), (3, 12),
    (3, 14), (3, 15), (3, 16), (3, 17),

    # Row 4
    (4, 14),

    # Row 5
    (5, 1), (5, 2), (5, 3), (5, 4), (5, 5),
    (5, 6), (5, 7), (5, 8), (5, 9), (5, 10),
    (5, 11), (5, 12), (5, 13), (5, 14), (5, 15),

    # Row 7
    (7, 1), (7, 2), (7, 3), (7, 4), (7, 5),
    (7, 6), (7, 7), (7, 8), (7, 9), (7, 10),
    (7, 11), (7, 12), (7, 13), (7, 14), (7, 15),
    (7, 16),

    # Row 9
    (9, 0), (9, 1), (9, 2), (9, 3), (9, 4),
    (9, 5), (9, 6), (9, 7), (9, 8), (9, 9),
    (9, 10), (9, 11), (9, 12), (9, 13), (9, 14),
    (9, 15), (9, 16), (9, 17),

    # Row 11
    (11, 1), (11, 2), (11, 3), (11, 4), (11, 5),
    (11, 6), (11, 7), (11, 8), (11, 9), (11, 10),
    (11, 11), (11, 12), (11, 13), (11, 14), (11, 15),
    (11, 16), (11, 17), (11, 18),

    # Row 13
    (13, 0), (13, 1), (13, 2), (13, 3), (13, 4),
    (13, 5), (13, 6), (13, 7), (13, 8), (13, 9),
    (13, 10), (13, 11), (13, 12), (13, 13), (13, 14),
    (13, 15), (13, 16), (13, 17),

    # Row 15
    (15, 1), (15, 2), (15, 3), (15, 4), (15, 5),
    (15, 6), (15, 7), (15, 8), (15, 9), (15, 10),
    (15, 11), (15, 12), (15, 13), (15, 14), (15, 15),
    (15, 16), (15, 17), (15, 18),

    # Row 17
    (17, 0), (17, 1), (17, 2), (17, 3), (17, 4),
    (17, 5), (17, 6), (17, 7), (17, 8), (17, 9),
    (17, 10), (17, 11), (17, 12), (17, 13), (17, 14),
    (17, 15), (17, 16), (17, 17)
]


for row, col in obstacles:
    grid[row][col] = '#'


# ============================================================
# GET NEIGHBORS
# ============================================================

def get_neighbors(position, grid):

    row, col = position

    directions = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1)
    ]

    neighbors = []

    for dr, dc in directions:

        new_row = row + dr
        new_col = col + dc

        if 0 <= new_row < len(grid) and \
           0 <= new_col < len(grid[0]):

            if grid[new_row][new_col] != '#':
                neighbors.append((new_row, new_col))

    return neighbors


# ============================================================
# BFS
# ============================================================

def bfs(start, goal, grid):

    queue = deque([start])

    visited = {start}

    parent = {start: None}

    explored = 0

    while queue:

        current = queue.popleft()

        explored += 1

        if current == goal:
            break

        for neighbor in get_neighbors(current, grid):

            if neighbor not in visited:

                visited.add(neighbor)

                parent[neighbor] = current

                queue.append(neighbor)

    return parent, explored


# ============================================================
# MANHATTAN DISTANCE
# ============================================================

def manhattan_distance(position, goal):

    row1, col1 = position
    row2, col2 = goal

    return abs(row1 - row2) + abs(col1 - col2)


# ============================================================
# A*
# ============================================================

def astar(start, goal, grid):
    """A* Search using Manhattan distance."""

    queue = []

    heapq.heappush(queue, (0, start))

    parent = {start: None}

    g_cost = {start: 0}

    explored = []

    while queue:

        current_f, current = heapq.heappop(queue)

        # Avoid processing the same node more than once
        if current in explored:
            continue

        explored.append(current)

        if current == goal:
            break

        for neighbor in get_neighbors(current, grid):

            new_g_cost = g_cost[current] + 1

            if neighbor not in g_cost or new_g_cost < g_cost[neighbor]:

                g_cost[neighbor] = new_g_cost

                h_cost = manhattan_distance(
                    neighbor,
                    goal
                )

                f_cost = new_g_cost + h_cost

                heapq.heappush(
                    queue,
                    (f_cost, neighbor)
                )

                parent[neighbor] = current

    return parent, explored


# ============================================================
# RECONSTRUCT PATH
# ============================================================

def reconstruct_path(parent, start, goal):

    path = []

    current = goal

    while current is not None:

        path.append(current)

        current = parent[current]

    path.reverse()

    return path


# ============================================================
# MATPLOTLIB VISUALIZATION
# ============================================================

def visualize(grid, path, algorithm, explored):
    """Animate the algorithm exploring the grid."""

    rows = len(grid)
    cols = len(grid[0])

    fig, ax = plt.subplots(figsize=(10, 10))

    ax.set_xlim(0, cols)
    ax.set_ylim(rows, 0)

    ax.set_xticks(range(cols + 1))
    ax.set_yticks(range(rows + 1))

    ax.grid(True)

    # Draw obstacles
    for row in range(rows):

        for col in range(cols):

            if grid[row][col] == '#':

                ax.add_patch(
                    plt.Rectangle(
                        (col, row),
                        1,
                        1,
                        color='black'
                    )
                )
    # Draw start immediately
    ax.add_patch(
        plt.Rectangle(
            (0, 0),
            1,
            1,
            color='green'
        )
    )

    # Draw goal immediately
    ax.add_patch(
        plt.Rectangle(
            (cols - 1, rows - 1),
            1,
            1,
            color='red'
        )
    )

    plt.pause(0.5)

    # Animate explored cells
    for i, (row, col) in enumerate(explored):

        if grid[row][col] not in ['S', 'G']:

            ax.add_patch(
                plt.Rectangle(
                    (col, row),
                    1,
                    1,
                    color='lightblue'
                )
            )

        plt.pause(0.03)

    # Draw final path
    for row, col in path:

        if grid[row][col] not in ['S', 'G']:

            ax.add_patch(
                plt.Rectangle(
                    (col, row),
                    1,
                    1,
                    color='blue'
                )
            )

        plt.pause(0.05)

    # Add legend
    from matplotlib.patches import Patch

    legend_elements = [
        Patch(facecolor='green', label='Start'),
        Patch(facecolor='red', label='Goal'),
        Patch(facecolor='black', label='Obstacle'),
        Patch(facecolor='lightblue', label='Explored'),
        Patch(facecolor='blue', label='Final Path')
    ]

    ax.legend(
        handles=legend_elements,
        loc='upper center',
        bbox_to_anchor=(0.5, -0.03),
        ncol=5
    )


    ax.set_title(
        f"{algorithm} Pathfinding\n"
        f"Path Length: {len(path) - 1} | "
        f"Nodes Explored: {len(explored)}",
        fontsize=16
    )

    ax.set_xticklabels([])
    ax.set_yticklabels([])

    plt.show()


# ============================================================
# RUN BFS
# ============================================================

start = (0, 0)
goal = (19, 19)

bfs_parent, bfs_explored = bfs(
    start,
    goal,
    grid
)

bfs_path = reconstruct_path(
    bfs_parent,
    start,
    goal
)


print("=" * 50)
print("BFS")
print("=" * 50)

print("Path length:", len(bfs_path) - 1)
print("Nodes explored:", bfs_explored)


# ============================================================
# RUN A*
# ============================================================

astar_parent, astar_explored = astar(
    start,
    goal,
    grid
)

astar_path = reconstruct_path(
    astar_parent,
    start,
    goal
)


print("\n" + "=" * 50)
print("A*")
print("=" * 50)

print("Path length:", len(astar_path) - 1)
print("Nodes explored:", len(astar_explored))


# ============================================================
# VISUALIZE A*
# ============================================================

visualize(
    grid,
    astar_path,
    "A*",
    astar_explored
)