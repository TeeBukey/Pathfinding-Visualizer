# Pathfinding Visualizer

A Python-based pathfinding visualizer demonstrating **Breadth-First Search (BFS)** and **A*** search on a grid with obstacles.

## Features

* 20×20 grid
* Obstacles and maze-like paths
* BFS and A* search
* Manhattan-distance heuristic
* Animated search visualization
* Path reconstruction
* Algorithm performance comparison

## Algorithms

### Breadth-First Search

BFS explores nodes systematically and guarantees the shortest path when all movement costs are equal.

### A* Search

A* uses the function:

```text
f(n) = g(n) + h(n)
```

where `g(n)` is the cost from the start and `h(n)` is the estimated distance to the goal.

This project uses Manhattan distance:

```text
h(n) = |row_goal - row_current| + |col_goal - col_current|
```

## Results

Example results on the included 20×20 grid:

| Algorithm | Path Length | Nodes Explored |
| --------- | ----------: | -------------: |
| BFS       |          38 |            154 |
| A*        |          38 |            122 |

Both algorithms found the same optimal path, while A* explored fewer nodes by using the heuristic to guide the search.

## Technologies

* Python
* Matplotlib
* `collections.deque`
* `heapq`

## Running the Project

```bash
git clone https://github.com/TeeBukey/Pathfinding-Visualizer.git
cd Pathfinding-Visualizer
pip3 install matplotlib
python3 pathfinding.py
```

## What I Learned

This project provided hands-on practice with:

* Graph search
* BFS and A*
* Heuristics
* Priority queues
* Path reconstruction
* Algorithm performance analysis
* Git and GitHub

## Future Improvements

* Interactive grid editing
* Algorithm selection
* Uniform-Cost Search
* Additional heuristics
* Random maze generation
* Adjustable animation speed
