# Autonomous Vehicle Path Planning

## Project Overview

This project explores graph-based path planning algorithms
for autonomous vehicle navigation using real-world road networks.

Dijkstra's algorithm and A* search are implemented in Python
and studied using urban road networks of Turin and Aosta, Italy.

## Academic Context

- University: Politecnico di Torino
- Course: Technologies for Autonomous Vehicle
- Project Type: Academic Project

## Algorithms

- Dijkstra's Algorithm
- A* with Manhattan heuristic
- A* with Euclidean heuristic
- A* with Haversine heuristic

## Methodology

1. Extract driving networks from OpenStreetMap.
2. Construct weighted road graphs based on estimated travel time.
3. Randomly select start and destination nodes.
4. Implement and compare path planning algorithms.
5. Visualize calculated routes on urban road networks.

## Tools and Technologies

- Python
- OSMnx
- OpenStreetMap
- Graph Search Algorithms

## Repository Structure

| File | Description |
|------|-------------|
| Dijkstra.py | Dijkstra's algorithm implementation |
| Astar_primary.py | A* with different heuristics |
| Comparison.py | Comparative analysis of the algorithms |

## Installation

```bash
pip install osmnx
```

## Usage

```bash
python Comparison.py
```
## Results and Visualization

Example outputs of the path planning algorithms
on real-world road networks.

![Result 1](Screenshot%202026-12-25%20222634.png)

![Result 2](Screenshot%202026-12-25%20222656.png)

## Limitations

This is an academic implementation. Further validation
of heuristic admissibility, route optimality, and
consistent performance metrics is required.

## Author

Yeganeh Ezzati — Politecnico di Torino
