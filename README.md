# Shortest Path -- Curvature-Aware Pathfinding

Implementation of the research paper:

**Minimizing Road Curvature Through Parallel Computing in Pathfinding
Algorithms**

Published in\
**2025 International Conference Automatics and Informatics (ICAI)**\
Varna, Bulgaria --- October 9--11, 2025\
DOI: https://doi.org/10.1109/ICAI67591.2025.11324080

------------------------------------------------------------------------

# Overview

This repository contains an implementation of a **curvature-aware
pathfinding algorithm** designed to compute smoother routes in road
networks.

Traditional pathfinding algorithms optimize only for **distance**, which
may produce routes with many sharp turns. This project modifies the
**A\*** search algorithm to minimize the **total turning angle along a
route**, producing smoother paths that better reflect realistic road
navigation.

The project also explores **parallel computing techniques** to improve
performance when computing routes involving multiple waypoints.

------------------------------------------------------------------------

# Key Features

-   Curvature-aware pathfinding using a modified **A\*** algorithm\
-   Optimization based on **total turning angle cost**
-   Support for **multi‑waypoint path computation**
-   **Parallel path segment computation**
-   Experimental evaluation of performance vs overhead

------------------------------------------------------------------------

# Algorithm

The algorithm extends classical A\* pathfinding by adding a
**turning-angle cost component**.

### Cost Function

    Total Cost = Distance Cost + Turning Angle Cost

Where:

-   **Distance Cost** -- traditional edge weight\
-   **Turning Angle Cost** -- angle between consecutive edges in the
    path

This encourages paths with:

-   fewer sharp turns
-   smoother navigation
-   more realistic road routes

------------------------------------------------------------------------

# Parallel Pathfinding

For routes with multiple waypoints, the algorithm divides the problem
into **independent segments**.

Example route:

    A → B → C → D

Parallel computation:

    Thread 1: A → B
    Thread 2: B → C
    Thread 3: C → D

This allows multiple path searches to run simultaneously on different
CPU threads.

------------------------------------------------------------------------

# Experimental Results

Experiments show:

  -----------------------------------------------------------------------
  Scenario                            Observation
  ----------------------------------- -----------------------------------
  Curvature-aware routing             Reduced total turning angles

  Parallel waypoint segmentation      Improved performance with many
                                      waypoints

  Two‑waypoint case                   Parallel overhead may reduce speed
                                      gains
  -----------------------------------------------------------------------

The results highlight the importance of **balancing parallelization
benefits with computational overhead**.

------------------------------------------------------------------------

# Repository Structure

    Shortest-Path
    │
    ├── src/              # Pathfinding implementation
    ├── data/             # Graph or map data
    ├── experiments/      # Testing scripts
    ├── results/          # Experimental outputs
    └── README.md

------------------------------------------------------------------------

# Installation

Clone the repository:

``` bash
git clone https://github.com/FilipBosilkov/Shortest-Path.git
cd Shortest-Path
```

------------------------------------------------------------------------

# Usage

Example workflow:

    1. Load the road network graph
    2. Select start and destination nodes
    3. Run curvature-aware A* search
    4. Compute path segments in parallel (optional)
    5. Retrieve final optimized route

------------------------------------------------------------------------

# Applications

This method is useful in domains such as:

-   Autonomous vehicle navigation
-   Robotics path planning
-   Road navigation systems
-   UAV route planning
-   Logistics and delivery optimization

------------------------------------------------------------------------

# Citation

If you use this code in your research, please cite:

``` bibtex
@inproceedings{bosilkov2025curvature,
  title={Minimizing Road Curvature Through Parallel Computing in Pathfinding Algorithms},
  booktitle={2025 International Conference Automatics and Informatics (ICAI)},
  year={2025},
  doi={10.1109/ICAI67591.2025.11324080},
  address={Varna, Bulgaria}
}
```

------------------------------------------------------------------------

# License

This project is released under the **MIT License** unless stated
otherwise.
