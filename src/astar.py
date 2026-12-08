"""
EcoRoute: Energy-Aware Robot Navigation
Module: astar.py
Purpose: Baseline Conventional A* Path Planning (Pure Distance Minimization).
"""

import heapq
import time
from typing import Dict, List, Optional, Set, Tuple

from src.warehouse import WarehouseEnvironment


class AStarPlanner:
    """
    Conventional A* Path Planner.
    
    Operates strictly in 2D position space S = {(x, y)}.
    Minimizes cumulative geometric path distance without consideration of
    robot orientation, turning inertia, acceleration cycles, or obstacle clearance.
    """

    def __init__(self, env: WarehouseEnvironment):
        """
        Initialize the planner with warehouse environment.
        
        Args:
            env: WarehouseEnvironment instance.
        """
        self.env = env

    @staticmethod
    def heuristic(a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """
        Admissible Manhattan distance heuristic for 4-connected grid movement.
        h(n) = |x1 - x2| + |y1 - y2|
        """
        return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))

    def plan(
        self,
        start: Optional[Tuple[int, int]] = None,
        goal: Optional[Tuple[int, int]] = None
    ) -> Dict:
        """
        Compute the shortest path from start to goal.
        
        Returns:
            Dictionary containing:
                - 'success': bool
                - 'path': List[Tuple[int, int]]
                - 'path_length': float
                - 'num_turns': int
                - 'nodes_explored': int
                - 'execution_time_ms': float
        """
        start_pt = start if start is not None else self.env.start
        goal_pt = goal if goal is not None else self.env.goal

        t_start = time.perf_counter()

        # Priority queue stores tuples: (f_score, counter, current_node)
        counter = 0
        open_set: List[Tuple[float, int, Tuple[int, int]]] = []
        heapq.heappush(open_set, (self.heuristic(start_pt, goal_pt), counter, start_pt))

        # g_score maps node -> cheapest distance from start
        g_score: Dict[Tuple[int, int], float] = {start_pt: 0.0}

        # Parent pointers for path reconstruction
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        
        # Track visited nodes
        closed_set: Set[Tuple[int, int]] = set()
        nodes_explored = 0

        found = False

        while open_set:
            _, _, current = heapq.heappop(open_set)

            if current in closed_set:
                continue
            closed_set.add(current)
            nodes_explored += 1

            # Check goal condition
            if current == goal_pt:
                found = True
                break

            cx, cy = current
            # Explore 4-connected neighbors
            for nx, ny, _ in self.env.get_neighbors(cx, cy):
                neighbor = (nx, ny)
                if neighbor in closed_set:
                    continue

                tentative_g = g_score[current] + 1.0  # Unit step cost

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, goal_pt)
                    counter += 1
                    heapq.heappush(open_set, (f_score, counter, neighbor))

        t_end = time.perf_counter()
        execution_time_ms = (t_end - t_start) * 1000.0

        if not found:
            return {
                "success": False,
                "path": [],
                "path_length": 0.0,
                "num_turns": 0,
                "nodes_explored": nodes_explored,
                "execution_time_ms": execution_time_ms
            }

        # Reconstruct path
        path: List[Tuple[int, int]] = [goal_pt]
        curr = goal_pt
        while curr in came_from:
            curr = came_from[curr]
            path.append(curr)
        path.reverse()

        # Calculate turns in path
        num_turns = 0
        if len(path) >= 3:
            for i in range(1, len(path) - 1):
                p_prev = path[i - 1]
                p_curr = path[i]
                p_next = path[i + 1]
                dx1, dy1 = p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]
                dx2, dy2 = p_next[0] - p_curr[0], p_next[1] - p_curr[1]
                if (dx1, dy1) != (dx2, dy2):
                    num_turns += 1

        path_length = float(len(path) - 1) if path else 0.0

        return {
            "success": True,
            "path": path,
            "path_length": path_length,
            "num_turns": num_turns,
            "nodes_explored": nodes_explored,
            "execution_time_ms": execution_time_ms
        }
