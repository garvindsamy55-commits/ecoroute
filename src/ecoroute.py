"""
EcoRoute: Energy-Aware Robot Navigation
Module: ecoroute.py
Purpose: State-Space (x, y, theta) Energy-Aware Intelligent Path Planner.
"""

import heapq
import time
from typing import Dict, List, Optional, Set, Tuple

from src.energy_model import EnergyModel, EnergyWeights
from src.warehouse import WarehouseEnvironment


class EcoRoutePlanner:
    """
    EcoRoute Intelligent Path Planner.
    
    Searches an expanded state-space S = {(x, y, theta)}, where:
        x, y: Discrete grid coordinates
        theta: Orientation in {'N', 'E', 'S', 'W'}
        
    Cost Function:
        c(s, s') = alpha * D + beta * T(theta, theta') + gamma * A + delta * R(x', y')
        
    Heuristic:
        h(s) = alpha * (|x - x_goal| + |y - y_goal|)
        Guaranteed admissible since extra turning, acceleration, and proximity costs >= 0.
    """

    def __init__(
        self,
        env: WarehouseEnvironment,
        weights: Optional[EnergyWeights] = None
    ):
        """
        Initialize EcoRoute planner.
        
        Args:
            env: WarehouseEnvironment instance.
            weights: EnergyWeights configuration instance.
        """
        self.env = env
        self.weights = weights if weights is not None else EnergyWeights()
        self.energy_model = EnergyModel(self.env, self.weights)

    def heuristic(self, coord: Tuple[int, int], goal_coord: Tuple[int, int]) -> float:
        """
        Admissible lower bound on remaining energy to reach goal coordinate.
        
        h(s) = alpha * ManhattanDistance(coord, goal_coord)
        """
        dx = abs(coord[0] - goal_coord[0])
        dy = abs(coord[1] - goal_coord[1])
        return float(self.weights.alpha * (dx + dy))

    def plan(
        self,
        start: Optional[Tuple[int, int]] = None,
        goal: Optional[Tuple[int, int]] = None,
        initial_direction: str = "E"
    ) -> Dict:
        """
        Find the optimal energy-aware path from start to goal considering robot orientation.
        
        Args:
            start: Start coordinate (x, y). Defaults to env.start.
            goal: Goal coordinate (x, y). Defaults to env.goal.
            initial_direction: Starting orientation ('N', 'E', 'S', 'W').
            
        Returns:
            Diagnostic dictionary containing path, total energy, breakdown, and benchmarks.
        """
        start_pt = start if start is not None else self.env.start
        goal_pt = goal if goal is not None else self.env.goal

        t_start = time.perf_counter()

        # State representation: (x, y, direction)
        start_state: Tuple[int, int, str] = (start_pt[0], start_pt[1], initial_direction)

        # Priority queue entries: (f_score, counter, state)
        counter = 0
        open_set: List[Tuple[float, int, Tuple[int, int, str]]] = []
        h_start = self.heuristic(start_pt, goal_pt)
        heapq.heappush(open_set, (h_start, counter, start_state))

        # g_score maps state (x, y, dir) -> minimal accumulated energy
        g_score: Dict[Tuple[int, int, str], float] = {start_state: 0.0}

        # Parent pointer mapping: child_state -> parent_state
        came_from: Dict[Tuple[int, int, str], Tuple[int, int, str]] = {}

        # Closed set for explored states
        closed_set: Set[Tuple[int, int, str]] = set()
        states_explored = 0

        goal_state_reached: Optional[Tuple[int, int, str]] = None

        while open_set:
            _, _, current_state = heapq.heappop(open_set)

            if current_state in closed_set:
                continue
            closed_set.add(current_state)
            states_explored += 1

            cx, cy, c_dir = current_state

            # Goal test: reached goal coordinate regardless of final arrival heading
            if (cx, cy) == goal_pt:
                goal_state_reached = current_state
                break

            # Explore 4-connected neighbors
            for nx, ny, move_dir in self.env.get_neighbors(cx, cy):
                neighbor_state: Tuple[int, int, str] = (nx, ny, move_dir)
                
                if neighbor_state in closed_set:
                    continue

                # Calculate incremental energy cost to transition from current_state to neighbor_state
                is_start_step = (current_state == start_state)
                is_cruising = not is_start_step
                step_energy, _ = self.energy_model.calculate_step_cost(
                    from_coord=(cx, cy),
                    from_dir=c_dir,
                    to_coord=(nx, ny),
                    to_dir=move_dir,
                    is_cruising=is_cruising
                )

                tentative_g = g_score[current_state] + step_energy

                if neighbor_state not in g_score or tentative_g < g_score[neighbor_state]:
                    came_from[neighbor_state] = current_state
                    g_score[neighbor_state] = tentative_g
                    h_score = self.heuristic((nx, ny), goal_pt)
                    f_score = tentative_g + h_score
                    counter += 1
                    heapq.heappush(open_set, (f_score, counter, neighbor_state))

        t_end = time.perf_counter()
        execution_time_ms = (t_end - t_start) * 1000.0

        if goal_state_reached is None:
            return {
                "success": False,
                "path": [],
                "state_path": [],
                "total_energy": 0.0,
                "distance": 0.0,
                "num_turns": 0,
                "accel_events": 0,
                "total_proximity_penalty": 0.0,
                "energy_breakdown": {},
                "states_explored": states_explored,
                "execution_time_ms": execution_time_ms
            }

        # Path reconstruction in (x, y, dir) state-space
        state_path: List[Tuple[int, int, str]] = [goal_state_reached]
        curr = goal_state_reached
        while curr in came_from:
            curr = came_from[curr]
            state_path.append(curr)
        state_path.reverse()

        # Extract 2D coordinate path
        path: List[Tuple[int, int]] = [(s[0], s[1]) for s in state_path]

        # Evaluate through comprehensive energy engine
        energy_eval = self.energy_model.evaluate_path(path, initial_direction=initial_direction)

        return {
            "success": True,
            "path": path,
            "state_path": state_path,
            "total_energy": energy_eval["total_energy"],
            "distance": energy_eval["distance"],
            "num_turns": energy_eval["num_turns"],
            "accel_events": energy_eval["accel_events"],
            "total_proximity_penalty": energy_eval["total_proximity_penalty"],
            "energy_breakdown": energy_eval["energy_breakdown"],
            "step_energy_history": energy_eval["step_energy_history"],
            "states_explored": states_explored,
            "execution_time_ms": execution_time_ms
        }
