"""
EcoRoute: Energy-Aware Robot Navigation
Module: energy_model.py
Purpose: Multi-Factor Energy Estimation Model for Autonomous Mobile Robots.
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import numpy as np

from src.warehouse import WarehouseEnvironment


@dataclass
class EnergyWeights:
    """
    Configurable weighting parameters for the multi-factor energy equation:
        E = alpha * D + beta * T + gamma * A + delta * R
        
    Units are expressed in Normalized Energy Units (NEU).
    """
    alpha: float = 1.0   # Cost per unit distance traveled (linear motion friction)
    beta: float = 2.5    # Cost per 90-degree turn (rotational inertia & angular friction)
    gamma: float = 1.5   # Cost per acceleration/deceleration transition event
    delta: float = 0.8   # Cost penalty multiplier for obstacle proximity / tight clearance
    safe_distance: float = 2.0  # Safety clearance threshold in grid units


class EnergyModel:
    """
    Multi-Factor Mathematical Energy Estimation Engine.
    
    Formula:
        E_total = alpha * D + beta * T + gamma * A + delta * R
        
    Assumptions & Disclaimers:
        1. All calculations use Normalized Energy Units (NEU), reflecting dynamic mechanical 
           work and controller effort rather than battery chemistry or electrical Ah.
        2. Turning involves stopping, in-place rotation (differential drive), and re-acceleration.
        3. Traveling within the obstacle safety margin (d < safe_distance) incurs quadratic
           penalties representing sensor polling, speed reduction, and micro-steering corrections.
    """

    def __init__(
        self,
        env: WarehouseEnvironment,
        weights: Optional[EnergyWeights] = None
    ):
        """
        Initialize energy model.
        
        Args:
            env: Warehouse environment providing obstacle clearance fields.
            weights: EnergyWeights configuration instance.
        """
        self.env = env
        self.weights = weights if weights is not None else EnergyWeights()

    def calculate_turn_energy(self, turn_angle_deg: int) -> float:
        """
        Compute energy spent rotating.
        90 degree turn = 1.0 turn unit.
        180 degree U-turn = 2.0 turn units.
        """
        if turn_angle_deg == 0:
            return 0.0
        turn_units = turn_angle_deg / 90.0
        return float(self.weights.beta * turn_units)

    def calculate_proximity_penalty(self, x: int, y: int) -> float:
        """
        Evaluate quadratic repulsive safety penalty at position (x, y).
        
        Penalty = max(0, d_safe - d_obs)^2
        """
        clearance = self.env.get_clearance(x, y)
        d_safe = self.weights.safe_distance
        if clearance < d_safe:
            violation = d_safe - clearance
            return float(violation ** 2)
        return 0.0

    def calculate_step_cost(
        self,
        from_coord: Tuple[int, int],
        from_dir: str,
        to_coord: Tuple[int, int],
        to_dir: str,
        is_cruising: bool = True
    ) -> Tuple[float, Dict[str, float]]:
        """
        Calculate the incremental energy cost of moving from one state to an adjacent state.
        
        Args:
            from_coord: (x0, y0)
            from_dir: Current heading ('N', 'S', 'E', 'W')
            to_coord: (x1, y1)
            to_dir: New heading ('N', 'S', 'E', 'W')
            is_cruising: Whether robot is already in motion
            
        Returns:
            (total_step_energy, component_breakdown_dict)
        """
        # 1. Distance cost
        dx = abs(to_coord[0] - from_coord[0])
        dy = abs(to_coord[1] - from_coord[1])
        distance = float(dx + dy)
        e_dist = self.weights.alpha * distance

        # 2. Heading change
        angles = {"E": 0, "N": 90, "W": 180, "S": 270}
        diff = abs(angles[from_dir] - angles[to_dir])
        if diff == 270:
            diff = 90
        turn_units = diff / 90.0
        e_turn = self.weights.beta * turn_units

        # 3. Acceleration / Deceleration events
        accel_events = 0
        if turn_units > 0:
            # Must decelerate to turn, then re-accelerate
            accel_events += 2 if is_cruising else 1
        elif not is_cruising:
            # Starting from rest
            accel_events += 1
        e_accel = self.weights.gamma * accel_events

        # 4. Proximity penalty at target cell
        raw_prox = self.calculate_proximity_penalty(to_coord[0], to_coord[1])
        e_prox = self.weights.delta * raw_prox

        total_step_energy = e_dist + e_turn + e_accel + e_prox

        breakdown = {
            "distance_energy": e_dist,
            "turn_energy": e_turn,
            "accel_energy": e_accel,
            "proximity_penalty": e_prox
        }
        return total_step_energy, breakdown

    def evaluate_path(
        self,
        path: List[Tuple[int, int]],
        initial_direction: str = "E"
    ) -> Dict:
        """
        Evaluate full multi-factor energy metrics for a given discrete path.
        
        Args:
            path: Sequence of (x, y) coordinates.
            initial_direction: Starting orientation of the robot.
            
        Returns:
            Dictionary with aggregated metrics:
                - total_energy: float (NEU)
                - distance: float
                - num_turns: int
                - accel_events: int
                - total_proximity_penalty: float
                - energy_breakdown: Dict[str, float]
                - step_energy_history: List[float]
        """
        if not path or len(path) <= 1:
            return {
                "total_energy": 0.0,
                "distance": 0.0,
                "num_turns": 0,
                "accel_events": 0,
                "total_proximity_penalty": 0.0,
                "energy_breakdown": {
                    "distance": 0.0,
                    "turning": 0.0,
                    "acceleration": 0.0,
                    "proximity": 0.0
                },
                "step_energy_history": []
            }

        total_distance = 0.0
        total_turns = 0
        total_accel_events = 0
        total_prox = 0.0
        
        current_dir = initial_direction
        is_cruising = False
        step_energies: List[float] = []

        angles = {"E": 0, "N": 90, "W": 180, "S": 270}

        for i in range(len(path) - 1):
            p0 = path[i]
            p1 = path[i + 1]

            # Determine motion step direction
            dx = p1[0] - p0[0]
            dy = p1[1] - p0[1]
            if dx == 1 and dy == 0:
                step_dir = "E"
            elif dx == -1 and dy == 0:
                step_dir = "W"
            elif dx == 0 and dy == 1:
                step_dir = "N"
            elif dx == 0 and dy == -1:
                step_dir = "S"
            else:
                step_dir = current_dir

            # Distance
            step_dist = abs(dx) + abs(dy)
            total_distance += step_dist

            # Turn
            diff = abs(angles[current_dir] - angles[step_dir])
            if diff == 270:
                diff = 90
            turn_units = diff / 90.0
            if turn_units > 0:
                total_turns += 1

            # Acceleration
            accel_step = 0
            if turn_units > 0:
                accel_step = 2 if is_cruising else 1
                is_cruising = True
            elif not is_cruising:
                accel_step = 1
                is_cruising = True

            total_accel_events += accel_step

            # Proximity
            prox_val = self.calculate_proximity_penalty(p1[0], p1[1])
            total_prox += prox_val

            # Step energy
            e_step = (
                self.weights.alpha * step_dist +
                self.weights.beta * turn_units +
                self.weights.gamma * accel_step +
                self.weights.delta * prox_val
            )
            step_energies.append(e_step)
            current_dir = step_dir

        # Final deceleration to rest at goal
        if is_cruising:
            total_accel_events += 1
            e_final_stop = self.weights.gamma * 1.0
            if step_energies:
                step_energies[-1] += e_final_stop

        # Aggregated component energies
        e_dist_total = self.weights.alpha * total_distance
        e_turn_total = self.weights.beta * float(total_turns)
        e_accel_total = self.weights.gamma * float(total_accel_events)
        e_prox_total = self.weights.delta * total_prox
        
        total_energy = e_dist_total + e_turn_total + e_accel_total + e_prox_total

        return {
            "total_energy": round(total_energy, 4),
            "distance": float(total_distance),
            "num_turns": total_turns,
            "accel_events": total_accel_events,
            "total_proximity_penalty": round(total_prox, 4),
            "energy_breakdown": {
                "distance": round(e_dist_total, 4),
                "turning": round(e_turn_total, 4),
                "acceleration": round(e_accel_total, 4),
                "proximity": round(e_prox_total, 4)
            },
            "step_energy_history": step_energies
        }
