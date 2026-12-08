"""
EcoRoute: Energy-Aware Robot Navigation
Module: robot.py
Purpose: Kinematic state tracking, heading updates, motion history, and collision safety checks.
"""

from enum import Enum
from typing import Dict, List, Optional, Tuple


class Direction(Enum):
    """Cardinal orientations for discrete 2D grid navigation."""
    NORTH = "N"
    EAST = "E"
    SOUTH = "S"
    WEST = "W"

    @classmethod
    def from_step(cls, dx: int, dy: int) -> "Direction":
        """Determine orientation based on coordinate displacement (dx, dy)."""
        if dx == 0 and dy > 0:
            return cls.NORTH
        elif dx == 0 and dy < 0:
            return cls.SOUTH
        elif dx > 0 and dy == 0:
            return cls.EAST
        elif dx < 0 and dy == 0:
            return cls.WEST
        raise ValueError(f"Invalid non-orthogonal displacement: dx={dx}, dy={dy}")

    @property
    def angle_degrees(self) -> int:
        """Standard compass angle in degrees (North = 90, East = 0, South = 270, West = 180)."""
        mapping = {
            Direction.EAST: 0,
            Direction.NORTH: 90,
            Direction.WEST: 180,
            Direction.SOUTH: 270,
        }
        return mapping[self]

    def rotation_angle_to(self, target: "Direction") -> int:
        """
        Calculate absolute turn angle (0, 90, or 180 degrees) to face target direction.
        """
        diff = abs(self.angle_degrees - target.angle_degrees)
        if diff == 270:
            return 90
        return diff


class RobotState:
    """Snapshot of robot state at a specific time step."""
    def __init__(
        self,
        step: int,
        x: int,
        y: int,
        direction: Direction,
        speed: float = 0.0,
        cumulative_distance: float = 0.0,
        cumulative_turns: int = 0,
        cumulative_accel_events: int = 0
    ):
        self.step = step
        self.x = x
        self.y = y
        self.direction = direction
        self.speed = speed
        self.cumulative_distance = cumulative_distance
        self.cumulative_turns = cumulative_turns
        self.cumulative_accel_events = cumulative_accel_events

    def to_tuple(self) -> Tuple[int, int, str]:
        """Convert to (x, y, direction_char) tuple."""
        return (self.x, self.y, self.direction.value)


class AutonomousRobot:
    """
    Simulation model of an Autonomous Mobile Robot (AMR) in a warehouse.
    
    Tracks kinematic motion, orientation changes, acceleration events,
    safety constraints, and step-by-step history.
    """

    def __init__(
        self,
        initial_position: Tuple[int, int],
        initial_direction: Direction = Direction.EAST,
        robot_id: str = "AMR-01"
    ):
        self.robot_id = robot_id
        self.initial_position = initial_position
        self.initial_direction = initial_direction
        
        # State variables
        self.x: int = initial_position[0]
        self.y: int = initial_position[1]
        self.direction: Direction = initial_direction
        self.current_speed: float = 0.0  # 0.0 = stopped, 1.0 = cruising
        
        # Cumulative tracking
        self.total_distance: float = 0.0
        self.turn_count: int = 0
        self.accel_events: int = 0
        
        # History log
        self.history: List[RobotState] = []
        self._record_state()

    def reset(self) -> None:
        """Reset robot to initial position and reset all cumulative statistics."""
        self.x = self.initial_position[0]
        self.y = self.initial_position[1]
        self.direction = self.initial_direction
        self.current_speed = 0.0
        self.total_distance = 0.0
        self.turn_count = 0
        self.accel_events = 0
        self.history = []
        self._record_state()

    def _record_state(self) -> None:
        """Append current state snapshot to history."""
        state = RobotState(
            step=len(self.history),
            x=self.x,
            y=self.y,
            direction=self.direction,
            speed=self.current_speed,
            cumulative_distance=self.total_distance,
            cumulative_turns=self.turn_count,
            cumulative_accel_events=self.accel_events
        )
        self.history.append(state)

    def move_to(self, nx: int, ny: int) -> Tuple[int, int, bool]:
        """
        Execute a 1-step move from current (x, y) to adjacent (nx, ny).
        
        Returns:
            (turn_angle, accel_count, success)
        """
        dx = nx - self.x
        dy = ny - self.y

        if abs(dx) + abs(dy) != 1:
            raise ValueError(f"Invalid single-step move from ({self.x}, {self.y}) to ({nx}, {ny})")

        new_dir = Direction.from_step(dx, dy)
        turn_angle = self.direction.rotation_angle_to(new_dir)
        
        accel_events_this_step = 0
        
        # Case 1: Robot must turn
        if turn_angle > 0:
            self.turn_count += 1
            # A turn requires decelerating to zero, rotating, then accelerating back to cruising speed
            if self.current_speed > 0.0:
                accel_events_this_step += 1  # Deceleration event before pivot
            accel_events_this_step += 1     # Acceleration event resuming linear motion
            self.current_speed = 1.0
        else:
            # Case 2: Continuing straight
            if self.current_speed == 0.0:
                accel_events_this_step += 1  # Initial start from stationary
                self.current_speed = 1.0

        self.accel_events += accel_events_this_step
        self.direction = new_dir
        self.x = nx
        self.y = ny
        self.total_distance += 1.0
        
        self._record_state()
        return turn_angle, accel_events_this_step, True

    def execute_trajectory(
        self,
        path: List[Tuple[int, int]]
    ) -> List[RobotState]:
        """
        Follow an ordered sequence of grid waypoints [(x0, y0), (x1, y1), ...].
        """
        self.reset()
        if not path or len(path) == 0:
            return self.history

        # If path start does not match robot position, relocate robot
        if path[0] != (self.x, self.y):
            self.initial_position = path[0]
            self.reset()

        for waypoint in path[1:]:
            self.move_to(waypoint[0], waypoint[1])

        # Final deceleration to full stop at target location
        if self.current_speed > 0.0:
            self.current_speed = 0.0
            self.accel_events += 1
            self._record_state()

        return self.history

    def get_summary(self) -> Dict:
        """Return quantitative metrics of the robot's completed movement."""
        return {
            "robot_id": self.robot_id,
            "final_position": (self.x, self.y),
            "final_direction": self.direction.value,
            "total_distance": self.total_distance,
            "total_turns": self.turn_count,
            "total_accel_events": self.accel_events,
            "steps_taken": len(self.history) - 1
        }
