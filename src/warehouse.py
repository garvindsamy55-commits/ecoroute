"""
EcoRoute: Energy-Aware Robot Navigation
Module: warehouse.py
Purpose: Warehouse Environment Definition, Layout Generation, and Clearance Field Mapping.
"""

from enum import Enum
import json
from typing import Dict, List, Optional, Set, Tuple
import numpy as np


class LayoutType(Enum):
    """Enumeration of pre-configured warehouse environments."""
    SMALL_DEPOT = "small_depot"
    STANDARD_AISLES = "standard_aisles"
    CLUTTERED_MAZE = "cluttered_maze"
    NARROW_BOTTLENECK = "narrow_bottleneck"
    CUSTOM = "custom"


class WarehouseEnvironment:
    """
    2D Grid-based representation of an industrial warehouse.
    
    Grid Cell Values:
        0: Free pathway (traversable)
        1: Shelf / Permanent Obstacle (non-traversable)
    """

    def __init__(
        self,
        width: int,
        height: int,
        start: Tuple[int, int],
        goal: Tuple[int, int],
        obstacles: Optional[Set[Tuple[int, int]]] = None,
        layout_name: str = "custom"
    ):
        """
        Initialize the warehouse environment.
        
        Args:
            width: Number of grid columns (X dimension).
            height: Number of grid rows (Y dimension).
            start: Starting coordinate (x, y).
            goal: Target delivery/pickup coordinate (x, y).
            obstacles: Set of (x, y) tuples representing blocked cells.
            layout_name: Human-readable identifier.
        """
        self.width = width
        self.height = height
        self.start = start
        self.goal = goal
        self.layout_name = layout_name
        self.grid = np.zeros((height, width), dtype=np.int32)
        
        self.obstacles: Set[Tuple[int, int]] = set()
        if obstacles:
            for x, y in obstacles:
                if 0 <= x < self.width and 0 <= y < self.height:
                    self.obstacles.add((x, y))
                    self.grid[y, x] = 1

        # Validate start and goal are free
        if self.start in self.obstacles:
            raise ValueError(f"Start coordinate {self.start} lies inside an obstacle.")
        if self.goal in self.obstacles:
            raise ValueError(f"Goal coordinate {self.goal} lies inside an obstacle.")
            
        # Clearance field (distance to nearest obstacle)
        self.distance_field = self._compute_obstacle_distance_field()

    def is_valid(self, x: int, y: int) -> bool:
        """Check if grid cell (x, y) is within bounds and free from obstacles."""
        return (0 <= x < self.width and 
                0 <= y < self.height and 
                self.grid[y, x] == 0)

    def get_neighbors(self, x: int, y: int) -> List[Tuple[int, int, str]]:
        """
        Get valid orthogonal neighbors with their cardinal directions.
        
        Returns:
            List of tuples: (nx, ny, direction_str)
            Directions: 'N' (0, 1), 'S' (0, -1), 'E' (1, 0), 'W' (-1, 0)
        """
        moves = [
            (0, 1, "N"),   # Up in grid Y
            (1, 0, "E"),   # Right in grid X
            (0, -1, "S"),  # Down in grid Y
            (-1, 0, "W")   # Left in grid X
        ]
        
        valid_neighbors = []
        for dx, dy, direction in moves:
            nx, ny = x + dx, y + dy
            if self.is_valid(nx, ny):
                valid_neighbors.append((nx, ny, direction))
        return valid_neighbors

    def _compute_obstacle_distance_field(self) -> np.ndarray:
        """
        Precompute the Manhattan/Euclidean distance from every free cell 
        to the closest obstacle using multi-source Breadth-First Search (BFS).
        Boundary walls are also treated as boundaries/obstacles for safety.
        
        Returns:
            2D numpy array of shape (height, width) containing distance values.
        """
        dist_field = np.full((self.height, self.width), np.inf, dtype=np.float32)
        queue: List[Tuple[int, int]] = []
        
        # Enqueue all explicit obstacles and grid boundary walls
        for y in range(self.height):
            for x in range(self.width):
                if self.grid[y, x] == 1:
                    dist_field[y, x] = 0.0
                    queue.append((x, y))

        # Multi-source BFS for clearance distance computation
        head = 0
        while head < len(queue):
            cx, cy = queue[head]
            head += 1
            current_dist = dist_field[cy, cx]

            for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    # Step distance = 1.0 (Manhattan clearance)
                    if dist_field[ny, nx] > current_dist + 1.0:
                        dist_field[ny, nx] = current_dist + 1.0
                        queue.append((nx, ny))
                        
        # Account for border proximity (distance to grid edges)
        for y in range(self.height):
            for x in range(self.width):
                edge_dist = min(x + 1, self.width - x, y + 1, self.height - y)
                dist_field[y, x] = min(dist_field[y, x], float(edge_dist))

        return dist_field

    def get_clearance(self, x: int, y: int) -> float:
        """Return distance to closest obstacle/wall from (x, y)."""
        if 0 <= x < self.width and 0 <= y < self.height:
            return float(self.distance_field[y, x])
        return 0.0

    @classmethod
    def create_layout(cls, layout_type: LayoutType) -> "WarehouseEnvironment":
        """
        Factory method to generate structured benchmark warehouse environments.
        """
        if layout_type == LayoutType.SMALL_DEPOT:
            # 12x12 compact depot with two rack blocks
            width, height = 12, 12
            start = (1, 1)
            goal = (10, 10)
            obstacles: Set[Tuple[int, int]] = set()
            
            # Rack 1 (columns 3-4, rows 2-8)
            for x in (3, 4):
                for y in range(2, 9):
                    obstacles.add((x, y))
                    
            # Rack 2 (columns 7-8, rows 3-9)
            for x in (7, 8):
                for y in range(3, 10):
                    obstacles.add((x, y))
                    
            return cls(width, height, start, goal, obstacles, layout_type.value)

        elif layout_type == LayoutType.STANDARD_AISLES:
            # 24x18 fulfillment center with 4 shelving aisles
            width, height = 24, 18
            start = (1, 1)
            goal = (22, 16)
            obstacles = set()
            
            # Shelving racks separated by pathways (aisles)
            rack_columns = [(4, 5), (9, 10), (14, 15), (19, 20)]
            for col_left, col_right in rack_columns:
                # Top section
                for x in (col_left, col_right):
                    for y in range(2, 7):
                        obstacles.add((x, y))
                # Bottom section (creates a horizontal cross-aisle at y=7, 8, 9, 10)
                for x in (col_left, col_right):
                    for y in range(11, 16):
                        obstacles.add((x, y))
                        
            return cls(width, height, start, goal, obstacles, layout_type.value)

        elif layout_type == LayoutType.CLUTTERED_MAZE:
            # 20x20 warehouse with staggered storage pods and temporary pallet drops
            width, height = 20, 20
            start = (1, 1)
            goal = (18, 18)
            obstacles = set()
            
            # Staggered pods
            for x in range(3, 18, 4):
                for y in range(2, 17, 3):
                    obstacles.add((x, y))
                    obstacles.add((x + 1, y))
                    obstacles.add((x, y + 1))
                    obstacles.add((x + 1, y + 1))
                    
            # Ensure start and goal are clear
            obstacles.discard(start)
            obstacles.discard(goal)
            return cls(width, height, start, goal, obstacles, layout_type.value)

        elif layout_type == LayoutType.NARROW_BOTTLENECK:
            # 22x14 environment with a central wall that forces a choice:
            # Route A: High-clearance perimeter bypass with few turns
            # Route B: Direct narrow bottleneck with zero clearance and high collision risk
            width, height = 22, 14
            start = (2, 2)
            goal = (19, 11)
            obstacles = set()
            
            # Central dividing wall
            wall_x = 11
            for y in range(0, height):
                # Leave a narrow bottleneck at y = 6
                if y != 6:
                    obstacles.add((wall_x, y))
                    
            # Additional obstacles flanking the bottleneck to make it tight
            obstacles.add((wall_x - 1, 5))
            obstacles.add((wall_x - 1, 7))
            obstacles.add((wall_x + 1, 5))
            obstacles.add((wall_x + 1, 7))
            
            return cls(width, height, start, goal, obstacles, layout_type.value)

        else:
            raise ValueError(f"Unknown layout type: {layout_type}")

    def to_dict(self) -> Dict:
        """Export warehouse layout to a dictionary."""
        return {
            "layout_name": self.layout_name,
            "width": self.width,
            "height": self.height,
            "start": list(self.start),
            "goal": list(self.goal),
            "obstacles": [list(obs) for obs in sorted(self.obstacles)]
        }

    def save_to_file(self, filepath: str) -> None:
        """Persist warehouse layout configuration to JSON."""
        with open(filepath, "w") as f:
            json.dump(self.to_dict(), f, indent=2)

    @classmethod
    def load_from_file(cls, filepath: str) -> "WarehouseEnvironment":
        """Load warehouse layout configuration from JSON."""
        with open(filepath, "r") as f:
            data = json.load(f)
        obstacles = {tuple(obs) for obs in data["obstacles"]}
        return cls(
            width=data["width"],
            height=data["height"],
            start=tuple(data["start"]),
            goal=tuple(data["goal"]),
            obstacles=obstacles,
            layout_name=data.get("layout_name", "custom")
        )
