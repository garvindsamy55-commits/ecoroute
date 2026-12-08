export type NavigationAlgorithm = 'ecoroute' | 'astar' | 'dijkstra';

export type RobotStatus = 'IDLE' | 'PLANNING' | 'NAVIGATING' | 'OBSTACLE_DETECTED' | 'REROUTING' | 'ARRIVED' | 'CHARGING';

export interface WarehouseNode {
  id: string;
  x: number;
  z: number;
  label: string;
  type: 'aisle' | 'intersection' | 'charging' | 'staging' | 'shipping' | 'rack_station';
}

export interface PathMetricResult {
  success: boolean;
  path: string[];
  coordinates: { x: number; z: number }[];
  distance: number;
  energy: number;
  turns: number;
  timeSeconds: number;
  breakdown: {
    distance: number;
    turning: number;
    acceleration: number;
    proximity: number;
  };
}

export interface TelemetryData {
  battery: number;
  currentSpeed: number;
  distanceTraveled: number;
  distanceRemaining: number;
  energyConsumed: number;
  turnsExecuted: number;
  status: RobotStatus;
  pose: {
    x: number;
    z: number;
    heading: number;
  };
}

export interface EnergyWeights {
  alpha: number; // Linear distance
  beta: number;  // Turn inertia
  gamma: number; // Acceleration/deceleration
  delta: number; // Clearance risk penalty
}
