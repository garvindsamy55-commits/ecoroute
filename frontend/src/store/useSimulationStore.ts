import { create } from 'zustand';
import { NavigationAlgorithm, PathMetricResult, RobotStatus, TelemetryData, EnergyWeights } from '../types';

interface SimulationState {
  algorithm: NavigationAlgorithm;
  startNodeId: string;
  goalNodeId: string;
  isRunning: boolean;
  isPaused: boolean;
  simSpeed: number;
  cameraMode: 'isometric' | 'top' | 'follow';
  weights: EnergyWeights;
  obstacles: Set<string>;
  
  telemetry: TelemetryData;
  ecoRouteResult: PathMetricResult | null;
  shortestResult: PathMetricResult | null;

  setAlgorithm: (algo: NavigationAlgorithm) => void;
  setStartNodeId: (id: string) => void;
  setGoalNodeId: (id: string) => void;
  setSimSpeed: (speed: number) => void;
  setCameraMode: (mode: 'isometric' | 'top' | 'follow') => void;
  startSimulation: () => void;
  pauseSimulation: () => void;
  resumeSimulation: () => void;
  resetSimulation: () => void;
  setWeights: (weights: Partial<EnergyWeights>) => void;
  addObstacle: (nodeId: string) => void;
  clearObstacles: () => void;
  updateTelemetry: (data: Partial<TelemetryData>) => void;
  setRouteResults: (eco: PathMetricResult, shortest: PathMetricResult) => void;
}

export const useSimulationStore = create<SimulationState>((set) => ({
  algorithm: 'ecoroute',
  startNodeId: 'CHARGE_BAY',
  goalNodeId: 'Rack_D-08',
  isRunning: false,
  isPaused: false,
  simSpeed: 1.0,
  cameraMode: 'isometric',
  weights: {
    alpha: 1.0,
    beta: 2.5,
    gamma: 1.5,
    delta: 0.8,
  },
  obstacles: new Set<string>(),

  telemetry: {
    battery: 100.0,
    currentSpeed: 0.0,
    distanceTraveled: 0.0,
    distanceRemaining: 26.0,
    energyConsumed: 0.0,
    turnsExecuted: 0,
    status: 'IDLE',
    pose: { x: -21, z: 15, heading: 0 },
  },

  ecoRouteResult: null,
  shortestResult: null,

  setAlgorithm: (algorithm) => set({ algorithm }),
  setStartNodeId: (startNodeId) => set({ startNodeId }),
  setGoalNodeId: (goalNodeId) => set({ goalNodeId }),
  setSimSpeed: (simSpeed) => set({ simSpeed }),
  setCameraMode: (cameraMode) => set({ cameraMode }),
  startSimulation: () => set((state) => ({ isRunning: true, isPaused: false, telemetry: { ...state.telemetry, status: 'NAVIGATING' } })),
  pauseSimulation: () => set((state) => ({ isPaused: true, telemetry: { ...state.telemetry, status: 'IDLE' } })),
  resumeSimulation: () => set((state) => ({ isPaused: false, telemetry: { ...state.telemetry, status: 'NAVIGATING' } })),
  resetSimulation: () => set((state) => ({
    isRunning: false,
    isPaused: false,
    obstacles: new Set(),
    telemetry: {
      battery: 100.0,
      currentSpeed: 0.0,
      distanceTraveled: 0.0,
      distanceRemaining: 26.0,
      energyConsumed: 0.0,
      turnsExecuted: 0,
      status: 'IDLE',
      pose: { x: -21, z: 15, heading: 0 },
    }
  })),
  setWeights: (newWeights) => set((state) => ({ weights: { ...state.weights, ...newWeights } })),
  addObstacle: (nodeId) => set((state) => {
    const next = new Set(state.obstacles);
    next.add(nodeId);
    return { obstacles: next };
  }),
  clearObstacles: () => set({ obstacles: new Set() }),
  updateTelemetry: (data) => set((state) => ({ telemetry: { ...state.telemetry, ...data } })),
  setRouteResults: (eco, shortest) => set({ ecoRouteResult: eco, shortestResult: shortest }),
}));
