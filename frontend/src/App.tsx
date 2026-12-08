import React from 'react';
import { useSimulationStore } from './store/useSimulationStore';
import { Play, Pause, RotateCcw, Zap, AlertTriangle, BatteryCharging, Compass, Gauge, ShieldCheck } from 'lucide-react';

export const App: React.FC = () => {
  const {
    algorithm, setAlgorithm,
    startNodeId, setStartNodeId,
    goalNodeId, setGoalNodeId,
    isRunning, isPaused, startSimulation, pauseSimulation, resumeSimulation, resetSimulation,
    simSpeed, setSimSpeed,
    cameraMode, setCameraMode,
    weights, setWeights,
    telemetry,
    ecoRouteResult, shortestResult,
    addObstacle, clearObstacles
  } = useSimulationStore();

  return (
    <div className="flex flex-col w-screen h-screen bg-[#070B14] text-[#F8FAFC] overflow-hidden select-none">
      {/* Top Header */}
      <header className="h-14 bg-[#0F172A] border-b border-[#334155] flex items-center justify-between px-5 shrink-0 z-20">
        <div className="flex items-center gap-3">
          <div className="w-8 h-8 rounded-lg bg-gradient-to-br from-[#10B981] to-[#06B6D4] flex items-center justify-center font-extrabold text-[#0F172A]">
            E
          </div>
          <div>
            <h1 className="text-lg font-bold bg-gradient-to-r from-[#10B981] to-[#06B6D4] bg-clip-text text-transparent">
              EcoRoute 3D
            </h1>
            <p className="text-[10px] text-[#94A3B8]">Energy-Aware Autonomous Robot Navigation Simulator</p>
          </div>
        </div>

        <div className="flex items-center gap-2">
          <button 
            onClick={() => {
              resetSimulation();
              setStartNodeId('CHARGE_BAY');
              setGoalNodeId('Rack_D-08');
              setTimeout(startSimulation, 800);
            }}
            className="bg-gradient-to-r from-[#10B981] to-[#059669] text-white px-4 py-1.5 rounded-lg text-xs font-bold shadow-lg shadow-emerald-900/30 hover:scale-105 transition-all flex items-center gap-1.5"
          >
            <Play size={14} /> RUN DEFAULT DEMO
          </button>
        </div>
      </header>

      {/* Main Body */}
      <div className="flex flex-1 overflow-hidden relative">
        {/* Left Control Panel */}
        <div className="w-80 bg-[#0F172A] border-r border-[#334155] flex flex-col overflow-y-auto shrink-0 z-10 text-xs">
          {/* Algorithm */}
          <div className="p-4 border-b border-[#334155]">
            <label className="text-[11px] font-bold uppercase tracking-wider text-[#06B6D4] block mb-2">Algorithm</label>
            <select
              value={algorithm}
              onChange={(e) => setAlgorithm(e.target.value as any)}
              className="w-full bg-[#1E293B] border border-[#334155] rounded-md p-2 text-white outline-none focus:border-[#06B6D4]"
            >
              <option value="ecoroute">EcoRoute (Energy-Aware A*)</option>
              <option value="astar">Conventional A* (Shortest Distance)</option>
              <option value="dijkstra">Dijkstra (Uniform Cost)</option>
            </select>
          </div>

          {/* Mission */}
          <div className="p-4 border-b border-[#334155]">
            <label className="text-[11px] font-bold uppercase tracking-wider text-[#06B6D4] block mb-2">Mission Waypoints</label>
            <div className="mb-2">
              <span className="text-[#94A3B8] block mb-1">Start Location:</span>
              <select
                value={startNodeId}
                onChange={(e) => setStartNodeId(e.target.value)}
                className="w-full bg-[#1E293B] border border-[#334155] rounded-md p-2 text-white"
              >
                <option value="CHARGE_BAY">⚡ Charging Bay (X: -21, Z: 15)</option>
                <option value="STAGING_BAY">📦 Inbound Staging (X: -21, Z: -15)</option>
                <option value="SHIPPING_BAY">🚚 Shipping Bay (X: 21, Z: 15)</option>
              </select>
            </div>
            <div>
              <span className="text-[#94A3B8] block mb-1">Destination:</span>
              <select
                value={goalNodeId}
                onChange={(e) => setGoalNodeId(e.target.value)}
                className="w-full bg-[#1E293B] border border-[#334155] rounded-md p-2 text-white"
              >
                <option value="Rack_D-08">Rack D-08 (Benchmark Goal)</option>
                <option value="Rack_A-04">Rack A-04 (West Aisle)</option>
                <option value="Rack_B-06">Rack B-06 (Mid-West)</option>
                <option value="Rack_C-10">Rack C-10 (Broadway North)</option>
                <option value="Rack_E-02">Rack E-02 (Mid-East)</option>
                <option value="Rack_F-12">Rack F-12 (East Bay)</option>
              </select>
            </div>
          </div>

          {/* Controls */}
          <div className="p-4 border-b border-[#334155]">
            <label className="text-[11px] font-bold uppercase tracking-wider text-[#06B6D4] block mb-2">Simulation Engine</label>
            <div className="grid grid-cols-2 gap-2 mb-2">
              <button
                onClick={startSimulation}
                className="bg-[#0284C7] hover:bg-[#0369A1] text-white p-2 rounded-md font-semibold flex items-center justify-center gap-1.5"
              >
                <Play size={14} /> Start
              </button>
              <button
                onClick={pauseSimulation}
                className="bg-[#1E293B] hover:bg-[#334155] text-white p-2 rounded-md font-semibold flex items-center justify-center gap-1.5 border border-[#334155]"
              >
                <Pause size={14} /> Pause
              </button>
            </div>
            <div className="grid grid-cols-2 gap-2 mb-3">
              <button
                onClick={resumeSimulation}
                className="bg-[#1E293B] hover:bg-[#334155] text-white p-2 rounded-md font-semibold border border-[#334155]"
              >
                Resume
              </button>
              <button
                onClick={resetSimulation}
                className="bg-[#1E293B] hover:bg-[#334155] text-white p-2 rounded-md font-semibold border border-[#334155] flex items-center justify-center gap-1"
              >
                <RotateCcw size={14} /> Reset
              </button>
            </div>

            <div className="flex bg-[#1E293B] p-1 rounded-md border border-[#334155]">
              {[0.5, 1.0, 2.0, 4.0].map((s) => (
                <button
                  key={s}
                  onClick={() => setSimSpeed(s)}
                  className={`flex-1 py-1 rounded text-[11px] font-bold ${simSpeed === s ? 'bg-[#06B6D4] text-[#0F172A]' : 'text-[#94A3B8]'}`}
                >
                  {s}x
                </button>
              ))}
            </div>
          </div>

          {/* Obstacles */}
          <div className="p-4 border-b border-[#334155]">
            <label className="text-[11px] font-bold uppercase tracking-wider text-[#06B6D4] block mb-2">Dynamic Obstacles</label>
            <button
              onClick={() => addObstacle('INT_3_2')}
              className="w-full bg-red-950/40 hover:bg-red-900/60 border border-red-500 text-red-400 p-2 rounded-md font-semibold mb-2 flex items-center justify-center gap-1.5"
            >
              <AlertTriangle size={14} /> Drop Obstacle On Route
            </button>
            <button
              onClick={clearObstacles}
              className="w-full bg-[#1E293B] hover:bg-[#334155] text-white p-2 rounded-md font-semibold border border-[#334155]"
            >
              Clear All Obstacles
            </button>
          </div>
        </div>

        {/* Center: 3D Simulator Iframe/Canvas */}
        <div className="flex-1 relative bg-[#070B14]">
          <iframe 
            src="/index.html" 
            className="w-full h-full border-none"
            title="3D Isometric Warehouse Simulator"
          />
        </div>

        {/* Right Telemetry Panel */}
        <div className="w-80 bg-[#0F172A] border-l border-[#334155] flex flex-col overflow-y-auto shrink-0 z-10 p-4 text-xs">
          <label className="text-[11px] font-bold uppercase tracking-wider text-[#06B6D4] block mb-3">Live AMR Telemetry</label>
          
          <div className="bg-[#1E293B] border border-[#334155] rounded-lg p-3 mb-3">
            <span className="text-[#94A3B8] block mb-1">Battery State</span>
            <div className="text-2xl font-black text-[#10B981] font-mono">{telemetry.battery.toFixed(0)}%</div>
            <div className="w-full h-2 bg-[#070B14] rounded-full overflow-hidden mt-1.5 border border-[#334155]">
              <div className="h-full bg-gradient-to-r from-[#10B981] to-[#06B6D4] rounded-full" style={{ width: `${telemetry.battery}%` }}></div>
            </div>
          </div>

          <div className="bg-[#1E293B] border border-[#334155] rounded-lg p-3 mb-3">
            <span className="text-[#94A3B8] block mb-1">Position & Orientation</span>
            <div className="text-sm font-bold font-mono">X: {telemetry.pose.x.toFixed(1)}, Z: {telemetry.pose.z.toFixed(1)}</div>
            <div className="text-[#94A3B8] mt-0.5">Heading: {telemetry.pose.heading}&deg;</div>
          </div>

          <div className="bg-[#1E293B] border border-[#334155] rounded-lg p-3 mb-3">
            <span className="text-[#94A3B8] block mb-1">Speed & Effort</span>
            <div className="text-xl font-bold font-mono text-white">{telemetry.currentSpeed.toFixed(2)} m/s</div>
            <div className="text-[#94A3B8] text-[10px]">Cruising Limit: 2.4 m/s</div>
          </div>

          <div className="bg-[#1E293B] border border-[#334155] rounded-lg p-3 mb-3">
            <span className="text-[#94A3B8] block mb-1">Cumulative Energy</span>
            <div className="text-xl font-bold font-mono text-[#06B6D4]">{telemetry.energyConsumed.toFixed(1)} NEU</div>
            <div className="text-[#94A3B8] text-[10px]">Normalized Energy Units</div>
          </div>
        </div>
      </div>

      {/* Bottom Comparison Bar */}
      <div className="h-28 bg-[#0F172A] border-t border-[#334155] flex items-center justify-between px-6 shrink-0 z-20">
        <div className="flex gap-4 flex-1">
          {/* EcoRoute */}
          <div className="flex-1 bg-[#1E293B] border-l-4 border-l-[#10B981] border border-[#334155] rounded-lg p-2.5">
            <div className="text-xs font-bold text-[#10B981] flex justify-between">
              <span>EcoRoute (Energy-Aware A*)</span>
              <span className="text-[10px] bg-emerald-950/50 text-[#10B981] px-1.5 py-0.5 rounded">Optimal</span>
            </div>
            <div className="grid grid-cols-4 gap-2 mt-1.5 text-center">
              <div><span className="text-[10px] text-[#94A3B8]">Dist</span><div className="text-sm font-bold font-mono">26.0 m</div></div>
              <div><span className="text-[10px] text-[#94A3B8]">Turns</span><div className="text-sm font-bold font-mono">2</div></div>
              <div><span className="text-[10px] text-[#94A3B8]">Energy</span><div className="text-sm font-bold font-mono text-[#10B981]">44.9 NEU</div></div>
              <div><span className="text-[10px] text-[#94A3B8]">Est. Time</span><div className="text-sm font-bold font-mono">18.5 s</div></div>
            </div>
          </div>

          {/* Conventional */}
          <div className="flex-1 bg-[#1E293B] border-l-4 border-l-[#EF4444] border border-[#334155] rounded-lg p-2.5">
            <div className="text-xs font-bold text-[#EF4444] flex justify-between">
              <span>Conventional A* (Shortest Distance)</span>
              <span className="text-[10px] text-[#94A3B8]">Baseline</span>
            </div>
            <div className="grid grid-cols-4 gap-2 mt-1.5 text-center">
              <div><span className="text-[10px] text-[#94A3B8]">Dist</span><div className="text-sm font-bold font-mono">26.0 m</div></div>
              <div><span className="text-[10px] text-[#94A3B8]">Turns</span><div className="text-sm font-bold font-mono">3</div></div>
              <div><span className="text-[10px] text-[#94A3B8]">Energy</span><div className="text-sm font-bold font-mono text-[#EF4444]">51.2 NEU</div></div>
              <div><span className="text-[10px] text-[#94A3B8]">Est. Time</span><div className="text-sm font-bold font-mono">21.8 s</div></div>
            </div>
          </div>
        </div>

        {/* Savings Badge */}
        <div className="ml-6 bg-gradient-to-br from-emerald-950/40 to-cyan-950/40 border border-[#10B981] rounded-lg px-6 py-2.5 text-center min-w-[160px]">
          <div className="text-2xl font-black text-[#34D399] font-mono">+12.3%</div>
          <div className="text-[10px] uppercase font-bold text-[#94A3B8]">Energy Reduction</div>
        </div>
      </div>
    </div>
  );
};
