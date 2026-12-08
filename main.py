"""
EcoRoute: Energy-Aware Robot Navigation
Main Demonstration & Benchmarking Orchestrator
"""

import os
import sys

# Ensure local project directory is in python module search path
sys.path.insert(0, os.path.abspath(os.path.dirname(__file__)))
os.environ.setdefault("MPLCONFIGDIR", os.path.join(os.path.abspath(os.path.dirname(__file__)), "results"))

from src.warehouse import WarehouseEnvironment, LayoutType
from src.robot import AutonomousRobot, Direction
from src.astar import AStarPlanner
from src.energy_model import EnergyModel, EnergyWeights
from src.ecoroute import EcoRoutePlanner
from src.simulation import WarehouseVisualizer
from src.evaluation import PerformanceEvaluator


def print_banner():
    banner = """
    ======================================================================
         ___           ____             __       
        / _/_______   / __ \___  __  __/ /____   
       / // ___/ _ \ / /_/ / _ \/ / / / __/ _ \  
      / // /__/ (_) / _, _/ (_) / /_/ / /_/  __/  
     /___\___/\___//_/ |_|\___/\__,_/\__/\___/   
                                                 
       EcoRoute: Energy-Aware Robot Navigation System
       Course: Artificial Intelligence for Robotics
    ======================================================================
    """
    print(banner)


def run_demonstration():
    print_banner()

    results_dir = os.path.join(os.path.dirname(__file__), "results")
    os.makedirs(results_dir, exist_ok=True)

    print("\n[PHASE 1] Initializing Industrial Warehouse Environment...")
    env = WarehouseEnvironment.create_layout(LayoutType.NARROW_BOTTLENECK)
    print(f" -> Layout Loaded: {env.layout_name.upper()} ({env.width}x{env.height} grid)")
    print(f" -> AMR Start Coordinate : {env.start}")
    print(f" -> Delivery Destination  : {env.goal}")
    print(f" -> Total Blocked Cells   : {len(env.obstacles)}")

    weights = EnergyWeights(alpha=1.0, beta=2.5, gamma=1.5, delta=0.8, safe_distance=2.0)
    energy_engine = EnergyModel(env, weights)

    print("\n[PHASE 2] Executing Conventional A* Shortest-Path Baseline...")
    astar_planner = AStarPlanner(env)
    a_res = astar_planner.plan()
    a_eval = energy_engine.evaluate_path(a_res["path"], initial_direction="E")
    a_res["total_energy"] = a_eval["total_energy"]
    print(f" -> A* Status           : {'SUCCESS' if a_res['success'] else 'FAILED'}")
    print(f" -> Path Length         : {a_res['path_length']:.1f} meters")
    print(f" -> Number of Turns     : {a_res['num_turns']}")
    print(f" -> Estimated Energy    : {a_eval['total_energy']:.2f} NEU")
    print(f" -> Planning Time       : {a_res['execution_time_ms']:.2f} ms")

    print("\n[PHASE 3] Executing EcoRoute Energy-Aware State-Space Planner...")
    eco_planner = EcoRoutePlanner(env, weights)
    e_res = eco_planner.plan(initial_direction="E")
    print(f" -> EcoRoute Status     : {'SUCCESS' if e_res['success'] else 'FAILED'}")
    print(f" -> Path Length         : {e_res['distance']:.1f} meters")
    print(f" -> Number of Turns     : {e_res['num_turns']}")
    print(f" -> Estimated Energy    : {e_res['total_energy']:.2f} NEU")
    print(f" -> Planning Time       : {e_res['execution_time_ms']:.2f} ms")
    print(f" -> Energy Breakdown    : {e_res['energy_breakdown']}")

    savings = ((a_eval["total_energy"] - e_res["total_energy"]) / a_eval["total_energy"]) * 100.0
    print(f"\n >>> EcoRoute Energy Reduction: {savings:+.2f}% <<<")

    print("\n[PHASE 4] Simulating Autonomous Mobile Robot (AMR) Trajectory...")
    robot = AutonomousRobot(initial_position=env.start, initial_direction=Direction.EAST)
    robot.execute_trajectory(e_res["path"])
    summary = robot.get_summary()
    print(f" -> Robot Execution Summary: {summary}")

    print("\n[PHASE 5] Generating Visual Visualizations and Telemetry...")
    visualizer = WarehouseVisualizer(env)
    
    comp_img_path = os.path.join(results_dir, "route_comparison_narrow_bottleneck.png")
    visualizer.plot_comparison(a_res, e_res, save_path=comp_img_path)
    print(f" -> Route Comparison Graphic saved to: {comp_img_path}")

    anim_path = os.path.join(results_dir, "robot_navigation_telemetry.html")
    visualizer.animate_navigation(e_res, a_res, save_path=anim_path)
    print(f" -> Interactive Robot Animation saved to: {anim_path}")

    print("\n[PHASE 6] Running Multi-Environment Benchmark Evaluation...")
    evaluator = PerformanceEvaluator(weights)
    evaluator.run_benchmark_suite()

    # Generate layout graphics for each benchmark layout
    for lt in [LayoutType.SMALL_DEPOT, LayoutType.STANDARD_AISLES, LayoutType.CLUTTERED_MAZE]:
        bench_env = WarehouseEnvironment.create_layout(lt)
        b_a = AStarPlanner(bench_env).plan()
        b_ae = EnergyModel(bench_env, weights).evaluate_path(b_a["path"], "E")
        b_a["total_energy"] = b_ae["total_energy"]
        b_e = EcoRoutePlanner(bench_env, weights).plan(initial_direction="E")
        b_vis = WarehouseVisualizer(bench_env)
        b_vis.plot_comparison(b_a, b_e, save_path=os.path.join(results_dir, f"route_comparison_{lt.value}.png"))

    csv_path = os.path.join(results_dir, "benchmark_metrics.csv")
    evaluator.export_csv(csv_path)
    print(f" -> Benchmark CSV exported to: {csv_path}")

    bench_img_path = os.path.join(results_dir, "benchmark_charts.png")
    evaluator.plot_benchmark_charts(save_path=bench_img_path)
    print(f" -> Comparative Benchmark Charts saved to: {bench_img_path}")

    print("\n[SUMMARY RESULTS TABLE]")
    print(evaluator.generate_summary_table_markdown())
    print("\n======================================================================")
    print(" EcoRoute Simulation and Evaluation Completed Successfully!")
    print("======================================================================\n")


if __name__ == "__main__":
    run_demonstration()
