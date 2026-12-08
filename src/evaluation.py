"""
EcoRoute: Energy-Aware Robot Navigation
Module: evaluation.py
Purpose: Empirical Performance Benchmarking, Comparative Metrics, and Plot Generation.
"""

import csv
import os
import time
from typing import Dict, List, Optional, Tuple
import matplotlib.pyplot as plt
import numpy as np

# Ensure matplotlib writable temp cache
os.environ.setdefault("MPLCONFIGDIR", os.path.join(os.path.dirname(__file__), "..", "results"))

from src.astar import AStarPlanner
from src.ecoroute import EcoRoutePlanner
from src.energy_model import EnergyModel, EnergyWeights
from src.warehouse import LayoutType, WarehouseEnvironment


class PerformanceEvaluator:
    """
    Automated benchmark suite evaluating A* vs EcoRoute across multiple environments.
    """

    def __init__(self, weights: Optional[EnergyWeights] = None):
        self.weights = weights if weights is not None else EnergyWeights()
        self.results: List[Dict] = []

    def evaluate_single_mission(
        self,
        env: WarehouseEnvironment,
        mission_name: str
    ) -> Dict:
        """
        Run both planners on a single warehouse mission and compute comparative metrics.
        """
        em = EnergyModel(env, self.weights)

        # 1. Run Baseline Conventional A*
        astar_planner = AStarPlanner(env)
        a_res = astar_planner.plan()
        
        # Evaluate energy for A* path
        a_energy_eval = em.evaluate_path(a_res["path"], initial_direction="E")
        a_total_energy = a_energy_eval["total_energy"]

        # 2. Run EcoRoute Energy-Aware Planner
        eco_planner = EcoRoutePlanner(env, self.weights)
        e_res = eco_planner.plan(initial_direction="E")

        # 3. Compute comparative metrics
        if a_res["success"] and e_res["success"] and a_total_energy > 0:
            energy_savings_pct = ((a_total_energy - e_res["total_energy"]) / a_total_energy) * 100.0
            dist_diff = e_res["distance"] - a_res["path_length"]
            turn_reduction = a_res["num_turns"] - e_res["num_turns"]
        else:
            energy_savings_pct = 0.0
            dist_diff = 0.0
            turn_reduction = 0

        record = {
            "mission": mission_name,
            "layout": env.layout_name,
            "grid_size": f"{env.width}x{env.height}",
            "astar_success": a_res["success"],
            "astar_distance": a_res["path_length"],
            "astar_turns": a_res["num_turns"],
            "astar_accel_events": a_energy_eval["accel_events"],
            "astar_proximity_penalty": a_energy_eval["total_proximity_penalty"],
            "astar_energy": a_total_energy,
            "astar_energy_breakdown": a_energy_eval["energy_breakdown"],
            "astar_time_ms": a_res["execution_time_ms"],
            "astar_path": a_res["path"],
            
            "eco_success": e_res["success"],
            "eco_distance": e_res["distance"],
            "eco_turns": e_res["num_turns"],
            "eco_accel_events": e_res["accel_events"],
            "eco_proximity_penalty": e_res["total_proximity_penalty"],
            "eco_energy": e_res["total_energy"],
            "eco_energy_breakdown": e_res["energy_breakdown"],
            "eco_time_ms": e_res["execution_time_ms"],
            "eco_path": e_res["path"],
            
            "energy_savings_pct": round(energy_savings_pct, 2),
            "distance_difference": round(dist_diff, 2),
            "turn_reduction": turn_reduction
        }
        return record

    def run_benchmark_suite(self) -> List[Dict]:
        """
        Execute benchmark trials across all canonical warehouse layout types.
        """
        self.results = []
        layouts = [
            (LayoutType.SMALL_DEPOT, "Small Depot Benchmark"),
            (LayoutType.STANDARD_AISLES, "Standard Fulfillment Aisles"),
            (LayoutType.CLUTTERED_MAZE, "Dense Staggered Pods"),
            (LayoutType.NARROW_BOTTLENECK, "Narrow Bottleneck Dilemma")
        ]

        for layout_type, mission_name in layouts:
            env = WarehouseEnvironment.create_layout(layout_type)
            record = self.evaluate_single_mission(env, mission_name)
            self.results.append(record)

        return self.results

    def export_csv(self, filepath: str) -> None:
        """Export tabular results to a CSV file."""
        if not self.results:
            return

        os.makedirs(os.path.dirname(filepath), exist_ok=True)
        fieldnames = [
            "mission", "layout", "grid_size",
            "astar_distance", "astar_turns", "astar_energy", "astar_time_ms",
            "eco_distance", "eco_turns", "eco_energy", "eco_time_ms",
            "energy_savings_pct", "turn_reduction"
        ]

        with open(filepath, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
            writer.writeheader()
            for r in self.results:
                writer.writerow(r)

    def generate_summary_table_markdown(self) -> str:
        """Produce a formatted Markdown table of benchmark results."""
        if not self.results:
            return "No benchmark results available."

        lines = [
            "| Layout / Mission | A* Distance (m) | A* Turns | A* Energy (NEU) | EcoRoute Dist (m) | EcoRoute Turns | EcoRoute Energy (NEU) | Energy Savings (%) |",
            "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |"
        ]

        for r in self.results:
            line = (
                f"| **{r['mission']}** | "
                f"{r['astar_distance']:.1f} | {r['astar_turns']} | {r['astar_energy']:.1f} | "
                f"{r['eco_distance']:.1f} | {r['eco_turns']} | {r['eco_energy']:.1f} | "
                f"**{r['energy_savings_pct']:+.1f}%** |"
            )
            lines.append(line)

        return "\n".join(lines)

    def plot_benchmark_charts(self, save_path: str = "results/benchmark_comparison.png") -> plt.Figure:
        """
        Generate comprehensive multi-panel publication graphs illustrating:
        1. Total Energy Consumption comparison.
        2. Turns & Distance trade-off.
        3. Energy component breakdown (Distance, Turning, Accel, Proximity).
        4. Algorithm Runtime vs Energy Efficiency.
        """
        if not self.results:
            self.run_benchmark_suite()

        os.makedirs(os.path.dirname(save_path), exist_ok=True)

        fig, axes = plt.subplots(2, 2, figsize=(15, 12), dpi=120)
        labels = [r["layout"].replace("_", " ").title() for r in self.results]
        x = np.arange(len(labels))
        width = 0.35

        # ---------------- Panel 1: Energy Consumption ----------------
        ax1 = axes[0, 0]
        a_energy = [r["astar_energy"] for r in self.results]
        e_energy = [r["eco_energy"] for r in self.results]

        rects1 = ax1.bar(x - width/2, a_energy, width, label="Conventional A*", color="#E71D36", alpha=0.85, edgecolor="black")
        rects2 = ax1.bar(x + width/2, e_energy, width, label="EcoRoute", color="#2EC4B6", alpha=0.85, edgecolor="black")

        ax1.set_ylabel("Total Energy (NEU)", fontweight="bold")
        ax1.set_title("Estimated Energy Consumption Comparison", fontweight="bold", pad=8)
        ax1.set_xticks(x)
        ax1.set_xticklabels(labels, rotation=15)
        ax1.legend()
        ax1.grid(axis="y", linestyle="--", alpha=0.5)

        # Value labels
        for rect in rects1:
            h = rect.get_height()
            ax1.annotate(f"{h:.1f}", xy=(rect.get_x() + rect.get_width()/2, h), xytext=(0, 3),
                         textcoords="offset points", ha="center", va="bottom", fontsize=9)
        for rect in rects2:
            h = rect.get_height()
            ax1.annotate(f"{h:.1f}", xy=(rect.get_x() + rect.get_width()/2, h), xytext=(0, 3),
                         textcoords="offset points", ha="center", va="bottom", fontsize=9, fontweight="bold")

        # ---------------- Panel 2: Number of Turns ----------------
        ax2 = axes[0, 1]
        a_turns = [r["astar_turns"] for r in self.results]
        e_turns = [r["eco_turns"] for r in self.results]

        ax2.bar(x - width/2, a_turns, width, label="Conventional A*", color="#FF9F1C", alpha=0.85, edgecolor="black")
        ax2.bar(x + width/2, e_turns, width, label="EcoRoute", color="#011627", alpha=0.85, edgecolor="black")

        ax2.set_ylabel("Total Turns (count)", fontweight="bold")
        ax2.set_title("Rotational Displacements (Direction Changes)", fontweight="bold", pad=8)
        ax2.set_xticks(x)
        ax2.set_xticklabels(labels, rotation=15)
        ax2.legend()
        ax2.grid(axis="y", linestyle="--", alpha=0.5)

        # ---------------- Panel 3: Energy Breakdown Stacked Bar (EcoRoute) ----------------
        ax3 = axes[1, 0]
        dist_e = [r["eco_energy_breakdown"].get("distance", 0) for r in self.results]
        turn_e = [r["eco_energy_breakdown"].get("turning", 0) for r in self.results]
        accel_e = [r["eco_energy_breakdown"].get("acceleration", 0) for r in self.results]
        prox_e = [r["eco_energy_breakdown"].get("proximity", 0) for r in self.results]

        ax3.bar(x, dist_e, width * 1.5, label="Linear Distance (αD)", color="#4361EE", edgecolor="black")
        ax3.bar(x, turn_e, width * 1.5, bottom=dist_e, label="Turning Inertia (βT)", color="#F72585", edgecolor="black")
        bottom_acc = np.array(dist_e) + np.array(turn_e)
        ax3.bar(x, accel_e, width * 1.5, bottom=bottom_acc, label="Acceleration (γA)", color="#4CC9F0", edgecolor="black")
        bottom_prox = bottom_acc + np.array(accel_e)
        ax3.bar(x, prox_e, width * 1.5, bottom=bottom_prox, label="Proximity Risk (δR)", color="#F3722C", edgecolor="black")

        ax3.set_ylabel("Energy Breakdown (NEU)", fontweight="bold")
        ax3.set_title("EcoRoute Energy Component Breakdown", fontweight="bold", pad=8)
        ax3.set_xticks(x)
        ax3.set_xticklabels(labels, rotation=15)
        ax3.legend(loc="upper left")
        ax3.grid(axis="y", linestyle="--", alpha=0.5)

        # ---------------- Panel 4: Energy Savings Percentage ----------------
        ax4 = axes[1, 1]
        savings = [r["energy_savings_pct"] for r in self.results]
        colors = ["#2EC4B6" if s > 0 else "#6C757D" for s in savings]

        bars = ax4.bar(x, savings, width * 1.2, color=colors, edgecolor="black", alpha=0.9)
        ax4.axhline(0, color="black", linewidth=1.0)
        ax4.set_ylabel("Energy Savings (%)", fontweight="bold")
        ax4.set_title("Relative Energy Reduction (EcoRoute vs A*)", fontweight="bold", pad=8)
        ax4.set_xticks(x)
        ax4.set_xticklabels(labels, rotation=15)
        ax4.grid(axis="y", linestyle="--", alpha=0.5)

        for bar in bars:
            h = bar.get_height()
            offset = 1 if h >= 0 else -3
            ax4.annotate(f"{h:+.1f}%", xy=(bar.get_x() + bar.get_width()/2, h), xytext=(0, offset),
                         textcoords="offset points", ha="center", va="bottom" if h >= 0 else "top",
                         fontweight="bold", fontsize=10)

        plt.suptitle("EcoRoute Performance Evaluation & Comparative Benchmarks", fontsize=16, fontweight="bold")
        plt.tight_layout()
        fig.savefig(save_path, bbox_inches="tight")
        return fig
