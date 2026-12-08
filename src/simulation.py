"""
EcoRoute: Energy-Aware Robot Navigation
Module: simulation.py
Purpose: Visual Rendering, Trajectory Animation, and Path Comparison Dashboard.
"""

import os
from typing import Dict, List, Optional, Tuple
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation
import numpy as np

# Ensure matplotlib writable temp cache
os.environ.setdefault("MPLCONFIGDIR", os.path.join(os.path.dirname(__file__), "..", "results"))

from src.warehouse import WarehouseEnvironment


class WarehouseVisualizer:
    """
    Renders warehouse grids, clearance heatmaps, planned trajectories,
    and step-by-step animated robot navigation.
    """

    def __init__(self, env: WarehouseEnvironment):
        self.env = env

    def render_environment(
        self,
        ax: Optional[plt.Axes] = None,
        title: str = "Warehouse Environment",
        show_clearance: bool = False
    ) -> plt.Axes:
        """
        Draw the base warehouse grid layout.
        """
        if ax is None:
            fig, ax = plt.subplots(figsize=(8, 6), dpi=100)

        # Plot base grid
        if show_clearance:
            # Heatmap of distance to nearest obstacle
            cmap = plt.cm.Blues_r
            im = ax.imshow(
                self.env.distance_field,
                cmap=cmap,
                origin="lower",
                extent=[-0.5, self.env.width - 0.5, -0.5, self.env.height - 0.5],
                alpha=0.6
            )
            plt.colorbar(im, ax=ax, label="Clearance Distance (cells)")
        else:
            # Clean background
            ax.set_facecolor("#F8F9FA")

        # Draw obstacles/shelves
        for ox, oy in self.env.obstacles:
            rect = patches.Rectangle(
                (ox - 0.5, oy - 0.5), 1.0, 1.0,
                facecolor="#2B2D42", edgecolor="#1A1A24", linewidth=1.0, zorder=3
            )
            ax.add_patch(rect)

        # Draw Start and Goal
        sx, sy = self.env.start
        gx, gy = self.env.goal
        ax.scatter([sx], [sy], c="#2EC4B6", s=180, marker="o", edgecolors="black", linewidths=1.5, zorder=6, label="Start")
        ax.scatter([gx], [gy], c="#E71D36", s=220, marker="*", edgecolors="black", linewidths=1.5, zorder=6, label="Goal")

        # Grid lines and bounds
        ax.set_xticks(np.arange(-0.5, self.env.width, 1), minor=True)
        ax.set_yticks(np.arange(-0.5, self.env.height, 1), minor=True)
        ax.grid(which="minor", color="#D3D3D3", linestyle=":", linewidth=0.7)
        ax.tick_params(which="minor", size=0)

        ax.set_xlim(-0.5, self.env.width - 0.5)
        ax.set_ylim(-0.5, self.env.height - 0.5)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=12, fontweight="bold", pad=10)
        ax.set_xlabel("Grid X (meters)")
        ax.set_ylabel("Grid Y (meters)")

        return ax

    def plot_comparison(
        self,
        astar_result: Dict,
        ecoroute_result: Dict,
        save_path: Optional[str] = None
    ) -> plt.Figure:
        """
        Generate a side-by-side comparative visualization of A* vs EcoRoute paths.
        """
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 7), dpi=120)

        # Subplot 1: Conventional A*
        self.render_environment(ax=ax1, title="Conventional A* Navigation (Distance-Only)")
        a_path = astar_result.get("path", [])
        if a_path:
            px, py = zip(*a_path)
            ax1.plot(px, py, color="#FF9F1C", linewidth=3.5, linestyle="--", marker="o", markersize=4, zorder=5, label="A* Path")
            # Turn markers
            for i in range(1, len(a_path) - 1):
                p_prev, p_curr, p_next = a_path[i - 1], a_path[i], a_path[i + 1]
                if (p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]) != (p_next[0] - p_curr[0], p_next[1] - p_curr[1]):
                    ax1.scatter([p_curr[0]], [p_curr[1]], color="#FF0055", s=70, marker="x", zorder=7)

        # Annotations
        a_text = (
            f"Distance: {astar_result.get('path_length', 0):.1f} m\n"
            f"Turns: {astar_result.get('num_turns', 0)}\n"
            f"Energy: {astar_result.get('total_energy', 0):.1f} NEU"
        )
        ax1.text(0.03, 0.95, a_text, transform=ax1.transAxes, verticalalignment="top",
                 bbox=dict(boxstyle="round,pad=0.5", facecolor="white", alpha=0.9, edgecolor="#CCCCCC"),
                 fontsize=10, family="monospace")
        ax1.legend(loc="lower right")

        # Subplot 2: EcoRoute
        self.render_environment(ax=ax2, title="EcoRoute Intelligent Navigation (Energy-Aware)")
        e_path = ecoroute_result.get("path", [])
        if e_path:
            epx, epy = zip(*e_path)
            ax2.plot(epx, epy, color="#011627", linewidth=3.5, linestyle="-", marker="s", markersize=4, zorder=5, label="EcoRoute Path")
            # Heading directional arrows
            for i in range(len(e_path) - 1):
                p0 = e_path[i]
                p1 = e_path[i + 1]
                dx, dy = (p1[0] - p0[0]) * 0.4, (p1[1] - p0[1]) * 0.4
                ax2.arrow(p0[0], p0[0], dx, dy, head_width=0.2, head_length=0.2, fc="#2EC4B6", ec="#2EC4B6", zorder=6)

        e_text = (
            f"Distance: {ecoroute_result.get('distance', 0):.1f} m\n"
            f"Turns: {ecoroute_result.get('num_turns', 0)}\n"
            f"Energy: {ecoroute_result.get('total_energy', 0):.1f} NEU"
        )
        ax2.text(0.03, 0.95, e_text, transform=ax2.transAxes, verticalalignment="top",
                 bbox=dict(boxstyle="round,pad=0.5", facecolor="white", alpha=0.9, edgecolor="#CCCCCC"),
                 fontsize=10, family="monospace")
        ax2.legend(loc="lower right")

        fig.suptitle(f"Navigation Route Comparison: {self.env.layout_name.upper()}", fontsize=14, fontweight="bold")
        plt.tight_layout()

        if save_path:
            os.makedirs(os.path.dirname(save_path), exist_ok=True)
            fig.savefig(save_path, bbox_inches="tight")

        return fig

    def animate_navigation(
        self,
        ecoroute_result: Dict,
        astar_result: Optional[Dict] = None,
        save_path: Optional[str] = None,
        fps: int = 4
    ) -> FuncAnimation:
        """
        Build an animated trajectory playback showing AMR heading, position,
        and real-time energy consumption telemetry.
        """
        fig, ax = plt.subplots(figsize=(9, 7), dpi=100)
        self.render_environment(ax=ax, title="EcoRoute Live Robot Navigation Telemetry")

        eco_path = ecoroute_result.get("path", [])
        astar_path = astar_result.get("path", []) if astar_result else []

        # Background ghost paths
        if astar_path:
            ax.plot(*zip(*astar_path), color="#FF9F1C", linestyle=":", linewidth=2, alpha=0.5, label="A* Baseline")
        if eco_path:
            ax.plot(*zip(*eco_path), color="#2EC4B6", linestyle="--", linewidth=2.5, alpha=0.7, label="EcoRoute Planned")

        # Dynamic robot visual components
        robot_body = ax.scatter([], [], c="#E71D36", s=250, marker="o", edgecolors="black", linewidths=2, zorder=8)
        robot_heading = ax.annotate(
            "", xy=(0, 0), xytext=(0, 0),
            arrowprops=dict(arrowstyle="->", color="white", lw=2.5), zorder=9
        )
        trail_line, = ax.plot([], [], color="#E71D36", linewidth=2.5, alpha=0.8, zorder=7)

        hud_text = ax.text(
            0.03, 0.95, "", transform=ax.transAxes, verticalalignment="top",
            bbox=dict(boxstyle="round,pad=0.5", facecolor="#1A1A24", alpha=0.85, edgecolor="#E71D36"),
            color="white", fontsize=10, family="monospace"
        )
        ax.legend(loc="lower right")

        history_x: List[float] = []
        history_y: List[float] = []
        step_energies = ecoroute_result.get("step_energy_history", [])
        cum_energy = 0.0

        def init():
            robot_body.set_offsets(np.empty((0, 2)))
            trail_line.set_data([], [])
            hud_text.set_text("Telemetry initializing...")
            return robot_body, trail_line, hud_text

        def update(frame):
            nonlocal cum_energy
            if frame < len(eco_path):
                curr = eco_path[frame]
                history_x.append(curr[0])
                history_y.append(curr[1])

                robot_body.set_offsets([[curr[0], curr[1]]])
                trail_line.set_data(history_x, history_y)

                # Determine heading
                if frame < len(eco_path) - 1:
                    nxt = eco_path[frame + 1]
                    dx, dy = nxt[0] - curr[0], nxt[1] - curr[1]
                elif frame > 0:
                    prev = eco_path[frame - 1]
                    dx, dy = curr[0] - prev[0], curr[1] - prev[1]
                else:
                    dx, dy = 1, 0

                robot_heading.xy = (curr[0] + dx * 0.4, curr[1] + dy * 0.4)
                robot_heading.set_position((curr[0], curr[1]))

                if frame < len(step_energies):
                    cum_energy += step_energies[frame]

                clearance = self.env.get_clearance(curr[0], curr[1])
                hud_str = (
                    f"ROBOT TELEMETRY [Step {frame}/{len(eco_path)-1}]\n"
                    f"Position  : ({curr[0]}, {curr[1]})\n"
                    f"Clearance : {clearance:.1f} m\n"
                    f"Energy Est: {cum_energy:.2f} NEU"
                )
                hud_text.set_text(hud_str)

            return robot_body, trail_line, hud_text

        anim = FuncAnimation(
            fig, update, init_func=init,
            frames=len(eco_path), interval=1000 // fps, blit=False, repeat=False
        )

        if save_path:
            os.makedirs(os.path.dirname(save_path), exist_ok=True)
            if save_path.endswith(".html"):
                with open(save_path, "w") as f:
                    f.write(anim.to_jshtml())
            elif save_path.endswith(".gif"):
                anim.save(save_path, writer="pillow", fps=fps)

        return anim
