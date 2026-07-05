# ============================================================
#   visualiser.py  —  All matplotlib drawing.
#
#   Reads joint angles from Leg objects and draws.
#   Zero logic here — pure rendering.
#   Delete this file and replace with CoppeliaSim code if you want to move to real hardware.
# ============================================================

import math
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from kinematics import forward_positions
from trajectory import STANCE_RATIO
from config import (SIDE, AXIS_LIMIT, GROUND_LEVEL,
                    STEP_LENGTH, SHOW_TRAIL, SHOW_CIRCLE, TIMESTEP)


# Leg segment colours
COLOURS = {
    'coxa' : 'red',
    'femur': 'green',
    'tibia': 'blue',
}

LEG_COLOURS = {
    'R1': 'darkorange',
    'R2': 'royalblue',
    'L1': 'forestgreen',
    'L2': 'orchid',
}

# Physical order of legs going around the body (front-right -> rear-right
# -> rear-left -> front-left). Filtering this list down to whichever legs
# are currently in STANCE still traces a valid, non-crossing polygon.
SUPPORT_LEG_ORDER = ['R1', 'R2', 'L2', 'L1']


class Visualiser:

    def __init__(self):
        self.fig = plt.figure(figsize=(10, 8))
        self.ax  = self.fig.add_subplot(111, projection='3d')
        self.stop_flag = {'stop': False}
        self.fig.canvas.mpl_connect('key_press_event', self._on_key)

        # ── Support-polygon / stability tracking state ───────
        # Which leg's phase we watch to detect "a new cycle started".
        self.reference_leg_name = 'R1'
        self.prev_ref_phase     = None

        # Running counters for the cycle currently in progress
        self.cycle_frame_count  = 0
        self.cycle_inside_count = 0

        # Results from the last FULLY completed gait cycle
        self.last_cycle_inside_fraction = 0.0
        self.last_cycle_inside_duration = 0.0
        self.last_cycle_total_duration  = 0.0

    def _on_key(self, event):
        if event.key == 'q':
            self.stop_flag['stop'] = True
            plt.close(self.fig)

    def is_running(self):
        return not self.stop_flag['stop']

    # ── Call at start of every frame ─────────────────────────
    def begin_frame(self):
        self.ax.cla()
        self._draw_body()
        self._draw_ground()

    # ── Call at end of every frame ───────────────────────────
    def end_frame(self):
        self.ax.set_xlim(-AXIS_LIMIT, AXIS_LIMIT)
        self.ax.set_ylim(-AXIS_LIMIT, AXIS_LIMIT)
        self.ax.set_zlim(-AXIS_LIMIT, AXIS_LIMIT)
        self.ax.set_xlabel('X')
        self.ax.set_ylabel('Y')
        self.ax.set_zlabel('Z')
        self.ax.set_title("Quadruped Simulation  |  press Q to quit")
        plt.draw()
        plt.pause(TIMESTEP)

    # ── Draw one leg from a Leg object ───────────────────────
    def draw_leg(self, leg):
        """
        Reads leg.theta_c / theta_f / theta_ti and draws coxa, femur, tibia.
        Also draws trail if enabled.
        """
        base = leg.base
        coxa_end, femur_end, tibia_end = forward_positions(
            base, leg.theta_c, leg.theta_f, leg.theta_ti
        )
        col = LEG_COLOURS[leg.name]

        # Coxa
        self.ax.plot([base[0],     coxa_end[0]],
                     [base[1],     coxa_end[1]],
                     [base[2],     coxa_end[2]],
                     color=COLOURS['coxa'], linewidth=3, marker='o')
        # Femur
        self.ax.plot([coxa_end[0],  femur_end[0]],
                     [coxa_end[1],  femur_end[1]],
                     [coxa_end[2],  femur_end[2]],
                     color=COLOURS['femur'], linewidth=3, marker='o')
        # Tibia
        self.ax.plot([femur_end[0], tibia_end[0]],
                     [femur_end[1], tibia_end[1]],
                     [femur_end[2], tibia_end[2]],
                     color=COLOURS['tibia'], linewidth=3, marker='x')

        # Trail
        if SHOW_TRAIL and len(leg.trail) > 1:
            xs, ys, zs = zip(*leg.trail)
            self.ax.plot(xs, ys, zs, color=col, linestyle='-', linewidth=2, alpha=0.8)

        # Step circle
        if SHOW_CIRCLE:
            circle_x = leg.base[0] + leg.x_reach
            circle_y = leg.base[1] + leg.y_reach
            self._draw_step_circle(circle_x, circle_y, col)

        # Leg label
        self.ax.text(tibia_end[0], tibia_end[1], tibia_end[2] + 1,
                     leg.name, fontsize=8, color=col, ha='center')

    # ── Support polygon + ground-projected origin + stability ─
    def draw_support_polygon(self, legs, dt=None):
        """
        Call this once per frame (after stepping all legs, before
        end_frame()), passing the same legs dict used elsewhere, e.g.
        legs = {'R1': Leg, 'R2': Leg, 'L1': Leg, 'L2': Leg}.

        Does three things:
          1. Draws the polygon formed by whichever legs are currently
             in STANCE (foot touching ground). Updates automatically
             frame to frame as legs lift/land.
          2. Projects the body origin straight down onto GROUND_LEVEL
             and highlights that point, colour-coded by whether it
             currently falls inside the support polygon.
          3. Tracks, over one complete gait cycle, what fraction/how
             many seconds that projected point spent inside the
             polygon. Exposed as self.last_cycle_inside_fraction and
             self.last_cycle_inside_duration once each cycle finishes.

        dt : seconds represented by one frame (defaults to TIMESTEP).

        Returns (inside, live_fraction_so_far_this_cycle).
        """
        if dt is None:
            dt = TIMESTEP

        # ── 1. Which legs are in stance right now? ────────────
        # Kept in fixed body order so a subset still traces a
        # non-crossing polygon (no bowtie shapes).
        stance_legs = [legs[name] for name in SUPPORT_LEG_ORDER
                       if legs[name].phase < STANCE_RATIO]
        pts_2d = [(leg.foot_world[0], leg.foot_world[1]) for leg in stance_legs]

        # ── 2. Project body origin onto the ground ────────────
        origin_pt = (0.0, 0.0)
        inside = self._point_in_polygon(origin_pt, pts_2d) if len(pts_2d) >= 3 else False

        # ── 3. Draw the polygon (or a support line if only 2 legs) ─
        fill_colour = 'limegreen' if inside else 'salmon'
        if len(pts_2d) >= 3:
            verts = [[(x, y, GROUND_LEVEL) for x, y in pts_2d]]
            poly = Poly3DCollection(verts, alpha=0.35, facecolor=fill_colour,
                                     edgecolor='black', linewidths=1.5)
            self.ax.add_collection3d(poly)
        elif len(pts_2d) == 2:
            (x0, y0), (x1, y1) = pts_2d
            self.ax.plot([x0, x1], [y0, y1], [GROUND_LEVEL, GROUND_LEVEL],
                         color='gray', linestyle='--', linewidth=2)
        # 0 or 1 stance legs: nothing to draw, robot has no ground support

        # ── 4. Highlight the projected origin point ────────────
        marker_colour = 'lime' if inside else 'red'
        self.ax.scatter([origin_pt[0]], [origin_pt[1]], [GROUND_LEVEL],
                         color=marker_colour, marker='*', s=250,
                         edgecolor='black', linewidths=1, zorder=10)

        # ── 5. Track time-inside-polygon across one full cycle ─
        ref_phase = legs[self.reference_leg_name].phase
        if self.prev_ref_phase is not None and ref_phase < self.prev_ref_phase:
            # phase wrapped 1.0 -> 0.0: one full gait cycle just finished
            if self.cycle_frame_count > 0:
                self.last_cycle_inside_fraction = (
                    self.cycle_inside_count / self.cycle_frame_count
                )
                self.last_cycle_inside_duration = self.cycle_inside_count * dt
                self.last_cycle_total_duration  = self.cycle_frame_count * dt
            self.cycle_frame_count  = 0
            self.cycle_inside_count = 0
        self.prev_ref_phase = ref_phase

        self.cycle_frame_count += 1
        if inside:
            self.cycle_inside_count += 1
        live_fraction = self.cycle_inside_count / self.cycle_frame_count

        # ── 6. HUD readout ──────────────────────────────────────
        status = 'STABLE (inside)' if inside else 'UNSTABLE (outside)'
        hud = (
            f"support legs: {len(pts_2d)}   |   {status}\n"
            f"this cycle so far: {live_fraction*100:.0f}% inside\n"
            f"last full cycle:  {self.last_cycle_inside_fraction*100:.0f}% inside "
            f"({self.last_cycle_inside_duration:.2f}s / {self.last_cycle_total_duration:.2f}s)"
        )
        self.ax.text2D(0.02, 0.98, hud, transform=self.ax.transAxes,
                       fontsize=9, va='top',
                       bbox=dict(facecolor='white', alpha=0.7, edgecolor='gray'))

        return inside, live_fraction

    @staticmethod
    def _point_in_polygon(point, polygon):
        """
        Ray-casting point-in-polygon test, 2D (x, y) only.
        polygon : ordered list of (x, y) vertices (need not be convex).
        """
        x, y = point
        inside = False
        x1, y1 = polygon[-1]
        for x2, y2 in polygon:
            if (y1 > y) != (y2 > y):
                x_intersect = (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1
                if x < x_intersect:
                    inside = not inside
            x1, y1 = x2, y2
        return inside

    def reset_stability_tracking(self):
        """Call if you switch gaits / restart, so a partial cycle from
        the old gait doesn't get mixed into the new stability stats."""
        self.prev_ref_phase     = None
        self.cycle_frame_count  = 0
        self.cycle_inside_count = 0
        self.last_cycle_inside_fraction = 0.0
        self.last_cycle_inside_duration = 0.0
        self.last_cycle_total_duration  = 0.0

    # ── Body square ──────────────────────────────────────────
    def _draw_body(self):
        corners = [
            [ SIDE/2,  SIDE/2, 0],
            [-SIDE/2,  SIDE/2, 0],
            [-SIDE/2, -SIDE/2, 0],
            [ SIDE/2, -SIDE/2, 0],
            [ SIDE/2,  SIDE/2, 0],
        ]
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        zs = [c[2] for c in corners]
        self.ax.plot(xs, ys, zs, color='brown', linewidth=3, marker='o')

        # Forward arrow
        self.ax.quiver(0, 0, 0, 0, SIDE*0.6, 0,
                       color='black', arrow_length_ratio=0.3, linewidth=2)
        self.ax.text(0, SIDE*0.7, 0.5, 'FWD', fontsize=8, ha='center')

    # ── Ground plane (simple) ─────────────────────────────────
    def _draw_ground(self):
        s = 25
        xx, yy = np.meshgrid([-s, s], [-s, s])
        zz = np.full_like(xx, GROUND_LEVEL, dtype=float)
        self.ax.plot_surface(xx, yy, zz, alpha=0.2, color='gray')

    # ── Step circle under foot ───────────────────────────────
    def _draw_step_circle(self, bx, by, color):
        angles = np.linspace(0, 2*np.pi, 60)
        r = STEP_LENGTH / 2
        xs = bx + r * np.cos(angles)
        ys = by + r * np.sin(angles)
        zs = np.full_like(xs, GROUND_LEVEL)
        self.ax.plot(xs, ys, zs, color=color, linestyle='--', linewidth=1.5, alpha=0.8)