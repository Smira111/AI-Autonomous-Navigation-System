"""
simulation/environment.py
=========================
2D Grid-based Simulation Environment using Pygame.
Renders the grid, obstacles, agent, path, and status panel.
"""

import pygame
import sys
import os
import time

# Colors
WHITE      = (255, 255, 255)
BLACK      = (30,  30,  30)
GRAY       = (180, 180, 180)
DARK_GRAY  = (60,  60,  60)
GREEN      = (50,  200, 80)
RED        = (220, 60,  60)
BLUE       = (50,  120, 220)
YELLOW     = (255, 210, 0)
ORANGE     = (255, 140, 0)
CYAN       = (0,   210, 210)
PURPLE     = (160, 80,  200)
BG_COLOR   = (20,  20,  35)


class NavigationEnvironment:
    """
    Creates and manages the 2D grid simulation environment.
    Handles rendering, event loop, and agent animation.
    """

    def __init__(self, grid_rows=20, grid_cols=20, cell_size=40, fps=10):
        self.rows      = grid_rows
        self.cols      = grid_cols
        self.cell_size = cell_size
        self.fps       = fps

        # Grid: 0 = free, 1 = obstacle
        self.grid      = [[0] * self.cols for _ in range(grid_rows)]
        self.start     = None
        self.goal      = None
        self.obstacles = []

        # Pygame
        self.panel_width = 300
        self.width  = self.cols * cell_size + self.panel_width
        self.height = self.rows * cell_size

    def setup(self, start, goal, obstacles):
        """Configure start, goal, and obstacles."""
        self.start = start
        self.goal  = goal
        self.obstacles = obstacles

        for (r, c) in obstacles:
            if 0 <= r < self.rows and 0 <= c < self.cols:
                self.grid[r][c] = 1

        print(f"[ENV] Grid: {self.rows}x{self.cols} | Start: {start} | Goal: {goal} | Obstacles: {len(obstacles)}")

    def _draw_cell(self, screen, row, col, color, border_radius=4):
        x = col * self.cell_size
        y = row * self.cell_size
        rect = pygame.Rect(x + 2, y + 2, self.cell_size - 4, self.cell_size - 4)
        pygame.draw.rect(screen, color, rect, border_radius=border_radius)

    def _draw_grid(self, screen):
        for r in range(self.rows):
            for c in range(self.cols):
                x = c * self.cell_size
                y = r * self.cell_size
                pygame.draw.rect(screen, DARK_GRAY,
                                 pygame.Rect(x, y, self.cell_size, self.cell_size), 1)

    def _draw_panel(self, screen, font, small_font, agent, step, total_steps, elapsed):
        px = self.cols * self.cell_size
        panel_rect = pygame.Rect(px, 0, self.panel_width, self.height)
        pygame.draw.rect(screen, (25, 25, 45), panel_rect)
        pygame.draw.line(screen, BLUE, (px, 0), (px, self.height), 2)

        y = 20
        # Title
        title = font.render("NAV SYSTEM", True, CYAN)
        screen.blit(title, (px + (self.panel_width - title.get_width()) // 2, y))
        y += 40

        pygame.draw.line(screen, DARK_GRAY, (px + 10, y), (px + self.panel_width - 10, y), 1)
        y += 15

        def stat(label, value, color=WHITE):
            nonlocal y
            lbl = small_font.render(label, True, GRAY)
            val = small_font.render(str(value), True, color)
            screen.blit(lbl, (px + 15, y))
            screen.blit(val, (px + self.panel_width - val.get_width() - 15, y))
            y += 28

        stat("Algorithm", "A*", CYAN)
        stat("Grid Size", f"{self.rows}x{self.cols}", WHITE)
        stat("Obstacles", len(self.obstacles), ORANGE)
        y += 5
        pygame.draw.line(screen, DARK_GRAY, (px + 10, y), (px + self.panel_width - 10, y), 1)
        y += 15

        stat("Step", f"{step}/{total_steps}", YELLOW)
        stat("Time", f"{elapsed:.1f}s", WHITE)

        # Progress bar
        y += 5
        bar_w = self.panel_width - 30
        bar_h = 14
        bar_x = px + 15
        pygame.draw.rect(screen, DARK_GRAY, (bar_x, y, bar_w, bar_h), border_radius=7)
        progress = (step / total_steps) if total_steps > 0 else 0
        fill_w = int(bar_w * progress)
        if fill_w > 0:
            pygame.draw.rect(screen, GREEN, (bar_x, y, fill_w, bar_h), border_radius=7)
        y += 30

        pygame.draw.line(screen, DARK_GRAY, (px + 10, y), (px + self.panel_width - 10, y), 1)
        y += 15

        # Position
        pos_lbl = small_font.render("Position", True, GRAY)
        pos_val = small_font.render(str(agent.position), True, GREEN)
        screen.blit(pos_lbl, (px + 15, y))
        screen.blit(pos_val, (px + self.panel_width - pos_val.get_width() - 15, y))
        y += 28

        goal_lbl = small_font.render("Goal", True, GRAY)
        goal_val = small_font.render(str(self.goal), True, RED)
        screen.blit(goal_lbl, (px + 15, y))
        screen.blit(goal_val, (px + self.panel_width - goal_val.get_width() - 15, y))
        y += 40

        # Status
        if agent.reached_goal():
            status_text = "GOAL REACHED!"
            status_color = GREEN
        else:
            status_text = "NAVIGATING..."
            status_color = YELLOW

        status = font.render(status_text, True, status_color)
        screen.blit(status, (px + (self.panel_width - status.get_width()) // 2, y))
        y += 50

        # Legend
        pygame.draw.line(screen, DARK_GRAY, (px + 10, y), (px + self.panel_width - 10, y), 1)
        y += 15
        legend_font = small_font

        def legend_item(color, label):
            nonlocal y
            pygame.draw.rect(screen, color, (px + 15, y + 3, 16, 16), border_radius=3)
            lbl = legend_font.render(label, True, GRAY)
            screen.blit(lbl, (px + 38, y))
            y += 26

        legend_item(GREEN,  "Start")
        legend_item(RED,    "Goal")
        legend_item(ORANGE, "Obstacle")
        legend_item(CYAN,   "Path")
        legend_item(YELLOW, "Agent")

    def run_simulation(self, agent):
        """Main simulation loop."""
        pygame.init()
        screen = pygame.display.set_mode((self.width, self.height))
        pygame.display.set_caption("AI Autonomous Navigation System")
        clock  = pygame.time.Clock()

        try:
            font       = pygame.font.SysFont("consolas", 18, bold=True)
            small_font = pygame.font.SysFont("consolas", 14)
        except Exception:
            font       = pygame.font.Font(None, 22)
            small_font = pygame.font.Font(None, 17)

        path        = agent.path
        total_steps = len(path)
        step        = 0
        start_time  = time.time()
        last_move   = time.time()
        move_delay  = 1.0 / self.fps  # seconds between steps
        paused      = False

        # Save screenshot of initial state
        os.makedirs("outputs", exist_ok=True)

        running = True
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    if event.key == pygame.K_p:
                        paused = not paused
                    if event.key == pygame.K_s:
                        pygame.image.save(screen, "outputs/simulation_screenshot.png")
                        print("[SAVED] Screenshot saved to outputs/simulation_screenshot.png")

            # Move agent
            if not paused and not agent.reached_goal():
                now = time.time()
                if now - last_move >= move_delay:
                    agent.step()
                    step += 1
                    last_move = now

            # --- DRAW ---
            screen.fill(BG_COLOR)

            # Draw path trail
            for (r, c) in path[:step]:
                if (r, c) != self.start and (r, c) != self.goal:
                    self._draw_cell(screen, r, c, (0, 80, 80))

            # Draw remaining path
            for (r, c) in path[step:]:
                if (r, c) != self.start and (r, c) != self.goal:
                    self._draw_cell(screen, r, c, (0, 140, 140, 180))

            # Draw obstacles
            for (r, c) in self.obstacles:
                self._draw_cell(screen, r, c, ORANGE)

            # Draw start
            self._draw_cell(screen, self.start[0], self.start[1], GREEN)
            s_lbl = small_font.render("S", True, BLACK)
            screen.blit(s_lbl, (self.start[1] * self.cell_size + 13,
                                 self.start[0] * self.cell_size + 10))

            # Draw goal
            self._draw_cell(screen, self.goal[0], self.goal[1], RED)
            g_lbl = small_font.render("G", True, WHITE)
            screen.blit(g_lbl, (self.goal[1] * self.cell_size + 13,
                                 self.goal[0] * self.cell_size + 10))

            # Draw agent
            ar, ac = agent.position
            cx = ac * self.cell_size + self.cell_size // 2
            cy = ar * self.cell_size + self.cell_size // 2
            pygame.draw.circle(screen, YELLOW, (cx, cy), self.cell_size // 2 - 4)
            pygame.draw.circle(screen, BLACK,  (cx, cy), self.cell_size // 2 - 4, 2)

            # Draw grid lines
            self._draw_grid(screen)

            # Draw side panel
            elapsed = time.time() - start_time
            self._draw_panel(screen, font, small_font, agent, step, total_steps, elapsed)

            pygame.display.flip()
            clock.tick(60)

            # Auto-save final screenshot when goal reached
            if agent.reached_goal():
                pygame.image.save(screen, "outputs/goal_reached.png")
                print("[SAVED] Final screenshot saved to outputs/goal_reached.png")
                pygame.time.wait(2000)
                running = False

        pygame.quit()
