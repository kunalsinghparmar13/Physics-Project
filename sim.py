# sim.py -- owner: Member 3 (Simulation Engineer)
import math
import pygame
from config import L1, L2, MAX_OMEGA, FPS

W, H = 800, 600
BASE_PX = (W // 2, H - 40)
SCALE = 700


def world_to_px(x, y):
    return int(BASE_PX[0] + x * SCALE), int(BASE_PX[1] - y * SCALE)


def px_to_world(px, py):
    return (px - BASE_PX[0]) / SCALE, (BASE_PX[1] - py) / SCALE


class ArmSim:
    def __init__(self):
        pygame.init()
        self.screen = pygame.display.set_mode((W, H))
        pygame.display.set_caption("SCARA arm simulation")
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("arial", 18)

        self.t1, self.t2 = math.radians(90), 0.0
        self.trail = []

    def _approach(self, current, goal):
        step = MAX_OMEGA / FPS
        return current + max(-step, min(step, goal - current))

    def _draw_workspace(self):
        for r in (abs(L1 - L2), L1 + L2):
            pygame.draw.circle(self.screen, (200, 200, 200), BASE_PX, int(r * SCALE), 1)

    def draw(self, goal_t1, goal_t2, target=None, pinch=False, clamped=False):
        self.t1 = self._approach(self.t1, goal_t1)
        self.t2 = self._approach(self.t2, goal_t2)

        self.screen.fill((250, 250, 250))
        self._draw_workspace()

        elbow = (L1 * math.cos(self.t1), L1 * math.sin(self.t1))
        tip = (
            elbow[0] + L2 * math.cos(self.t1 + self.t2),
            elbow[1] + L2 * math.sin(self.t1 + self.t2),
        )

        b = BASE_PX
        e = world_to_px(*elbow)
        t = world_to_px(*tip)

        self.trail.append(t)
        self.trail = self.trail[-150:]
        for i in range(1, len(self.trail)):
            pygame.draw.line(self.screen, (150, 190, 255), self.trail[i - 1], self.trail[i], 2)

        pygame.draw.line(self.screen, (40, 90, 200), b, e, 12)
        pygame.draw.line(self.screen, (230, 120, 30), e, t, 9)
        for p in (b, e):
            pygame.draw.circle(self.screen, (30, 30, 30), p, 10)

        tip_colour = (0, 160, 0) if pinch else (30, 30, 30)
        pygame.draw.circle(self.screen, tip_colour, t, 8)

        if target is not None:
            pygame.draw.circle(self.screen, (220, 0, 0), world_to_px(target[0], target[1]), 6, 2)

        gripper_state = "CLOSED" if pinch else "OPEN"
        msg = (
            f"theta1={math.degrees(self.t1):6.1f} deg  "
            f"theta2={math.degrees(self.t2):6.1f} deg  "
            f"tip=({tip[0]:.2f}, {tip[1]:.2f}) m  "
            f"gripper={gripper_state}"
        )
        self.screen.blit(self.font.render(msg, True, (0, 0, 0)), (10, 10))

        if clamped:
            warn = self.font.render("target outside reach - clamped", True, (200, 0, 0))
            self.screen.blit(warn, (10, 34))

        pygame.display.flip()
        self.clock.tick(FPS)

    def running(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return False
        return True
