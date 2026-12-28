import math

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class EKF:
    def __init__(self, q=(0.02, 0.02, 0.03)):
        self.x = np.zeros(3)
        self.P = np.eye(3) * 0.01
        self.Q = np.diag(np.square(q))

    def predict(self, v, w, dt):
        yaw = self.x[2]
        self.x += np.array([v * math.cos(yaw) * dt, v * math.sin(yaw) * dt, w * dt])
        self.x[2] = wrap(self.x[2])
        F = np.array([[1, 0, -v * math.sin(yaw) * dt],
                      [0, 1, v * math.cos(yaw) * dt],
                      [0, 0, 1]])
        self.P = F @ self.P @ F.T + self.Q * dt

    def _update(self, H, innovation, R):
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        self.x[2] = wrap(self.x[2])
        self.P = (np.eye(3) - K @ H) @ self.P

    def update_position(self, x, y, std):
        H = np.array([[1.0, 0, 0], [0, 1.0, 0]])
        self._update(H, np.array([x, y]) - self.x[:2], np.eye(2) * std ** 2)

    def update_yaw(self, yaw, std):
        H = np.array([[0, 0, 1.0]])
        self._update(H, np.array([wrap(yaw - self.x[2])]), np.array([[std ** 2]]))
