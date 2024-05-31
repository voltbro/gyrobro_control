import numpy as np

class LinearKalmanFilter():
    def __init__(self, dim_x : int, dim_u : int, dim_z : int) -> None:
        
        self.F = np.zeros((dim_x, dim_x), dtype=float)
        self.G = np.zeros((dim_x, dim_u), dtype=float)
        self.H = np.zeros((dim_z, dim_x), dtype=float)
        self.R = np.zeros((dim_z, dim_z), dtype=float)
        self.Q = np.zeros((dim_x, dim_x), dtype=float)
        
        self.P = np.zeros((dim_x, dim_x), dtype=float)
        self.P_ = np.zeros((dim_x, dim_x), dtype=float)

        self.I = np.eye(dim_x)
        self.x_hat = 0
        self.x_ = 0

    def set_dynamics(self, F, G):
        self.F = F
        self.G = G

    def set_measurement_matrix(self, H):
        self.H = H

    def set_noise(self, R, Q):
        self.R = R
        self.Q = Q

    def set_initial_estimate(self, x0, P0):
        self.x_hat = x0
        self.P = P0

    def predict(self, u):
        # extrapolate the state
        self.x_ = self.F @ self.x_hat + self.G @ u
        # extrapolate uncertainty
        self.P_ = self.F @ self.P @ self.F.T + self.Q

    def update(self, z):
        # compute the Kalman Gain
        K = self.P_ @ self.H.T @ np.linalg.inv(self.H @ self.P_ @ self.H.T + self.R)
        # update estimate with measurement
        self.x_hat = self.x_ + K @ (z - self.H @ self.x_)
        # update the estimate uncertainty
        self.P = (self.I - K @ self.H) @ self.P_ @ ((self.I - K @ self.H).T) + K @ self.R @ K.T 
        return self.x_hat
    
    def step(self, z):
        self.predict()
        self.update(z)
        return self.x_hat