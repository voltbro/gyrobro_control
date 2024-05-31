import numpy as np
import scipy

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
        K = self.P_ @ self.H.T @ scipy.linalg.inv(self.H @ self.P_ @ self.H.T + self.R)
        # K = np.array([  [ 1.78742423e-02,  5.18595086e-05, -1.59225368e-04, 0.00000000e+00,  0.00000000e+00],
        #                 [ 2.05787436e-01, -5.27499210e-03,  1.60774097e-02, 0.00000000e+00,  0.00000000e+00],
        #                 [-5.27499210e-03,  5.01540130e-01,  4.81025404e-03, 0.00000000e+00,  0.00000000e+00],
        #                 [ 6.03354301e-01, -2.92940350e-01,  2.70528736e-01, 0.00000000e+00,  0.00000000e+00],
        #                 [ 4.01935243e-04,  1.20256351e-04,  9.99696497e-01, 0.00000000e+00,  0.00000000e+00],
        #                 [ 0.00000000e+00,  0.00000000e+00,  0.00000000e+00, 1.21691045e-02,  1.94945972e-02],
        #                 [ 0.00000000e+00,  0.00000000e+00,  0.00000000e+00, 3.89891943e-03,  9.80336829e-01]], dtype=float)
        # update estimate with measurement
        self.x_hat = self.x_ + K @ (z - self.H @ self.x_)
        # update the estimate uncertainty
        self.P = (self.I - K @ self.H) @ self.P_ @ ((self.I - K @ self.H).T) + K @ self.R @ K.T 
        return self.x_hat
    
    def step(self, z):
        self.predict()
        self.update(z)
        return self.x_hat