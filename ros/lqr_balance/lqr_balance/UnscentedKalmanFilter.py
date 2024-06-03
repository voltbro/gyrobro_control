import numpy as np
import scipy

class UnscentedKalmanFilter():
    def __init__(self, dim_x : int, 
                       dim_u : int, 
                       dim_z : int,
                       kappa=0.0,
                       alpha=0.1,
                       beta=2
                       ) -> None:
        self.dim_x = dim_x
        self.dim_z = dim_z
        
        self.kappa = kappa
        self.alpha = alpha
        self.beta = beta

        self.H = np.zeros((dim_z, dim_x), dtype=float)
        self.R = np.zeros((dim_z, dim_z), dtype=float)
        self.Q = np.zeros((dim_x, dim_x), dtype=float)
        
        self.P = np.zeros((dim_x, dim_x), dtype=float)
        self.P_ = np.zeros((dim_x, dim_x), dtype=float)

        self.chi = np.zeros((dim_x, 2*dim_x+1), dtype=float)
        self.chi_ = np.zeros((dim_x, 2*dim_x+1), dtype=float)
        self.Z = np.zeros((dim_z, 2*dim_x+1), dtype=float)

        # self.I = np.eye(dim_x)
        self.x_hat = 0
        self.x_ = 0
        # self.dfdx = np.zeros((dim_x, dim_x), dtype=float)

        self.lamba, self.w_m, self.w_c = self.init_sigma_params(dim_x, self.kappa, self.alpha, self.beta)
        self.N = dim_x

    def init_sigma_params(self, dim_x, kappa, alpha, beta):
        N = dim_x
        lamba = alpha**2 * (N + kappa) - N
        # print(lamba)
        
        w0_m = lamba/(N + lamba)
        # print(w0_m)
        w0_c = lamba/(N + lamba) + 1 - alpha**2 + beta
        wi = 1/(2*(N + lamba))
        # print(wi)

        w_m = wi * np.ones((1, 2*N+1))
        w_m[0][0] = w0_m
        # print(w_m)
        # print(w0_m)

        w_c = np.diag((wi * np.ones((1, 2*N+1)))[0])
        w_c[0][0] = w0_c

        return lamba, w_m.reshape(2*N+1, 1), w_c


    def set_dynamics(self, dynamics):
        self.dynamics = dynamics

    def set_measurement_matrix(self, H):
        self.H = H

    def set_noise(self, R, Q):
        self.R = R
        self.Q = Q

    def set_initial_estimate(self, x0, P0):
        self.x_hat = x0
        self.P = P0

    def predict(self, u):
        # sigma transform
        self.chi[:,0] = self.x_hat.reshape(self.dim_x,)
        L_sqrt = np.linalg.cholesky((self.N + self.lamba) * self.P)
        for i in range(1, 2*self.N+1):
            if i <= self.N:
                self.chi[:,i] = (self.x_hat + L_sqrt[:,i-1].reshape(self.dim_x,1)).reshape(self.dim_x,)
            else:
                self.chi[:,i] = (self.x_hat - L_sqrt[:,i-self.N-1].reshape(self.dim_x,1)).reshape(self.dim_x,)
        
        # propagation through non-linear function
        for i in range(2*self.N+1):
            state, dfdx = self.dynamics(self.chi[:,i].reshape(self.dim_x,1), u)
            self.chi_[:,i] = state.reshape(self.dim_x,)

        # mean and covariance computation
        # print(self.chi_)
        # print(self.w_m)
        self.x_hat_ = self.chi_ @ (self.w_m)
        self.P_ = (self.chi_ - self.x_hat_) @ self.w_c @ ((self.chi_ - self.x_hat_).T) + self.Q


    def update(self, z):
        # propagate through observation matrix
        for i in range(2*self.N+1):
            self.Z[:,i] = (self.H @ self.chi_[:,i].reshape(self.dim_x, 1)).reshape(self.dim_z, )
        # mean and cross-covariance computation
        mu_z = self.Z @ (self.w_m)
        Pz = (self.Z - mu_z) @ self.w_c @ ((self.Z - mu_z).T) + self.R
        Pxz = (self.chi_ - self.x_hat_) @ self.w_c @ ((self.Z - mu_z).T)
        # Kalman Gain computation
        K = Pxz @ scipy.linalg.inv(Pz)
        # estimate state and new covariance
        self.x_hat = self.x_hat_ + K @ (z - mu_z)
        self.P = self.P_ - K @ Pz @ (K.T)

        return self.x_hat


    def step(self, z):
        self.predict()
        self.update(z)
        return self.x_hat