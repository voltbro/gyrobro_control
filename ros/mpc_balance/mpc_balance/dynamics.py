import numpy as np
from numpy.linalg import inv
import control

# Balancing Robot Dynamics Equations

class BalancingRobotDynamics():
    def __init__(self, Ts=0.01):
        self.Ts = Ts


    def set_physical_params(self,
                            g = 9.81,                        # gravity acceleration [m/sec**2]
                            # Wheel parameters
                            m = 0.975,						# wheel weight [kg]
                            hw = 0.045,                      # wheel width [m]
                            R = 0.159,						# wheel radius [m]
                            # Body parameters
                            M = 4.346,                       # body weight [kg]
                            W = 0.37,						# body width [m]
                            D = 0.09,					    # body depth [m]
                            h = 0.4,						# body height [m]
                            fm = 0.0022,					    # friction coefficient between body & DC motor
                            fw = 0.0063,           			    # friction coefficient between wheel & floor
                            # Motor parameters
                            Mstator = 0.548,
                            R_stator = 0.105,                # stator radius [m]
                            hw_stator = 0.025,
                            Jm = 1e-5,						# DC motor inertia moment [kgm**2]
                            Kt = 2,						# DC motor torque constant [Nm/A]
                            n = 1							# Gear ratio
                            ):
        self.Jw = (m * R**2 / 2) - (Mstator * R_stator**2 / 2)				# wheel inertia moment [kgm**2]
        self.Jwx = (m * (3*R**2 + hw**2) / 12) - (Mstator * (3*R_stator**2 + hw_stator**2) / 12)   # wheel inertia moment around x and y axes
        self.L = h / 2						# distance of the center of mass from the wheel axle [m]
        self.Jpsi = M * self.L**2 / 3;				# body pitch inertia moment [kgm**2]
        self.Jphi = M * (W**2 + D**2) / 12	    # body yaw inertia moment [kgm**2]

        self.g = g
        self.m = m
        self.hw = hw
        self.R = R
        self.M = M
        self.W = W
        self.D = D
        self.h = h
        self.fm = fm
        self.fw = fw
        self.Mstator = Mstator
        self.R_stator = R_stator
        self.hw_stator = hw_stator
        self.Jm = Jm
        self.Kt = Kt
        self.n = n

        self.__cals_basic_params()
    

    def __cals_basic_params(self):
        self.alpha = self.n * self.Kt
        self.beta = self.fm

        self.F_11 = 2*(self.beta+self.fw)
        self.F_12 = -2*self.beta
        self.F_21 = -2*self.beta
        self.F_22 = 2*self.beta

        self.E_11 = (2*self.m +self.M) * self.R**2 + 2 * self.Jw + 2*self.n**2*self.Jm
        self.E_12 = self.M*self.L*self.R - 2*self.n**2*self.Jm
        self.E_21 = self.E_12
        self.E_22 = self.M*self.L**2 + self.Jpsi + 2*self.n**2*self.Jm
        self.detE = self.E_11*self.E_22 - self.E_12*self.E_21

        self.I = 0.5*self.m*self.W**2 + self.Jphi + (self.W**2/(2*self.R**2))*(self.Jw + self.n**2*self.Jm)
        self.J = (self.W**2/(2*self.R**2))*(self.beta + self.fw)
        self.K = (self.W/(2*self.R))*self.alpha

        self.LMG = self.L*self.M*self.g
        self.L2M = self.L**2*self.M
        self.LMR = self.L*self.M*self.R

        self.E = np.array ([[self.E_11,   self.E_12],
                            [self.E_21,   self.E_22]], dtype=float)
        self.F = np.array ([[self.F_11,   self.F_12],
                            [self.F_21,   self.F_22]], dtype=float)
        self.G = np.array ([[0,   0],
                            [0,  -self.LMG]], dtype=float)
        self.H = np.array ([[self.alpha,    self.alpha],
                            [-self.alpha,  -self.alpha]], dtype=float)
        

    # Return A, B, C matrices
    def linear_dynamics(self):
        # State Space Matrices
        A1 = np.array([[0, 0,   1, 0],
                        [0, 0,   0, 1],
                        [0, 0,   0, 0],
                        [0, 0,   0, 0]], dtype=float)
        A1[2:4, 0:2] = np.matmul(-inv(self.E), self.G)
        A1[2:4, 2:4] = np.matmul(-inv(self.E), self.F)

        B1 = np.array([ [0, 0],
                        [0, 0],
                        [0, 0],
                        [0, 0]], dtype=float)
        B1[2:4, 0:2] = np.matmul(inv(self.E), self.H)
        C1 = np.array([ [1, 0, 0, 0],
                        [0, 1, 0, 0],
                        [0, 0, 1, 0],
                        [0, 0, 0, 1]], dtype=float)
        D1 = np.zeros((4, 2))
        A2 = np.array([[0,  1],
                        [0,  -self.J/self.I]], dtype=float)
        B2 = np.array([ [ 0,              0],
                        [-self.K/self.I,  self.K/self.I]], dtype=float)
        C2 = np.array([[1, 0],
                    [0, 1]], dtype=float)
        D2 = np.zeros((2,2))
        # State space models
        s1 = control.ss(A1, B1, C1, D1)
        s1.set_states =  ['theta', 'psi', 'theta_dot', 'psi_dot']
        s1.set_inputs =  ['il', 'ir']
        s1.set_outputs = ['theta', 'psi', 'theta_dot', 'psi_dot']
        s2 = control.ss(A2, B2, C2, D2)
        s2.set_states(['phi', 'phi_dot'])
        s2.set_inputs(['il', 'ir'])
        s2.set_outputs(['phi', 'phi_dot'])

        # Add a fifth state - integral of theta
        s0 = control.tf2ss([1], [1,0])
        s0.set_states = 'theta_int'
        s0.set_outputs = 'theta_int'
        s3 = control.append(s0, s1)
        s3.A[0, 1] = 1
        s3.B = s3.B[:, 1:]
        s3.D = s3.D[:, 1:]
        s3.set_inputs(['il', 'ir'])

        # Add phi and phi_dot states (from s2 system)
        s4 = control.append(s3, s2)
        s4.B[-1, 0:2] = s4.B[-1, 2:4]
        s4.B = s4.B[:, 0:2]
        s4.D = s4.D[:, 0:2]
        s4.set_inputs(['il', 'ir'])

        # Convert s4 to discrete-time domain
        s5 = control.sample_system(s4, self.Ts, method='bilinear')

        return s5.A, s5.B

    # Return state vector and Jacobian
    def nonlinear_dynamics(self, x, u):
        sin_x2 = np.sin(x[2][0])
        cos_x2 = np.cos(x[2][0])

        a = (-self.F_21*x[3][0] - self.F_22*x[4][0] + self.L2M*x[6][0]**2*sin_x2*np.cos(x[2][0]) + self.LMG*sin_x2 + self.alpha*(-u[0][0] - u[1][0]))/self.detE
        b = (-self.F_11*x[3][0] - self.F_12*x[4][0] + self.LMR*x[4][0]**2*sin_x2 + self.alpha*(u[0][0] + u[1][0]))/self.detE
        
        eq4 = -self.E_12*a + self.E_22*b
        eq5 = self.E_11*a - self.E_21*b
        eq6 = (-self.J*x[6][0] + self.K*(-u[0][0] + u[1][0]) - 2*self.L2M*x[4][0]*x[6][0]*sin_x2*cos_x2)/self.I

        state = np.array([
                        [x[0][0] + x[1][0]*self.Ts], 
                        [x[1][0] + x[3][0]*self.Ts], 
                        [x[2][0] + x[4][0]*self.Ts], 
                        [x[3][0] + eq4*self.Ts], 
                        [x[4][0] + eq5*self.Ts],
                        [x[5][0] + x[6][0]*self.Ts], 
                        [x[6][0] + eq6*self.Ts]
                        ] , dtype=float)
        
        jacobian = np.eye(7)

        jacobian[0][1] = self.Ts
        jacobian[1][3] = self.Ts
        jacobian[2][4] = self.Ts
        jacobian[5][6] = self.Ts

        jacobian[3][2] = -self.Ts*self.L*self.M*(self.E_12*(-2*self.L*state[6][0]**2*np.sin(state[2][0])**2 + self.L*state[6][0]**2 + self.g*np.cos(state[2][0])) - self.E_22*self.R*state[4][0]**2*np.cos(state[2][0]))/self.detE
        jacobian[3][3] = (self.Ts*(self.E_12*self.F_21 - self.E_22*self.F_11) + self.detE)/self.detE
        jacobian[3][4] = self.Ts*(self.E_12*self.F_22 - self.E_22*(self.F_12 - 2*self.LMR*state[4][0]*np.sin(state[2][0])))/self.detE
        jacobian[3][6] = -self.Ts*self.E_12*self.L2M*state[6][0]*np.sin(2*state[2][0])/self.detE
        jacobian[4][2] = self.Ts*self.L*self.M*(self.E_11*(-2*self.L*state[6][0]**2*np.sin(state[2][0])**2 + self.L*state[6][0]**2 + self.g*np.cos(state[2][0])) - self.E_21*self.R*state[4][0]**2*np.cos(state[2][0]))/self.detE
        jacobian[4][3] = self.Ts*(-self.E_11*self.F_21 + self.E_21*self.F_11)/self.detE
        jacobian[4][4] = (-self.Ts*(self.E_11*self.F_22 - self.E_21*(self.F_12 - 2*self.LMR*state[4][0]*np.sin(state[2][0]))) + self.detE)/self.detE
        jacobian[4][6] = self.Ts*self.E_11*self.L2M*state[6][0]*np.sin(2*state[2][0])/self.detE

        jacobian[6][2] = -2*self.Ts*self.L2M*state[4][0]*state[6][0]*np.cos(2*state[2][0])/self.I
        jacobian[6][4] = -self.Ts*self.L2M*state[6][0]*np.sin(2*state[2][0])/self.I
        jacobian[6][6] = (-self.Ts*(self.J + self.L2M*state[4][0]*np.sin(2*state[2][0])) + self.I)/self.I

        return state, jacobian
    
def main():
    dyn = BalancingRobotDynamics(0.01)
    dyn.set_physical_params(
                            g = 9.81,                        # gravity acceleration [m/sec**2]
                            # Wheel
                            m = 0.975,						# wheel weight [kg]
                            hw = 0.045,                      # wheel width [m]
                            R = 0.159,						# wheel radius [m]

                            
                            # Body
                            M = 4.346,                       # body weight [kg]
                            W = 0.37,						# body width [m]
                            D = 0.09,					    # body depth [m]
                            h = 0.4,						# body height [m]

                            fm = 0.0022,					    # friction coefficient between body & DC motor
                            fw = 0.0063,           			    # friction coefficient between wheel & floor

                            # Motors parameters
                            Jm = 1e-5,						# DC motor inertia moment [kgm**2]
                            Kt = 2,						# DC motor torque constant [Nm/A]
                            n = 1,							# Gear ratio
                            Mstator = 0.548,
                            R_stator = 0.105,                # stator radius [m]
                            hw_stator = 0.025,
                            )
    A, B = dyn.linear_dynamics()
    print("||  Linear Dynamics  ||")
    print("|||||||||  A  |||||||||")
    print(A)
    print("|||||||||  B  |||||||||")
    print(B)

    pre_x = np.array([[0], [0], [0], [0], [0], [0], [0]], dtype=float)
    u = np.array([[0], [0]], dtype=float)

    for i in range(5):
        for k in range(7):
            pre_x[k][0] = i+k
            u[0][0] = i
            u[1][0] = k
        x, dfdx = dyn.nonlinear_dynamics(pre_x, u)
        print("========================")
        print(f"pre_x = {pre_x}")
        print(f"u = {u}")
        print(f"x = {x}")
        print(f"dfdx = {dfdx}")




if __name__ == '__main__':
    main()