import os
import control
import datetime
import numpy as np
import scipy.linalg as la
from plot import plot_contour, outlier
from control.mateqn import _is_symmetric


data_type = np.float32


def rank(A):
    return np.linalg.matrix_rank(A)


def chol(A):
    return la.cholesky(A, lower=True, check_finite=False)


def ctrb(A, B):
    return control.ctrb(A, B)


def obsv(A, C):
    return control.obsv(A, C)


def dlyap(A, Q):
    """
    X = dlyap(A, Q) solves
        :math:`X = Q + A X A^T`
    """
    return control.dlyap(A, Q, method='scipy')


def dare(A, B, Q, R):
    """
    X, L, G = dare(A, B, Q, R) solves
        :math:`X = Q + A^T X A - A^T X B (R + B^T X B)^{-1} B^T X A`
    The function returns the solution X,
    the gain matrix G = (R + B^T X B)^{-1} B^T X A,
    and the closed loop eigenvalues L, i.e., the eigenvalues of A - B G.
    """
    return control.dare(A, B, Q, R)


def get_s(transition, q):
    return dlyap(transition.transpose(), q)


def get_omega(transition, y):
    return dlyap(transition, y)


class DynamicsModel(object):

    def __init__(self, case):
        super(DynamicsModel, self).__init__()
        # dimension of state, control, observation
        self.num_state = 2
        self.num_observation = 1
        self.num_control = 1

        # parameters of discrete dynamics
        self.A = np.array([[1.1, 0.1],
                           [0.0, 1.1]], dtype=data_type)
        self.B = np.array([[0.0],
                           [0.1]], dtype=data_type)
        self.C = np.array([[1.0, 1.0]], dtype=data_type)

        # weighting matrices of utility function
        self.Q = 0.25 * np.eye(self.num_state, dtype=data_type)
        self.R = 0.20 * np.eye(self.num_control, dtype=data_type)
        self.zeros_Q = np.zeros((self.num_state, self.num_state), dtype=data_type)
        self.zeros_R = np.zeros((self.num_control, self.num_control), dtype=data_type)

        # parameters of initial states
        if case == 1:
            self.Y11 = np.array([[0.1, 0],
                                 [0, 0.1]], dtype=data_type)
            self.Y12 = np.zeros((self.num_state, self.num_state), dtype=data_type)
            self.Y22 = np.array([[0.1, 0],
                                 [0, 0.1]], dtype=data_type)
            self.Y = np.block([[self.Y11, self.Y12],
                               [self.Y12.T, self.Y22]])
            self.x_space_ctr = np.linspace(3.0, 7.0, 41)
            self.y_space_ctr = np.linspace(2.5, 6.5, 41)
            self.x_space_obs = np.linspace(-5.0, 5.0, 101)
            self.y_space_obs = np.linspace(-5.0, 5.0, 101)
        else:
            raise ValueError('error case')

        optimal_S, eigen_K, self.optimal_K = dare(self.A, self.B, self.Q, self.R)
        optimal_Omega, eigen_L, optimal_L_trans = dare(self.A.T, self.C.T, self.Y22, self.zeros_R)
        self.optimal_L = optimal_L_trans.T
        print(f'optimal_K = {self.optimal_K.tolist()}, optimal_L = {self.optimal_L.tolist()}')

    def get_perf(self, general_K, general_L):
        krk = general_K.T @ self.R @ general_K
        closed_A = np.block([[self.A - self.B @ general_K, self.B @ general_K],
                             [self.zeros_Q, self.A - general_L @ self.C]])
        closed_Q = np.block([[self.Q + krk, -krk],
                             [-krk, krk]])

        # eigenvalue_Q = np.linalg.eigvals(closed_Q)
        eigenvalue_K = np.linalg.eigvals(self.A - self.B @ general_K)
        eigenvalue_L = np.linalg.eigvals(self.A - general_L @ self.C)
        eigenvalues = eigenvalue_K.tolist() + eigenvalue_L.tolist()
        if any(abs(eigenvalue) > 1 for eigenvalue in eigenvalues):
            return outlier
        if not _is_symmetric(closed_Q):
            return outlier

        general_S = get_s(closed_A, closed_Q)
        general_Omega = get_omega(closed_A, self.Y)

        perf_S = np.trace(general_S @ self.Y)
        perf_Omega = np.trace(general_Omega @ closed_Q)
        if abs(perf_S) > outlier or abs(perf_Omega) > outlier:
            print(f'inaccurate: perf_S = {perf_S}, perf_Omega = {perf_Omega}')
            return outlier
        if abs(perf_S - perf_Omega) < 1e-4:
            # print(f'general_K = {general_K.tolist()}, general_L = {general_L.tolist()}, perf = {perf_S}')
            return perf_S
        else:
            raise ValueError('error perf')


if __name__ == '__main__':
    env = DynamicsModel(case=1)
    env.get_perf(env.optimal_K, env.optimal_L)
    time_now = datetime.datetime.now().strftime("%Y-%m-%d-%H-%M-%S")
    exp_dir = os.path.dirname(os.path.abspath(__file__)) + "/results/exp-{time}".format(time=time_now)
    os.makedirs(exp_dir, exist_ok=True)

    data_x, data_y = np.meshgrid(env.x_space_ctr, env.y_space_ctr)
    data_z = outlier * np.ones_like(data_x)
    for i, dx in enumerate(env.x_space_ctr):
        for j, dy in enumerate(env.y_space_ctr):
            general_K = np.array([[dx, dy]], dtype=data_type)
            # print(f'{dx} = {data_x[j, i]}, {dy} = {data_y[j, i]}')
            data_z[j, i] = env.get_perf(general_K, env.optimal_L)
    plot_contour(env.x_space_ctr, env.y_space_ctr, data_x, data_y, data_z, 'optimal LQR controller', exp_dir)
