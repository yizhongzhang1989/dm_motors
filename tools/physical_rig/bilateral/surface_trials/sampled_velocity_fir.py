"""Research-only finite-history phase compensation around validated sampled BASE.

Two local returned-velocity paths, eight samples each, at the existing 500 Hz
host schedule. Seven first-difference coefficients per axis enforce zero DC and zero response to a constant velocity after history has filled. No C
measurement is available to this compensation. This is not a runtime selector.
"""
import numpy as np
from scipy import sparse


class SampledVelocityFIR:
    taps = 8
    basis = np.zeros((8, 7))
    for j in range(7):
        basis[j:j+2, j] = (1., -1.)

    def __init__(self, base):
        self.base = base
        self.n = base.n + 14
        self.history = np.arange(base.n, self.n).reshape(2, 7)
        self.ah = sparse.block_diag((base.ah, np.eye(14)), format='csr')
        self.e32 = sparse.block_diag((base.e32, np.eye(14)), format='csr')
        e0 = sparse.block_diag((base.e0, np.eye(14))).toarray()
        eye = np.eye(self.n)
        self.sample_rows = np.zeros((2, self.n))
        for axis, lag in enumerate((32, 64)):
            age = base.pars[axis]['feedback_velocity_delay']/base.h + lag
            lo = int(np.floor(age)); fraction = age-lo
            self.sample_rows[axis] = ((1-fraction)*eye[base.rf[axis][lo]]
                                      + fraction*eye[base.rf[axis][lo+1]])
        self.H = np.zeros((14, self.n))
        for axis in (0, 1):
            samples = np.vstack((self.sample_rows[axis], eye[self.history[axis]]))
            self.H[axis*7:(axis+1)*7] = self.basis.T @ samples
            e0[self.history[axis][0]] = self.sample_rows[axis]
            e0[self.history[axis][1:]] = eye[self.history[axis][:-1]]
        self.e0 = sparse.csr_matrix(e0)
        half = self.ah**32
        flow = half @ self.e32 @ half
        self.M0 = (flow @ self.e0).toarray()
        self.actuation = flow[:, base.pending].toarray()

    def coefficients(self, parameters):
        return np.asarray(parameters).reshape(2, 7) @ self.basis.T

    def matrix(self, parameters):
        x = np.asarray(parameters).reshape(2, 7)
        return (self.M0 + np.outer(self.actuation[:, 0], x[0] @ self.H[:7])
                + np.outer(self.actuation[:, 1], x[1] @ self.H[7:]))

    def event(self, state, tick, parameters):
        if tick % 64 == 0:
            result = self.e0 @ state
            corrections = (np.asarray(parameters).reshape(2, 7)
                           * (self.H @ state).reshape(2, 7)).sum(axis=1)
            result[self.base.pending] += corrections
            return result
        if tick % 64 == 32:
            return self.e32 @ state
        return state

    def position_invariances(self, config):
        vectors = []
        if config['contact_stiffness'] == 0:
            v = np.zeros(self.n)
            v[self.base.q[0]] = v[self.base.q[1]] = 1.
            if config['shaft_engaged']:
                v[self.base.q[2]] = -1.
            vectors.append(v)
        if not config['shaft_engaged']:
            v = np.zeros(self.n)
            v[self.base.q[2]] = 1.
            vectors.append(v)
        return vectors
