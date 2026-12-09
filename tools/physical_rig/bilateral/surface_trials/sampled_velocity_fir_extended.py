"""Research-only 8/16-sample local returned-velocity FIR, on the full BASE plant."""
import numpy as np
from scipy import sparse


class SampledExtendedVelocityFIR:
    def __init__(self, base, taps=16):
        if taps not in (8, 16):
            raise ValueError('Only explicitly validated 8/16-sample structures')
        self.base, self.taps, self.width = base, taps, taps-1
        self.basis = np.zeros((taps, self.width))
        for j in range(self.width):
            self.basis[j:j+2, j] = (1., -1.)
        self.n = base.n + 2*self.width
        self.history = np.arange(base.n, self.n).reshape(2, self.width)
        self.ah = sparse.block_diag((base.ah, np.eye(2*self.width)), format='csr')
        self.e32 = sparse.block_diag((base.e32, np.eye(2*self.width)), format='csr')
        e0 = sparse.block_diag((base.e0, np.eye(2*self.width))).toarray()
        eye = np.eye(self.n)
        self.sample_rows = np.zeros((2, self.n))
        for axis, lag in enumerate((32, 64)):
            age = base.pars[axis]['feedback_velocity_delay']/base.h + lag
            lo = int(np.floor(age)); fraction = age-lo
            self.sample_rows[axis] = ((1-fraction)*eye[base.rf[axis][lo]]
                                      + fraction*eye[base.rf[axis][lo+1]])
        self.H = np.zeros((2*self.width, self.n))
        for axis in (0, 1):
            samples = np.vstack((self.sample_rows[axis], eye[self.history[axis]]))
            self.H[axis*self.width:(axis+1)*self.width] = self.basis.T @ samples
            e0[self.history[axis][0]] = self.sample_rows[axis]
            e0[self.history[axis][1:]] = eye[self.history[axis][:-1]]
        self.e0 = sparse.csr_matrix(e0)
        half = self.ah**32
        flow = half @ self.e32 @ half
        self.M0 = (flow @ self.e0).toarray()
        self.actuation = flow[:, base.pending].toarray()

    def coefficients(self, parameters):
        return np.asarray(parameters).reshape(2, self.width) @ self.basis.T

    def matrix(self, parameters):
        x = np.asarray(parameters).reshape(2, self.width)
        return (self.M0 + np.outer(self.actuation[:, 0], x[0] @ self.H[:self.width])
                + np.outer(self.actuation[:, 1], x[1] @ self.H[self.width:]))

    def event(self, state, tick, parameters):
        if tick % 64 == 0:
            result = self.e0 @ state
            corrections = (np.asarray(parameters).reshape(2, self.width)
                           * (self.H @ state).reshape(2, self.width)).sum(axis=1)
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
            v = np.zeros(self.n); v[self.base.q[2]] = 1.
            vectors.append(v)
        return vectors
