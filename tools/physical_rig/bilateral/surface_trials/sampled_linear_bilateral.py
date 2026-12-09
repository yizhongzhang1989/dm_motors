"""Research-only sampled BASE linearization, with explicit high-rate histories.

No codec, tanh, dry friction, overrun-brake activation, gap switching or hardware
admission. Native and returned sensing paths remain separate. The host runs at
500 Hz; A and B commands arrive 1 and 2 ms after each host computation.
"""
import math
import numpy as np
from scipy import sparse


def shape(k):
    if not math.isfinite(k) or not 20 <= k <= 1000:
        raise ValueError('K20..1000 required')
    high = k if k <= 35 else 35 if k <= 100 else 35+(k-100)/10 if k <= 200 else 45+(k-200)/60 if k <= 500 else 50
    return high/k, .5+max(0., k-500)/500


class SampledLinearBilateral:
    h = 1/32000
    period = 64

    def __init__(self, models, stiffness, inertia_factor=1, c_d=0.,
                 local=.5, coupling=.25, shaft_engaged=True, contact_stiffness=0.):
        if inertia_factor not in (1, 4) or c_d not in (0., 205*5/4095):
            raise ValueError('Explicit J1/J4, C neutral or D205 only')
        if not (.25 <= local <= 1.5 and 0 <= coupling <= .35):
            raise ValueError('Original damping range required')
        self.pars = [dict(models['defaults']['parameters'], **models['motors'][f'motor_{a}']['parameters']) for a in (1, 2, 3)]
        for i in (0, 2):
            self.pars[i]['inertia'] *= inertia_factor
        assert all(p['velocity_time_constant'] == 0 and p['feedback_velocity_source'] == 'physical' for p in self.pars)
        self.ks = models['couplings']['ac']['stiffness'] if shaft_engaged else 0.
        self.ds = models['couplings']['ac']['damping'] if shaft_engaged else 0.
        self.k, self.local, self.coupling = stiffness, local, coupling
        self.ratio, self.tau = shape(stiffness)
        self.kd = [local+2*coupling, local+2*coupling, c_d]
        self.layout = {}; n = 0

        def reserve(name, size):
            nonlocal n
            self.layout[name] = np.arange(n, n+size); n += size
            return self.layout[name]

        # Index zero is the current state; all older entries have an explicit age.
        self.q = [reserve(f'q{a}', size) for a, size in enumerate((97, 65, 1))]
        self.v = [reserve(f'v{a}', math.ceil(p['velocity_delay']/self.h)+1) for a, p in enumerate(self.pars)]
        self.rf = [reserve(f'reported_filter{a}', math.ceil(self.pars[a]['feedback_velocity_delay']/self.h)+lag+1) for a, lag in enumerate((32, 64))]
        self.torque = reserve('torque', 3)
        self.peer = reserve('peer', 2)
        self.memory = reserve('spring_memory', 1)[0]
        self.previous = reserve('previous_error', 1)[0]
        self.pending = reserve('pending_host_u', 2)
        self.applied = reserve('applied_host_u', 2)
        self.n = n
        eye = np.eye(n)

        def delayed(indices, delay):
            x = delay/self.h; lo = math.floor(x); fraction = x-lo
            assert lo < len(indices) and (fraction == 0 or lo+1 < len(indices))
            row = (1-fraction)*eye[indices[lo]]
            if fraction:
                row = row+fraction*eye[indices[lo+1]]
            return row

        self.internal_rows = np.array([delayed(self.v[a], p['velocity_delay']) for a, p in enumerate(self.pars)])
        self.reported_rows = np.array([delayed(self.rf[a], self.pars[a]['feedback_velocity_delay']) for a in (0, 1)])
        latest_rows = [delayed(self.rf[a], self.pars[a]['feedback_velocity_delay']+lag*self.h) for a, lag in enumerate((32, 64))]
        ah = eye.copy(); bh = np.zeros((n, 3))
        shaft = -self.ks*(eye[self.q[0][0]]+eye[self.q[2][0]])-self.ds*(eye[self.v[0][0]]+eye[self.v[2][0]])
        for a, p in enumerate(self.pars):
            for history in (self.q[a], self.v[a]):
                for j in range(1, len(history)):
                    ah[history[j]] = eye[history[j-1]]
            alpha = -math.expm1(-self.h/p['torque_time_constant'])
            u = eye[self.applied[a]] if a < 2 else np.zeros(n)
            tr = (1-alpha)*eye[self.torque[a]] + alpha*(u-self.kd[a]*self.internal_rows[a])
            ah[self.torque[a]] = tr
            drive = tr + (shaft if a != 1 else -contact_stiffness*eye[self.q[a][0]])
            b, J = p['viscous_friction'], p['inertia']
            exponent = b*self.h/J
            phi1 = 1 if exponent == 0 else -math.expm1(-exponent)/exponent
            if exponent >= 1e-4:
                gv = -math.expm1(-exponent)/b
                gq = self.h*(1-phi1)/b
            else:
                phi2 = .5+exponent*(-1/6+exponent*(1/24+exponent*(-1/120+exponent/720)))
                gv = self.h/J*phi1
                gq = self.h**2/J*phi2
            ah[self.v[a][0]] = math.exp(-exponent)*eye[self.v[a][0]]+gv*drive
            ah[self.q[a][0]] = eye[self.q[a][0]]+self.h*phi1*eye[self.v[a][0]]+gq*drive
            bh[self.v[a][0], a] = gv
            bh[self.q[a][0], a] = gq
        for a, history in enumerate(self.rf):
            for j in range(1, len(history)):
                ah[history[j]] = eye[history[j-1]]
            alpha = -math.expm1(-self.h/self.pars[a]['feedback_velocity_time_constant'])
            ah[history[0]] = (1-alpha)*eye[history[0]]+alpha*ah[self.v[a][0]]
            bh[history[0]] = alpha*bh[self.v[a][0]]
        e0 = eye.copy(); e32 = eye.copy()
        # At phase zero, apply last cycle's B command BEFORE computing this cycle.
        e0[self.applied[1]] = eye[self.pending[1]]
        alpha = -math.expm1(-.002/.008)
        peers = [(1-alpha)*eye[self.peer[a]]+alpha*latest_rows[a] for a in (0, 1)]
        for a in (0, 1):
            e0[self.peer[a]] = peers[a]
        error = .5*(eye[self.q[0][32]]+eye[self.q[0][96]])-eye[self.q[1][64]]
        alpha = .002/(2*self.tau)
        memory = ((1-alpha)*eye[self.memory]+alpha*(error+eye[self.previous]))/(1+alpha)
        spring = -stiffness*(self.ratio*error+(1-self.ratio)*memory)
        common = coupling*(peers[0]+peers[1])
        e0[self.memory] = memory; e0[self.previous] = error
        e0[self.pending[0]] = common+spring
        e0[self.pending[1]] = common-spring
        e32[self.applied[0]] = eye[self.pending[0]]
        self.ah, self.bh = sparse.csr_matrix(ah), sparse.csr_matrix(bh)
        self.e0, self.e32 = sparse.csr_matrix(e0), sparse.csr_matrix(e32)

    def cycle_matrix(self):
        half = self.ah**32
        return (half @ self.e32 @ half @ self.e0).toarray()

    def event(self, state, tick):
        if tick % 64 == 0:
            return self.e0 @ state
        if tick % 64 == 32:
            return self.e32 @ state
        return state

    def outputs(self, state):
        return np.concatenate(([state[h[0]] for h in self.q], [state[h[0]] for h in self.v],
                               state[self.torque], self.internal_rows @ state, self.reported_rows @ state,
                               state[self.peer], [state[self.memory], state[self.previous]],
                               state[self.pending], state[self.applied]))
