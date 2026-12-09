"""Research-only modal analysis of the FULL sampled matrix with known neutral deflation.

No plant reduction. Iterative dominant poles accelerate design; a final dense
all-pole check remains mandatory. Only verified position invariances and the
explicit detached neutral-C velocity chain may be removed from design scores.
"""
import math
import numpy as np
from scipy.linalg import eig
from scipy.sparse.linalg import eigs, ArpackNoConvergence


def quotient(plant, config):
    n = plant.n
    vectors = list(plant.position_invariances(config))
    pivots = []
    if config['contact_stiffness'] == 0:
        pivots.append(plant.base.q[0][0])
    if not config['shaft_engaged']:
        pivots.append(plant.base.q[2][0])
    free = not config['shaft_engaged'] and config['c_d'] == 0
    if free:
        v = np.zeros(n)
        v[plant.base.v[2]] = 1.
        vectors.append(v)
        pivots.append(plant.base.v[2][0])
    keep = np.asarray([i for i in range(n) if i not in pivots])
    if vectors:
        V = np.asarray(vectors).T
        Qpart = V[keep] @ np.linalg.inv(V[pivots])
        residual = plant.M0 @ V
        invariant_error = float(np.max(abs(residual[keep]-Qpart @ residual[pivots])))
        assert invariant_error < 2e-12
        assert np.max(abs(plant.H @ V)) < 1e-12
        A = plant.M0[np.ix_(keep, keep)]-Qpart @ plant.M0[np.ix_(pivots, keep)]
        B = plant.actuation[keep]-Qpart @ plant.actuation[pivots]
    else:
        A = plant.M0.copy(); B = plant.actuation.copy(); invariant_error = 0.
    H = plant.H[:, keep].copy()
    return dict(A=A, B=B, H=H, keep=keep, pivots=pivots,
                removed_positions=len(vectors)-int(free), removed_free_C_velocity=free,
                invariant_error=invariant_error)


def matrix(q, parameters):
    parameters = np.asarray(parameters).reshape(2, -1)
    per_axis = parameters.shape[1]
    return q['A'] + np.outer(q['B'][:, 0], parameters[0] @ q['H'][:per_axis]) + np.outer(q['B'][:, 1], parameters[1] @ q['H'][per_axis:])


def spectrum(q, parameters, dense=False):
    A = matrix(q, parameters)
    cutoff = .80
    fallback = None
    if dense:
        values, left, right = eig(A, left=True, right=True, check_finite=False)
        method = 'dense'
    else:
        rng = np.random.default_rng(218)
        try:
            for count in (24, 40, 64):
                values, right = eigs(A, k=count, which='LM', tol=1e-11,
                                     maxiter=1500, ncv=min(len(A), 2*count+12),
                                     v0=rng.normal(size=len(A)))
                if min(abs(values)) < cutoff:
                    break
            else:
                raise ValueError('Dominant spectrum has not reached fixed stable cutoff')
            left_values, left_vectors = eigs(A.T, k=count, which='LM', tol=1e-11,
                                             maxiter=1500, ncv=min(len(A), 2*count+12),
                                             v0=rng.normal(size=len(A)))
            left = np.zeros_like(right)
            for j, value in enumerate(values):
                # Only the retained critical band needs a left eigenvector.
                # Deep nilpotent histories can have inaccurate individual
                # eigenvalues without approaching the fixed stability limit.
                if abs(value) < cutoff or value.imag < -1e-7:
                    continue
                match = int(np.argmin(abs(left_values-value.conjugate())))
                if abs(left_values[match]-value.conjugate()) > 1e-7:
                    raise ValueError('Left/right iterative poles do not match')
                left[:, j] = left_vectors[:, match]
            method = 'iterative'
        except (ArpackNoConvergence, ValueError) as error:
            fallback = type(error).__name__+': '+str(error)[:160]
            values, left, right = eig(A, left=True, right=True, check_finite=False)
            method = 'dense_fallback'
    rows = []
    per_axis = np.asarray(parameters).size//2
    matrix_norm = max(1., np.linalg.norm(A, np.inf))
    for j, value in enumerate(values):
        if abs(value) < cutoff or value.imag < -1e-7:
            continue
        s = np.log(complex(value))/.002
        omega = abs(s.imag)
        oscillatory = omega >= 2*np.pi
        metric = float(s.real + (.05*omega if oscillatory else .5))
        overlap = np.vdot(left[:, j], right[:, j])
        if abs(overlap) <= 1e-12:
            if not dense and method == 'iterative':
                result = spectrum(q, parameters, dense=True)
                result['method'] = 'dense_fallback'; result['fallback'] = 'Ill-conditioned iterative eigenpair'
                return result
            raise ValueError('Critical pole has ill-conditioned eigenvectors')
        gains = np.asarray([np.vdot(left[:, j], q['B'][:, axis]) for axis in (0, 1)])
        ds = np.repeat(gains, per_axis)*(q['H'] @ right[:, j])/overlap/value/.002
        gradient = ds.real + (.05*np.sign(s.imag)*ds.imag if oscillatory else 0)
        vector = right[:, j]
        residual = np.linalg.norm(A @ vector.real + 1j*(A @ vector.imag)-value*vector)/matrix_norm
        if residual > 1e-9:
            if not dense and method == 'iterative':
                result = spectrum(q, parameters, dense=True)
                result['method'] = 'dense_fallback'; result['fallback'] = 'Iterative residual exceeds limit'
                return result
            raise ValueError('Critical eigenpair residual exceeds limit')
        rows.append(dict(pole=[float(value.real), float(value.imag)],
                         growth=float(s.real), frequency=float(omega/(2*np.pi)),
                         metric=metric, gradient=gradient.real.tolist(), residual=float(residual)))
    assert rows
    # Any omitted modulus <=.8 has metric <= log(.8)/.002+.05*pi/.002 < -33/s.
    omitted_metric_bound = math.log(cutoff)/.002+.05*math.pi/.002
    return dict(rows=rows, worst=max(r['metric'] for r in rows), method=method,
                fallback=fallback, computed_poles=len(values), cutoff=cutoff,
                omitted_metric_bound=omitted_metric_bound,
                final_dense_check_required=True)
