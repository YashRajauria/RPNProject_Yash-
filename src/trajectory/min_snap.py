import numpy as np
import cvxpy as cp


# BASIS FUNCTIONS 
def poly_basis(tau, n=8):
    return np.array([tau**i for i in range(n)], dtype=float)



def poly_derivative_basis(tau, d, n=8):
    basis = np.zeros(n)
    for i in range(d, n):
        coef = 1
        for k in range(d):
            coef *= (i - k)
        basis[i] = coef * tau**(i - d)
    return basis



# MINIMUM SNAP 2D
def minimum_snap_2d(path, times, ellipses):

    path = np.array(path, dtype=float)
    n_seg = len(path) - 1
    n_coeff = 8

    assert len(times) == n_seg + 1
    assert len(ellipses) == n_seg

    # decision variable (x_coeff, y_coeff)
    p = cp.Variable(n_seg * n_coeff * 2)

    def idx_x(i): return i * n_coeff
    def idx_y(i): return n_seg*n_coeff + i*n_coeff

    # Cost Matrix 
    H = np.zeros((n_seg * n_coeff*2, n_seg * n_coeff * 2))
    f = np.zeros(n_seg * n_coeff * 2)

    # Cost(SNAP + TRACKING)
    for i in range(n_seg):

        T = max(times[i+1] - times[i], 1e-2)

        taus = np.linspace(0, 1, 12)
        dtau = 1.0 / len(taus)

        for tau in taus:

            basis = poly_basis(tau)
            d4 = poly_derivative_basis(tau, 4) / (T**4)
            
            ix = idx_x(i)
            iy = idx_y(i)

            #SNAP COST
            H[ix:ix+n_coeff, ix:ix+n_coeff] += dtau * np.outer(d4, d4)
            H[iy:iy+n_coeff, iy:iy+n_coeff] += dtau * np.outer(d4, d4)

            #TRACKING COST 
            alpha = 8.0
            ref = path[i] + (path[i+1] - path[i]) * tau

            H[ix:ix+n_coeff, ix:ix+n_coeff] += dtau * alpha * np.outer(basis, basis)
            H[iy:iy+n_coeff, iy:iy+n_coeff] += dtau * alpha * np.outer(basis, basis)

            # linear term
            f[ix:ix+n_coeff] += -2 * dtau * alpha * ref[0]* basis
            f[iy:iy+n_coeff] += -2 * dtau * alpha * ref[1] * basis

    # numerical stability
    H += 1e-6 * np.eye(H.shape[0])

    constraints = []

    # WAYPOINT CONSTRAINTS
    for i in range(n_seg):

        ix = idx_x(i)
        iy = idx_y(i)

        constraints += [
            poly_basis(0) @ p[ix:ix+n_coeff] == path[i, 0],
            poly_basis(1) @ p[ix:ix+n_coeff] == path[i+1, 0],

            poly_basis(0) @ p[iy:iy+n_coeff] == path[i, 1],
            poly_basis(1) @ p[iy:iy+n_coeff] == path[i+1, 1],
        ]

    # CONTINUITY (C1, C2, C3)
    for i in range(n_seg - 1):

        T1 = max(times[i+1] - times[i], 1e-2)
        T2 = max(times[i+2] - times[i+1], 1e-2)

        ix1, ix2 = idx_x(i), idx_x(i+1)
        iy1, iy2 = idx_y(i), idx_y(i+1)

        for d in range(1, 3):
            constraints += [
                poly_derivative_basis(1, d) @ p[ix1:ix1+n_coeff] / (T1**d)
                ==
                poly_derivative_basis(0, d) @ p[ix2:ix2+n_coeff] / (T2**d),

                poly_derivative_basis(1, d) @ p[iy1:iy1+n_coeff] / (T1**d)
                ==
                poly_derivative_basis(0, d) @ p[iy2:iy2+n_coeff] / (T2**d)
            ]


    # BOUNDARY CONDITIONS
    constraints += [
        poly_derivative_basis(0, 1) @ p[0:n_coeff] == 0,
        poly_derivative_basis(0, 2) @ p[0:n_coeff] == 0,
    ]

    idx_last = (n_seg - 1) * n_coeff
    T_last = max(times[-1] - times[-2], 1e-2)

    constraints += [
        poly_derivative_basis(1, 1) @ p[idx_last:idx_last+n_coeff] / T_last == 0,
        poly_derivative_basis(1, 2) @ p[idx_last:idx_last+n_coeff] / (T_last**2) == 0,
    ]



    #BASE COST 
    cost = cp.quad_form(p, cp.psd_wrap(H)) + f @ p
    # SOFT CORRIDOR CONSTRAINTS
    penalty = 800.0
    center_weight = 2.0

    for i in range(n_seg):

        center, Q = ellipses[i]

        ix = idx_x(i)
        iy = idx_y(i)

        taus = np.linspace(0, 1, 6)

        for tau in taus:
            basis = poly_basis(tau)

            x = basis @ p[ix:ix+n_coeff]
            y = basis @ p[iy:iy+n_coeff]

            pos = cp.hstack([x,y])
            diff = pos - center

            violation = cp.quad_form(diff, Q) - 1.0
            cost += penalty * cp.pos(violation)

            cost += center_weight * cp.sum_squares(diff)




    # SOLVE
    prob = cp.Problem(cp.Minimize(cost), constraints)

    try:
        prob.solve(
            solver=cp.OSQP,
            warm_start=True,
            max_iter=100000,
            verbose=False
        )
    except:
        print("[WARN] OSQP failed → trying SCS")
        prob.solve(solver=cp.SCS, max_iters=20000, verbose=False)

    if prob.status not in [cp.OPTIMAL, cp.OPTIMAL_INACCURATE]:
        raise RuntimeError(f"Optimization failed! Status: {prob.status}")

    sol = p.value

    px = sol[:n_seg*n_coeff].reshape(n_seg, n_coeff)
    py = sol[n_seg*n_coeff:].reshape(n_seg, n_coeff)

    return px,py
