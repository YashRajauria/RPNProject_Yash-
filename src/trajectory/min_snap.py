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


# MINIMUM SNAP 3D
def minimum_snap_3d(path, times, ellipsoids):
    path = np.array(path, dtype=float)
    n_seg = len(path) - 1
    n_coeff = 8

    #decision variable (x_coeff, y_coeff, z_coeff)
    p = cp.Variable(n_seg * n_coeff * 3)

    def idx_x(i): return i * n_coeff
    def idx_y(i): return n_seg*n_coeff + i*n_coeff
    def idx_z(i): return 2 * n_seg * n_coeff + i * n_coeff

    # Cost Matrix 
    H = np.zeros((n_seg * n_coeff*3, n_seg * n_coeff * 3))
    f = np.zeros(n_seg * n_coeff * 3)

    # Cost(SNAP + TRACKING)
    for i in range(n_seg):
        T = max(times[i+1] - times[i], 1e-2)
        taus = np.linspace(0, 1, 12)
        dtau = 1.0 / len(taus)

        for tau in taus:
            basis = poly_basis(tau)
            d4 = poly_derivative_basis(tau, 4) / (T**4)

            indices = [idx_x(i), idx_y(i), idx_z(i)]
            ref_vals = path[i] + (path[i+1] - path[i]) * tau 

            for axis, start_idx in enumerate(indices):
                #SNAP COST 
                H[start_idx:start_idx+n_coeff, start_idx:start_idx+n_coeff] += dtau * np.outer(d4, d4)
                #TRACKING COST 
                alpha = 8.0
                H[start_idx:start_idx+n_coeff, start_idx:start_idx+n_coeff] += dtau * alpha * np.outer(basis, basis)
                f[start_idx:start_idx+n_coeff] += -2 * dtau * alpha *ref_vals[axis] * basis

    # numerical stability
    H += 1e-6 * np.eye(H.shape[0])
    constraints = []

    # WAYPOINT CONSTRAINTS
    for i in range(n_seg):
        ix, iy, iz = idx_x(i), idx_y(i), idx_z(i)

        # Positions at boundaries 
        for axis_idx, start_idx in enumerate([ix, iy, iz]):
            constraints += [
                poly_basis(0) @ p[start_idx:start_idx+n_coeff] == path[i, axis_idx],
                poly_basis(1) @ p[start_idx:start_idx+n_coeff] == path[i+1, axis_idx]
            ]

    # CONTINUITY (C1, C2, C3)
    for i in range(n_seg - 1):
        T1 = max(times[i+1] - times[i], 1e-2)
        T2 = max(times[i+2] - times[i+1], 1e-2)
        
        for d in range(1, 3):
            for axis_func in [idx_x, idx_y, idx_z]:
                idx1, idx2 = axis_func(i), axis_func(i+1)
                constraints += [
                    poly_derivative_basis(1, d) @ p[idx1:idx1+n_coeff] / (T1**d) ==
                    poly_derivative_basis(0, d) @ p[idx2:idx2+n_coeff] / (T2**d)
            ]

    # BOUNDARY CONDITIONS (Start/End velocity & accel = 0)
    for axis_func in [idx_x, idx_y, idx_z]:
        constraints += [
            poly_derivative_basis(0, 1) @ p[axis_func(0):axis_func(0)+n_coeff] == 0,
            poly_derivative_basis(1, 1) @ p[axis_func(n_seg-1):axis_func(n_seg-1)+n_coeff] == 0,
        ]



    #BASE COST 
    objective_cost = cp.quad_form(p, cp.psd_wrap(H)) + f @ p

    # SOFT CORRIDOR CONSTRAINTS
    penalty = 800.0
    for i in range(n_seg):
        # Accessing dictionary keys instead of unpacking a tuple 
        ell = ellipsoids[i]
        center = ell['center']
        Q = ell['Q']

        ix, iy, iz = idx_x(i), idx_y(i), idx_z(i)

        for tau in np.linspace(0,1,8):
            basis = poly_basis(tau)
            pos = cp.hstack([basis @ p[ix:ix+n_coeff],
                             basis @ p[iy:iy+n_coeff],
                             basis @ p[iz:iz+n_coeff]])
            diff = pos - center

            violation = cp.quad_form(diff, Q) - 1.0
            objective_cost += penalty * cp.pos(violation)

    prob = cp.Problem(cp.Minimize(objective_cost), constraints)
    print("[INFO] Starting SCS Solver...")
    prob.solve(solver=cp.SCS, verbose=True, eps=1e-3)


    sol = p.value 
    if sol is None:
        raise ValueError("Solver failed to find a solution.")
    px = sol[idx_x(0):idx_x(n_seg)].reshape(n_seg, n_coeff)
    py = sol[idx_y(0):idx_y(n_seg)].reshape(n_seg, n_coeff)
    pz = sol[idx_z(0):idx_z(n_seg)].reshape(n_seg, n_coeff)

    return px,py,pz 
