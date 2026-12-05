#!/usr/bin/env python3
"""Genuine 3D 8-node hexahedral (H8) Linear Elastic FEA + SIMP Sensitivity Engine.

Designed for FDM 3D-printed parts (transversely isotropic / orthotropic PLA with
distinct in-plane XY stiffness/strength and weaker Z-layer adhesion).

Features:
- Exact 2x2x2 Gauss-Legendre quadrature for H8 brick elements (unit cube or
  general rectangular voxel dx x dy x dz).
- Transversely isotropic elasticity aligned to the actual print-bed Z axis.
- Voxelization of arbitrary closed Manifold3D solids via exact ray-casting /
  point-in-mesh (using 2D slice polygons from Manifold3D!).
- Sparse global stiffness assembly + direct/iterative solver (scipy.sparse.linalg).
- Computes:
    * Max von Mises stress (MPa)
    * Max principal stress sigma_1 (MPa, Rankine brittle criterion)
    * Max interlayer tensile stress sigma_z_print (MPa, FDM layer-splitting)
    * Max displacement (mm) and equivalent strain
    * Sum of reaction forces (N) for static equilibrium check
    * Factor of Safety (min across in-plane yield, brittle principal, and Z-layer)
    * Element strain energy density (for SIMP / BESO topology optimization guidance)
"""
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import cg, spsolve


@dataclass
class FDMMaterial:
    """Anisotropic FDM printed material properties (conservative Ender-6 PLA defaults)."""
    name: str = 'FDM PLA (Ender-6, 0.2 mm layers, 3 walls, 25-30% infill)'
    density_g_cm3: float = 1.24      # solid filament density
    fill_factor: float = 0.55        # effective weight factor (3 walls + 25-30% infill)
    E_xy: float = 2600.0             # MPa (N/mm^2), in-plane Young's modulus (conservative FDM)
    E_z: float = 2100.0              # MPa (N/mm^2), build-direction (layer-to-layer) modulus
    nu_xy: float = 0.35              # in-plane Poisson's ratio
    nu_xz: float = 0.33              # out-of-plane Poisson's ratio
    G_xz: float = 820.0              # MPa, interlaminar shear modulus
    sigma_y_xy: float = 38.0         # MPa, conservative in-plane tensile/yield strength
    sigma_uts_xy: float = 45.0       # MPa, in-plane ultimate tensile strength
    sigma_z_layer: float = 20.0      # MPa, interlayer adhesion tensile strength (Z build axis)


def constitutive_matrix(mat: FDMMaterial, print_z_axis: int = 2) -> np.ndarray:
    """6x6 transversely isotropic elasticity matrix D (Voigt: xx, yy, zz, xy, yz, xz)
    with the weak layer-adhesion axis along `print_z_axis` (0=X, 1=Y, 2=Z in part frame)."""
    Ex, Ez = mat.E_xy, mat.E_z
    nuxy, nuxz = mat.nu_xy, mat.nu_xz
    nuzx = nuxz * (Ez / Ex)
    Gxy = Ex / (2.0 * (1.0 + nuxy))
    Gxz = mat.G_xz

    # Build compliance S in canonical frame where axis 2 is the print Z axis
    S = np.zeros((6, 6), dtype=np.float64)
    S[0, 0] = S[1, 1] = 1.0 / Ex
    S[2, 2] = 1.0 / Ez
    S[0, 1] = S[1, 0] = -nuxy / Ex
    S[0, 2] = S[2, 0] = -nuzx / Ez
    S[1, 2] = S[2, 1] = -nuzx / Ez
    S[3, 3] = 1.0 / Gxy
    S[4, 4] = 1.0 / Gxz
    S[5, 5] = 1.0 / Gxz
    D_can = np.linalg.inv(S)

    if print_z_axis == 2:
        return D_can
    # Permute axes so canonical axis 2 maps to print_z_axis
    # Axis permutation p[new_axis] = old_axis
    if print_z_axis == 0:
        # new (0,1,2) = old (2,0,1)
        P_norm = [2, 0, 1]
    else:  # print_z_axis == 1
        # new (0,1,2) = old (0,2,1)
        P_norm = [0, 2, 1]
    # Shear Voigt mapping: 3=(0,1), 4=(1,2), 5=(0,2)
    pair_to_idx = {(0, 1): 3, (1, 0): 3, (1, 2): 4, (2, 1): 4, (0, 2): 5, (2, 0): 5}
    perm = [
        P_norm[0], P_norm[1], P_norm[2],
        pair_to_idx[(P_norm[0], P_norm[1])],
        pair_to_idx[(P_norm[1], P_norm[2])],
        pair_to_idx[(P_norm[0], P_norm[2])],
    ]
    return D_can[np.ix_(perm, perm)]


def hex8_stiffness_and_B(dx: float, dy: float, dz: float, D: np.ndarray) -> Tuple[np.ndarray, List[np.ndarray]]:
    """Exact 24x24 stiffness matrix Ke and list of 8 Gauss-point 6x24 strain-displacement matrices
    for an 8-node hexahedral brick element of dimensions (dx, dy, dz).
    Local node ordering:
      0:(-,-,-), 1:(+,-,-), 2:(+,+,-), 3:(-,+,-),
      4:(-,-,+), 5:(+,-,+), 6:(+,+,+), 7:(-,+,+)
    """
    node_xi = np.array([
        [-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
        [-1, -1,  1], [1, -1,  1], [1, 1,  1], [-1, 1,  1],
    ], dtype=np.float64)

    def B_at(xi, eta, zeta):
        dN_dxi = 0.125 * node_xi[:, 0] * (1 + node_xi[:, 1] * eta) * (1 + node_xi[:, 2] * zeta)
        dN_deta = 0.125 * (1 + node_xi[:, 0] * xi) * node_xi[:, 1] * (1 + node_xi[:, 2] * zeta)
        dN_dzeta = 0.125 * (1 + node_xi[:, 0] * xi) * (1 + node_xi[:, 1] * eta) * node_xi[:, 2]
        dNx = dN_dxi * (2.0 / dx)
        dNy = dN_deta * (2.0 / dy)
        dNz = dN_dzeta * (2.0 / dz)
        B = np.zeros((6, 24), dtype=np.float64)
        for a in range(8):
            c = 3 * a
            B[0, c] = dNx[a]
            B[1, c + 1] = dNy[a]
            B[2, c + 2] = dNz[a]
            B[3, c] = dNy[a];     B[3, c + 1] = dNx[a]
            B[4, c + 1] = dNz[a]; B[4, c + 2] = dNy[a]
            B[5, c] = dNz[a];     B[5, c + 2] = dNx[a]
        return B

    gp = 1.0 / np.sqrt(3.0)
    detJ = (dx * dy * dz) / 8.0
    Ke = np.zeros((24, 24), dtype=np.float64)
    B_gps = []
    for xi in (-gp, gp):
        for eta in (-gp, gp):
            for zeta in (-gp, gp):
                B = B_at(xi, eta, zeta)
                Ke += (B.T @ D @ B) * detJ
                B_gps.append(B)
    return Ke, B_gps


def _points_in_polygons(xs: np.ndarray, ys: np.ndarray, polys: List[np.ndarray]) -> np.ndarray:
    """Vectorized even-odd point-in-polygon test on 2D grid (nx, ny) for a list of closed 2D rings."""
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    inside = np.zeros(X.shape, dtype=bool)
    for poly in polys:
        p = np.asarray(poly, dtype=np.float64)
        if len(p) < 3:
            continue
        x0, y0 = p[:, 0], p[:, 1]
        x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
        for i in range(len(p)):
            yi, yj = y0[i], y1[i]
            if yi == yj:
                continue
            cond = (yi > Y) != (yj > Y)
            if not np.any(cond):
                continue
            xi, xj = x0[i], x1[i]
            x_int = (xj - xi) * (Y[cond] - yi) / (yj - yi) + xi
            inside[cond] ^= (X[cond] < x_int)
    return inside


def voxelize_manifold(m, voxel_size: Tuple[float, float, float]) -> Tuple[np.ndarray, np.ndarray, Tuple[float, float, float]]:
    """Convert a closed Manifold3D solid into a 3D boolean occupancy grid (nx, ny, nz)
    using exact Manifold3D z-slices. Returns (occ, origin, (dx, dy, dz))."""
    bb = np.array(m.bounding_box(), dtype=np.float64)
    lo, hi = bb[:3], bb[3:]
    dx, dy, dz = voxel_size
    nx = max(1, int(np.ceil((hi[0] - lo[0]) / dx)))
    ny = max(1, int(np.ceil((hi[1] - lo[1]) / dy)))
    nz = max(1, int(np.ceil((hi[2] - lo[2]) / dz)))
    # Fit grid cleanly over bounding box
    dx = (hi[0] - lo[0]) / nx
    dy = (hi[1] - lo[1]) / ny
    dz = (hi[2] - lo[2]) / nz
    xs = lo[0] + (np.arange(nx) + 0.5) * dx
    ys = lo[1] + (np.arange(ny) + 0.5) * dy
    zs = lo[2] + (np.arange(nz) + 0.5) * dz

    occ = np.zeros((nx, ny, nz), dtype=bool)
    for k, z in enumerate(zs):
        cs = m.slice(float(z))
        polys = cs.to_polygons()
        if polys:
            occ[:, :, k] = _points_in_polygons(xs, ys, polys)
    return occ, lo, (dx, dy, dz)


@dataclass
class FEAResult:
    part_name: str
    load_case: str
    n_elements: int
    n_nodes: int
    voxel_mm: Tuple[float, float, float]
    max_von_mises_mpa: float
    p99_von_mises_mpa: float
    max_principal_mpa: float
    max_z_layer_mpa: float
    max_disp_mm: float
    max_eq_strain: float
    applied_force_n: np.ndarray
    reaction_force_n: np.ndarray
    fos_inplane: float
    fos_z_layer: float
    fos_overall: float
    critical_xyz_mm: np.ndarray
    classification: str
    elem_centers: np.ndarray
    elem_vm: np.ndarray
    elem_sed: np.ndarray
    occ: np.ndarray
    origin: np.ndarray


def solve_fea(
    part_name: str,
    load_case: str,
    occ: np.ndarray,
    origin: np.ndarray,
    voxel_mm: Tuple[float, float, float],
    mat: FDMMaterial,
    print_z_axis: int,
    fixed_fn: Callable[[np.ndarray], np.ndarray],
    loads: List[Tuple[Callable[[np.ndarray], np.ndarray], np.ndarray]],
    gravity_vec: Optional[np.ndarray] = None,
    use_iterative_above: int = 9000,
) -> FEAResult:
    """Assemble and solve 3D H8 linear elastic FEA on boolean voxel grid `occ`.

    - fixed_fn(node_coords (N,3)) -> bool mask of fixed (Dirichlet u=0) nodes
    - loads: list of (node_mask_fn, total_force_vector_N) distributed evenly over matching nodes
    - gravity_vec: optional acceleration vector in mm/s^2 (e.g. [0, 0, -9810] * shock_factor)
    """
    nx, ny, nz = occ.shape
    dx, dy, dz = voxel_mm
    D = constitutive_matrix(mat, print_z_axis=print_z_axis)
    Ke, B_gps = hex8_stiffness_and_B(dx, dy, dz, D)

    # Active element indices
    ei, ej, ek = np.where(occ)
    n_el = len(ei)
    if n_el == 0:
        raise ValueError(f'{part_name}: empty voxel grid')

    # Keep only the largest 6-connected component so floating isolated voxels can't make K singular
    from scipy.ndimage import label
    labeled, n_comp = label(occ)
    if n_comp > 1:
        sizes = np.bincount(labeled.ravel())
        sizes[0] = 0
        occ = (labeled == np.argmax(sizes))
        ei, ej, ek = np.where(occ)
        n_el = len(ei)

    # Map structured grid node (i,j,k) -> compact active node index
    node_grid = np.full((nx + 1, ny + 1, nz + 1), -1, dtype=np.int32)
    offsets = np.array([
        [0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
        [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1],
    ], dtype=np.int32)
    for ox, oy, oz in offsets:
        node_grid[ei + ox, ej + oy, ek + oz] = 0
    ni, nj, nk = np.where(node_grid >= 0)
    n_nodes = len(ni)
    node_grid[ni, nj, nk] = np.arange(n_nodes, dtype=np.int32)
    node_coords = origin + np.column_stack([ni * dx, nj * dy, nk * dz])

    # Element connectivity (n_el, 8) and DOF table (n_el, 24)
    conn = np.empty((n_el, 8), dtype=np.int32)
    for a, (ox, oy, oz) in enumerate(offsets):
        conn[:, a] = node_grid[ei + ox, ej + oy, ek + oz]
    edof = np.empty((n_el, 24), dtype=np.int32)
    edof[:, 0::3] = 3 * conn
    edof[:, 1::3] = 3 * conn + 1
    edof[:, 2::3] = 3 * conn + 2

    # Vectorized sparse assembly
    n_dof = 3 * n_nodes
    I_idx = np.broadcast_to(edof[:, :, None], (n_el, 24, 24)).ravel()
    J_idx = np.broadcast_to(edof[:, None, :], (n_el, 24, 24)).ravel()
    V_val = np.tile(Ke.ravel(), n_el)
    K = sparse.coo_matrix((V_val, (I_idx, J_idx)), shape=(n_dof, n_dof)).tocsc()

    # Load vector (N)
    F = np.zeros(n_dof, dtype=np.float64)
    for mask_fn, force_vec in loads:
        m = mask_fn(node_coords)
        idx = np.where(m)[0]
        if len(idx) == 0:
            raise ValueError(f'{part_name} ({load_case}): load region matched 0 nodes')
        f_per = np.asarray(force_vec, dtype=np.float64) / len(idx)
        F[3 * idx] += f_per[0]
        F[3 * idx + 1] += f_per[1]
        F[3 * idx + 2] += f_per[2]

    # Optional gravity body load: F = m * g (kg * m/s^2 = N)
    if gravity_vec is not None:
        # Element mass in kg: vol(mm^3) * (density_g_cm3 * fill * 1e-6 kg/mm^3)
        el_mass_kg = (dx * dy * dz) * (mat.density_g_cm3 * mat.fill_factor * 1e-6)
        # gravity_vec in m/s^2
        f_el = el_mass_kg * np.asarray(gravity_vec, dtype=np.float64)
        f_node = f_el / 8.0
        for a in range(8):
            np.add.at(F, 3 * conn[:, a], f_node[0])
            np.add.at(F, 3 * conn[:, a] + 1, f_node[1])
            np.add.at(F, 3 * conn[:, a] + 2, f_node[2])

    # Boundary conditions (fixed nodes)
    fixed_nodes = np.where(fixed_fn(node_coords))[0]
    if len(fixed_nodes) == 0:
        raise ValueError(f'{part_name} ({load_case}): fixed support matched 0 nodes')
    fixed_dofs = np.concatenate([3 * fixed_nodes, 3 * fixed_nodes + 1, 3 * fixed_nodes + 2])
    free_mask = np.ones(n_dof, dtype=bool)
    free_mask[fixed_dofs] = False
    free_dofs = np.where(free_mask)[0]

    K_ff = K[free_dofs, :][:, free_dofs]
    F_f = F[free_dofs]

    u = np.zeros(n_dof, dtype=np.float64)
    if len(free_dofs) <= use_iterative_above:
        u[free_dofs] = spsolve(K_ff, F_f)
    else:
        # Jacobi-preconditioned Conjugate Gradient for larger 3D meshes
        diag = K_ff.diagonal()
        inv_diag = np.where(np.abs(diag) > 1e-12, 1.0 / diag, 1.0)
        M_pre = sparse.diags(inv_diag)
        sol, info = cg(K_ff, F_f, rtol=1e-6, maxiter=4000, M=M_pre)
        if info != 0:
            sol = spsolve(K_ff, F_f)
        u[free_dofs] = sol

    # Reactions: R = K u - F (nonzero at fixed DOFs; equilibrium: sum(R_fixed) + sum(F) == 0)
    R_full = K @ u - F
    R_fixed = np.zeros_like(R_full)
    R_fixed[fixed_dofs] = R_full[fixed_dofs]
    applied_force = np.array([F[0::3].sum(), F[1::3].sum(), F[2::3].sum()])
    reaction_force = np.array([R_fixed[0::3].sum(), R_fixed[1::3].sum(), R_fixed[2::3].sum()])

    # Element stress, principal stress, von Mises, interlayer tension, and strain energy density
    # Evaluated across all 8 Gauss points per element to capture outer-fiber bending stress accurately
    u_el = u[edof]                                   # (n_el, 24)
    vm = np.zeros(n_el, dtype=np.float64)
    max_princ = np.zeros(n_el, dtype=np.float64)
    sigma_z_print = np.zeros(n_el, dtype=np.float64)
    eq_strain = np.zeros(n_el, dtype=np.float64)
    sed = np.zeros(n_el, dtype=np.float64)
    for Bg in B_gps:
        strain = u_el @ Bg.T                         # (n_el, 6)
        stress = strain @ D.T                        # (n_el, 6)
        sx, sy, sz = stress[:, 0], stress[:, 1], stress[:, 2]
        txy, tyz, txz = stress[:, 3], stress[:, 4], stress[:, 5]
        vm_g = np.sqrt(0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2)
                       + 3.0 * (txy ** 2 + tyz ** 2 + txz ** 2))
        vm = np.maximum(vm, vm_g)
        S_tens = np.zeros((n_el, 3, 3), dtype=np.float64)
        S_tens[:, 0, 0] = sx;  S_tens[:, 1, 1] = sy;  S_tens[:, 2, 2] = sz
        S_tens[:, 0, 1] = S_tens[:, 1, 0] = txy
        S_tens[:, 1, 2] = S_tens[:, 2, 1] = tyz
        S_tens[:, 0, 2] = S_tens[:, 2, 0] = txz
        eigvals = np.linalg.eigvalsh(S_tens)
        max_princ = np.maximum(max_princ, np.maximum(0.0, eigvals[:, 2]))
        sigma_z_print = np.maximum(sigma_z_print, np.maximum(0.0, stress[:, print_z_axis]))
        ex, ey, ez = strain[:, 0], strain[:, 1], strain[:, 2]
        gxy, gyz, gxz = strain[:, 3], strain[:, 4], strain[:, 5]
        eq_g = np.sqrt((2.0 / 9.0) * ((ex - ey) ** 2 + (ey - ez) ** 2 + (ez - ex) ** 2)
                       + (1.0 / 3.0) * (gxy ** 2 + gyz ** 2 + gxz ** 2))
        eq_strain = np.maximum(eq_strain, eq_g)
        sed += 0.5 * np.einsum('ij,ij->i', strain, stress) / 8.0

    # Displacements
    u_nodes = u.reshape(n_nodes, 3)
    disp_mag = np.linalg.norm(u_nodes, axis=1)
    max_disp = float(disp_mag.max())

    elem_centers = origin + np.column_stack([(ei + 0.5) * dx, (ej + 0.5) * dy, (ek + 0.5) * dz])
    imax = int(np.argmax(vm))
    max_vm = float(vm[imax])
    p99_vm = float(np.percentile(vm, 99.0))
    max_p1 = float(max_princ.max())
    max_zp = float(sigma_z_print.max())

    fos_vm = mat.sigma_y_xy / max(max_vm, 1e-6)
    fos_p1 = mat.sigma_uts_xy / max(max_p1, 1e-6)
    fos_inplane = min(fos_vm, fos_p1)
    fos_z = mat.sigma_z_layer / max(max_zp, 1e-6)
    fos_all = min(fos_inplane, fos_z)

    if fos_all >= 2.5 and max_disp < 1.0:
        cls = 'Acceptable under stated assumptions'
    elif fos_all >= 1.5:
        cls = 'Marginal — reinforce or monitor'
    else:
        cls = 'Requires design modification'

    return FEAResult(
        part_name=part_name,
        load_case=load_case,
        n_elements=n_el,
        n_nodes=n_nodes,
        voxel_mm=voxel_mm,
        max_von_mises_mpa=max_vm,
        p99_von_mises_mpa=p99_vm,
        max_principal_mpa=max_p1,
        max_z_layer_mpa=max_zp,
        max_disp_mm=max_disp,
        max_eq_strain=float(eq_strain.max()),
        applied_force_n=applied_force,
        reaction_force_n=reaction_force,
        fos_inplane=fos_inplane,
        fos_z_layer=fos_z,
        fos_overall=fos_all,
        critical_xyz_mm=elem_centers[imax],
        classification=cls,
        elem_centers=elem_centers,
        elem_vm=vm,
        elem_sed=sed,
        occ=occ,
        origin=origin,
    )


def simp_density_map(res: FEAResult, vol_frac: float = 0.65, n_iter: int = 12,
                     non_design_fn: Optional[Callable[[np.ndarray], np.ndarray]] = None) -> np.ndarray:
    """Compute SIMP-style sensitivity / material-importance map in [0, 1] on the voxel grid
    from the FEA strain-energy density, preserving non-design regions."""
    from scipy.ndimage import gaussian_filter
    grid = np.zeros(res.occ.shape, dtype=np.float64)
    idx = np.where(res.occ)
    sed = np.maximum(res.elem_sed, 0.0)
    # Normalize strain energy density via log-scale so low/medium/high load paths separate cleanly
    if sed.max() > 0:
        norm = np.log1p(sed / (np.percentile(sed, 25) + 1e-12))
        norm /= norm.max() + 1e-12
    else:
        norm = np.ones_like(sed)
    grid[idx] = norm
    # Spatial sensitivity filter (eliminates checkerboard artifacts)
    filt = gaussian_filter(grid, sigma=1.0)
    rho = np.zeros_like(grid)
    vals = filt[idx]
    # Threshold via bisection to hit target volume fraction while keeping non-design solid
    nd = np.zeros(len(vals), dtype=bool)
    if non_design_fn is not None:
        nd = non_design_fn(res.elem_centers)
    design = ~nd
    if np.any(design):
        target_keep = max(0.05, min(0.99, (vol_frac * len(vals) - nd.sum()) / design.sum()))
        thresh = np.quantile(vals[design], 1.0 - target_keep)
        keep = nd | (vals >= thresh)
    else:
        keep = np.ones(len(vals), dtype=bool)
    rho[idx] = np.where(keep, 1.0, 0.05)
    return rho


if __name__ == '__main__':
    # Self-test: Cantilever beam (60 x 10 x 6 mm), F = 10 N at tip, isotropic E = 2600 MPa
    # Analytical Euler-Bernoulli:
    #   I = b*h^3 / 12 = 10 * 6^3 / 12 = 180 mm^4
    #   delta_tip = F * L^3 / (3 * E * I) = 10 * 60^3 / (3 * 2600 * 180) = 1.538 mm
    #   sigma_max = M * c / I = (10 * 60) * 3 / 180 = 10.0 MPa
    mat_iso = FDMMaterial(E_xy=2600.0, E_z=2600.0, nu_xy=0.3, nu_xz=0.3, G_xz=1000.0)
    occ = np.ones((30, 5, 6), dtype=bool)
    res = solve_fea(
        'benchmark_cantilever', '10 N tip bending',
        occ, np.zeros(3), (2.0, 2.0, 1.0), mat_iso, print_z_axis=2,
        fixed_fn=lambda c: c[:, 0] < 0.01,
        loads=[(lambda c: c[:, 0] > 59.99, np.array([0.0, 0.0, -10.0]))],
    )
    print(f'Cantilever benchmark (analytical: disp=1.538 mm, sigma=10.0 MPa):')
    print(f'  FEA disp = {res.max_disp_mm:.3f} mm, max_vM = {res.max_von_mises_mpa:.2f} MPa, '
          f'eq check sum(F+R) = {np.linalg.norm(res.applied_force_n + res.reaction_force_n):.2e} N')
