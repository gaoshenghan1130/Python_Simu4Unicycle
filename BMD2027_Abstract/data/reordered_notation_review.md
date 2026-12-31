# Review of the reordered manuscript notation

Checked the current abstract.tex against the saved full-model linearization and independently eliminated the equilibrium force symbolically. This review does not modify the manuscript or simulations.

## Correct changes

The new state order is `[sigma_theta, sigma_r, sigma_psi, theta, r]`. Relative to the simulation's internal order `[sigma_theta, sigma_r, r, theta, sigma_psi]`, the permutation is `[1,2,5,4,3]` in MATLAB indices.

The new A and B matrices and definitions of a, b, c, d, Delta and kappa are consistent with this permutation. In particular, a and kappa no longer include omega, so A(1,3)=a*omega and A(3,1)=-kappa*omega are correct. Writing the second input coefficient as 1/m_r is also correct. The numerical matrix mismatch using the full saved parameters is 7.11e-15; displayed table inertias are rounded, so recomputing from that table alone gives small rounding differences.

The current-state feedforward, conserved quantity sigma_psi+kappa*omega*theta, and the proposed intersection/tangent formulas are consistent PROVIDED alpha is the actual coefficient multiplying sigma_psi in r_e.

## Main mathematical error: missing omega

The printed equations imply

    0 = (a + m_r*R*d)*omega*sigma_psi,e
        + (b + m_r*g*d)*theta_e + c*r_e.

The manuscript currently writes `r_e=alpha*sigma_psi,e+beta*theta_e`, but defines alpha without omega. Two consistent conventions are possible:

1. Preserve the currently printed equilibrium/intersection/tangent formulas:

       alpha = -(a + m_r*R*d)*omega/c,
       beta  = -(b + m_r*g*d)/c.

   This is the smallest correction. Alpha is speed-dependent.

2. Preserve the currently printed speed-independent alpha definition:

       alpha0 = -(a + m_r*R*d)/c,
       r_e = alpha0*omega*sigma_psi,e + beta*theta_e,
       r_e = (beta-alpha0*kappa*omega^2)*theta_e + alpha0*omega*C0,
       v_cap = [0,0,-kappa*omega,1,beta-alpha0*kappa*omega^2]^T.

At the current nominal speed, convention 1 gives alpha=0.1242393674 and beta=0.8592739130. The printed alpha is 0.0261938000. For initial lean 4deg and zero initial yaw pseudo-velocity, C0=0.2767899304: the upright target is r_e=0.03438820585m, whereas the printed alpha gives r_e=0.00725018007m. The latter does not satisfy the model equilibrium equations. The existing saved simulation uses the correct target; this is a manuscript inconsistency, not a newly discovered simulation error.

With corrected alpha, the proposed tangent satisfies A_ff*v_cap=0 to 2.13e-15 and w^T*v_cap=0. With the printed alpha, A_ff*v_cap has a nonzero residual.

## Transpose typo

The definition of w contains `^]top`; replace it with `^\top`:

    w = [0,0,1,kappa*omega,0]^\top.

## Gain reindexing and figure labels

The new feedback law uses ell3 for sigma_psi and ell5 for r. Relative to the existing numerical controller, ell3 and ell5 must be swapped when listing gains in the manuscript's new order. The physical force is then unchanged:

    new [ell1,ell2,ell3,ell4,ell5] =
    [-87.56270469549301, 153.8329346662456, -200.7911471472721,
     -1424.0820336913762, 1485.1426434814944].

This permutation was checked on random states including the affine reference offset: maximum force difference 5.69e-14. The simulation can retain its existing internal coordinate order as long as labels/mappings are explicit.

The current manuscript figure asset/exporter still labels the yaw axis sigma_3; update it to sigma_psi when synchronizing the new notation.

## Inactive old target expression

The commented-out x_e expression is left over from an earlier state order. If restored to the manuscript, the upright target in the new order is

    x_e = [0,0,C0,0,alpha*C0]^T,
    F_e = m_r*R*omega*C0.

The coefficient beta now multiplies theta and must not be used for the upright mass target.

## Reproduction

Run `python3 BMD2027_Abstract/matlab/check_reordered_notation.py`. Numerical details are saved in data/reordered_notation_check.json. No gain retuning or nonlinear simulation is required to verify a pure coordinate permutation.
