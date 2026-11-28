"""Verify a path-adapted invariant and a hysteresis-area error bound.

These checks concern the reduced yaw constraint, not the full vehicle.
Run: python verify_path_invariant.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

from verify_invariant_geometry import Model, domain_certificate


HERE = Path(__file__).resolve().parent


class ReferenceGraph:
    """P(rho), Q(rho) for the reference theta = slope * rho."""

    def __init__(self, model, slope, rho_max):
        self.model, self.slope, self.rho_max = model, slope, rho_max

        def rhs(rho, state):
            _, _, alpha, beta = model.chart(rho, self.theta(rho))
            p, _ = state
            return [-alpha * p, p * beta]

        options = dict(rtol=2e-11, atol=2e-13, dense_output=True,
                       max_step=rho_max / 60)
        self.positive = solve_ivp(rhs, (0, rho_max), [1., 0.], **options)
        self.negative = solve_ivp(rhs, (0, -rho_max), [1., 0.], **options)
        assert self.positive.success and self.negative.success

    def theta(self, rho):
        return self.slope * rho

    def pq(self, rho):
        solution = self.positive if rho >= 0 else self.negative
        return solution.sol(rho)

    def label(self, rho, theta, u):
        p, q = self.pq(rho)
        return p * self.model.label(rho, theta, u) - q


def analytic_constants(model, ref, r_max, theta_max, initial_label):
    """Conservative closed inequalities; no grid maximization is used."""
    cert = domain_certificate(model, r_max, theta_max)
    rho_max = cert["rho_max"]
    amin = cert["A_min"]
    kmax = cert["curvature_numerator_max"] / (
        amin**2 * np.cos(theta_max)**2)
    mu_max = (1 + rho_max**2) * np.exp(
        cert["H_abs_max"] * theta_max / amin)
    nu_max = mu_max * theta_max / amin
    beta_theta_max = (kmax * nu_max
                      + abs(model.q) * mu_max * np.tan(theta_max) / amin**2)
    # alpha(rho, 0) = beta(rho, 0) = 0.  For the linear graph,
    # integral_0^|rho| |g(s)| ds <= |slope| rho_max^2 / 2.
    graph_integral = abs(ref.slope) * rho_max**2 / 2
    pmax = np.exp(kmax * graph_integral)
    qmax = pmax * beta_theta_max * graph_integral
    source = kmax * (abs(initial_label) + qmax) + pmax * beta_theta_max
    return dict(alpha_theta_max=kmax, beta_theta_max=beta_theta_max,
                P_max=pmax, P_min=1/pmax, Q_abs_max=qmax,
                source_constant=source, graph_integral=graph_integral,
                mu_max=mu_max, nu_abs_max=nu_max, certificate=cert)


def graph_case(model, ref, eps_deg, cycles, initial_label=0.):
    """Ellipse around the graph; mismatch area per cycle is pi*a*eps."""
    amplitude = ref.rho_max
    eps = np.deg2rad(eps_deg)
    end = 2 * np.pi * cycles

    def base(t):
        rho = amplitude * np.cos(t)
        drho = -amplitude * np.sin(t)
        theta = ref.slope * rho + eps * np.sin(t)
        dtheta = ref.slope * drho + eps * np.cos(t)
        return rho, drho, theta, dtheta

    rho0, _, th0, _ = base(0)
    p0, q0 = ref.pq(rho0)
    mu0, nu0, _, _ = model.chart(rho0, th0)
    u0 = ((initial_label + q0) / p0 - nu0) / mu0

    def rhs(t, state):
        rho, drho, th, dth = base(t)
        aa, bb = model.ah(rho, th)
        return [((bb * dth - 2*rho*drho) * state[0] - dth) / aa]

    sol = solve_ivp(rhs, (0, end), [u0], rtol=2e-11, atol=2e-13,
                    dense_output=True, max_step=2*np.pi/150)
    assert sol.success
    times = np.linspace(0, end, min(2001, 201*cycles))
    labels = np.array([ref.label(base(t)[0], base(t)[2], sol.sol(t)[0])
                       for t in times])
    area = np.pi * amplitude * abs(eps) * cycles
    constants = analytic_constants(model, ref, amplitude*model.length,
                                   np.deg2rad(10), initial_label)
    k, d = constants["alpha_theta_max"], constants["source_constant"]
    bound = d / k * np.expm1(k * area)
    maximum = float(np.max(np.abs(labels-initial_label)))
    # Small slack accounts only for floating point ODE / quadrature error.
    assert maximum <= bound + 2e-9
    if eps == 0:
        assert maximum < 2e-9
    return dict(mismatch_deg=eps_deg, cycles=cycles,
                initial_label=initial_label, total_rod_travel_m=4*amplitude*model.length*cycles,
                mismatch_area=area, maximum_label_error=maximum,
                final_label_error=float(labels[-1]-initial_label),
                rigorous_formula_evaluated_numerically=bound,
                constants=constants)


def check_differential_identity(model, ref):
    """Independent directional derivative check with unrelated velocities."""
    rng = np.random.default_rng(271127)
    errors = []
    theta_errors = []
    for _ in range(20):
        rho = rng.uniform(-ref.rho_max, ref.rho_max)
        theta = rng.uniform(-.17, .17)
        u = rng.uniform(-.3, .3)
        drho, dtheta = rng.normal(size=2)
        aa, bb = model.ah(rho, theta)
        du = ((bb*dtheta-2*rho*drho)*u-dtheta)/aa
        p, q = ref.pq(rho)
        mu, nu, alpha, beta = model.chart(rho, theta)
        _, _, abar, bbar = model.chart(rho, ref.theta(rho))
        label = mu*u+nu
        prediction = p*drho*((alpha-abar)*label+(beta-bbar))
        step = 1e-6
        plus = ref.label(rho+step*drho, theta+step*dtheta, u+step*du)
        minus = ref.label(rho-step*drho, theta-step*dtheta, u-step*du)
        errors.append(abs((plus-minus)/(2*step)-prediction))
        left = model.chart(rho, theta-step)
        right = model.chart(rho, theta+step)
        kappa = model.curvature_numerator(rho, theta)/(aa**2*np.cos(theta)**2)
        beta_theta = kappa*nu+model.q*mu*np.tan(theta)/aa**2
        theta_errors.extend([abs((right[2]-left[2])/(2*step)+kappa),
                             abs((right[3]-left[3])/(2*step)-beta_theta)])
    assert max(errors) < 2e-7
    assert max(theta_errors) < 2e-7
    return dict(directional_difference_max_error=max(errors),
                coefficient_theta_difference_max_error=max(theta_errors))


def check_direct_graph_formula(model, ref):
    """Compare with an independent integrating factor in the original row."""
    def rhs(rho, state):
        aa, bb = model.ah(rho, ref.theta(rho))
        factor, _ = state
        return [factor*(2*rho-bb*ref.slope)/aa, factor*ref.slope/aa]

    maximum = 0.
    for sign in [-1, 1]:
        solution = solve_ivp(rhs, (0, sign*ref.rho_max), [1., 0.],
                             rtol=1e-11, atol=1e-13, dense_output=True,
                             max_step=ref.rho_max/60)
        for rho in np.linspace(0, sign*ref.rho_max, 41):
            factor, offset = solution.sol(rho)
            p, q = ref.pq(rho)
            mu, nu, _, _ = model.chart(rho, ref.theta(rho))
            maximum = max(maximum, abs(factor-p*mu), abs(offset-(p*nu-q)))
    assert maximum < 2e-9
    return maximum


def plot_cases(model, ref, cases):
    import matplotlib.pyplot as plt

    fig, axs = plt.subplots(1, 2, figsize=(10.4, 3.7), constrained_layout=True)
    tt = np.linspace(0, 2*np.pi, 800)
    rr = ref.rho_max*np.cos(tt)
    for eps, label in [(0, "Exact retracing"), (.5, "0.5 deg mismatch")]:
        th = ref.slope*rr+np.deg2rad(eps)*np.sin(tt)
        axs[0].plot(rr*model.length*100, np.rad2deg(th), lw=2, label=label)
    axs[0].set(xlabel="Rod position r (cm)", ylabel="Tilt theta (deg)")
    axs[0].legend(fontsize=9)
    axs[0].grid(alpha=.2)

    for eps in [.1, .5, 1.]:
        group = [case for case in cases if case["mismatch_deg"] == eps]
        area = [case["mismatch_area"] for case in group]
        measured = [case["maximum_label_error"] for case in group]
        bounds = [case["rigorous_formula_evaluated_numerically"] for case in group]
        line, = axs[1].plot(area, bounds, "--o", label=f"Bound, {eps:g} deg")
        axs[1].plot(area, measured, "s-", color=line.get_color(), alpha=.8)
    axs[1].plot([], [], "s-", color="black", label="Computed maximum")
    axs[1].set(xlabel="Cumulative mismatch area", ylabel="Path-adapted label error",
               yscale="log")
    axs[1].legend(fontsize=8)
    axs[1].grid(alpha=.2)
    fig.savefig(HERE/"path_invariant.png", dpi=180)
    plt.close(fig)


def main():
    model = Model.from_project()
    rho_max = .08 / model.length
    ref = ReferenceGraph(model, np.deg2rad(7)/rho_max, rho_max)
    checks = check_differential_identity(model, ref)
    checks["direct_graph_formula_max_error"] = check_direct_graph_formula(model, ref)
    cases = [graph_case(model, ref, 0., n, initial)
             for n in [1, 10, 50] for initial in [0., .2]]
    cases += [graph_case(model, ref, eps, n)
              for eps in [.1, .5, 1.] for n in [1, 5, 20]]
    results = dict(model=dict(c=model.c, chat=model.chat, q=model.q, h=model.h),
                   reference=dict(r_amplitude_m=.08, theta_amplitude_deg=7,
                                  dimensionless_slope=ref.slope),
                   checks=checks, cases=cases,
                   limitations=["Reduced constraint only; not a full plant feasibility test.",
                                "Floating point ODE and quadrature, not interval arithmetic.",
                                "Graph and mismatch tube are extra assumptions, not implied by a known r(t)."])
    (HERE/"path_invariant_results.json").write_text(json.dumps(results, indent=2))
    plot_cases(model, ref, cases)
    print(json.dumps(dict(checks=checks,
        cases=[{k: v for k, v in row.items() if k != "constants"} for row in cases]), indent=2))


if __name__ == "__main__":
    main()
