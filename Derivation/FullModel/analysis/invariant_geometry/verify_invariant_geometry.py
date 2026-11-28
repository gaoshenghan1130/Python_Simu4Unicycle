"""Reproducible investigation of invariant geometry for the reduced yaw row.

This deliberately tests the scalar constrained equation, not the full plant.
Run from any directory: python verify_invariant_geometry.py
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import json
import math
import os
import re
import tempfile

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir())/"invariant-geometry-mpl"))
os.environ.setdefault("XDG_CACHE_HOME", str(Path(tempfile.gettempdir())/"invariant-geometry-cache"))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import quad_vec, solve_ivp
from scipy.optimize import brentq, minimize_scalar


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]


@dataclass(frozen=True)
class Model:
    c: float
    chat: float
    mass: float
    radius: float

    @classmethod
    def from_project(cls):
        text = (ROOT / "MATLAB/Full/config/model_parameters.m").read_text()
        p = {name: float(value) for name, value in re.findall(
            r"p\.(\w+)\s*=\s*([-+\d.eE]+)\s*;", text)}
        c = p["JPz"] + p["JR"] + p["JW2"]
        chat = c - p["JW1"] - (p["JPy"] + p["JPz"] - p["JPx"])
        return cls(c, chat, p["mr"], p["R"])

    @property
    def length(self):
        return math.sqrt(self.c / self.mass)

    @property
    def q(self):
        return self.radius / self.length

    @property
    def h(self):
        return self.chat / self.c

    def ah(self, rho, theta):
        a = 1 + rho * rho - self.q * rho * np.tan(theta)
        hh = (self.q * rho * (1 + 1 / np.cos(theta)**2)
              + (self.h + rho * rho) * np.tan(theta))
        return a, hh

    def w_and_derivative(self, rho, theta):
        a0 = 1 + rho * rho
        b = self.q * rho
        den = a0 * a0 + b * b
        delta = self.h - 1
        a0r = 2 * rho
        br = self.q
        denr = 2 * a0 * a0r + 2 * b * br
        lam = 1 + a0 * delta / den
        kap = b * delta / den
        lamr = delta * (a0r * den - a0 * denr) / den**2
        kapr = delta * (br * den - b * denr) / den**2
        ac = a0 * np.cos(theta) - b * np.sin(theta)
        acr = a0r * np.cos(theta) - br * np.sin(theta)
        log_ratio = np.log(ac / a0)
        w = np.exp(lam * log_ratio + kap * theta)
        logr = (lamr * log_ratio + lam * (acr / ac - a0r / a0)
                + kapr * theta)
        return np.array([w, w * logr])

    def chart(self, rho, theta):
        a, _ = self.ah(rho, theta)
        w, wr = self.w_and_derivative(rho, theta)
        nu, nur = quad_vec(lambda z: self.w_and_derivative(rho, z),
                          0, theta, epsabs=2e-12, epsrel=2e-12)[0]
        mu = a * w
        alpha = -self.q * np.tan(theta) / a + wr / w
        beta = nur - alpha * nu
        return mu, nu, alpha, beta

    def f(self, rho, theta, label):
        _, _, alpha, beta = self.chart(rho, theta)
        return alpha * label + beta

    def label(self, rho, theta, u):
        mu, nu, _, _ = self.chart(rho, theta)
        return mu * u + nu

    def curvature_numerator(self, rho, theta):
        return (2 * self.q - (self.h - 1)
                * (2 * rho * np.sin(theta) * np.cos(theta)
                   - self.q * np.sin(theta)**2))

    def critical_label(self, rho, theta):
        mu, nu, _, _ = self.chart(rho, theta)
        cc = self.curvature_numerator(rho, theta)
        return nu + mu * self.q * np.sin(theta) * np.cos(theta) / cc

    def extrema(self, rho, label, theta_max):
        """Exact extremum characterization, given the certificate below."""
        lo, hi = -theta_max, theta_max
        values = [self.f(rho, lo, label), self.f(rho, hi, label)]
        tl = self.critical_label(rho, lo)
        th = self.critical_label(rho, hi)
        if tl < label < th:
            root = brentq(lambda z: self.critical_label(rho, z) - label,
                          lo, hi, xtol=2e-12)
            values.append(self.f(rho, root, label))
        return min(values), max(values[:2])


def domain_certificate(model, r_max=.1, theta_max=np.deg2rad(10)):
    """Analytic inequalities, not a grid test, for T_theta / mu > 0."""
    p = r_max / model.length
    t = theta_max
    q, h, delta = model.q, model.h, abs(model.h - 1)
    amin = 1 - q * p * np.tan(t)
    amax = 1 + p*p + q*p*np.tan(t)
    hmax = q*p*(1 + 1/np.cos(t)**2) + (abs(h)+p*p)*np.tan(t)
    ccmin = 2*q - delta*(2*p*np.sin(t)+q*np.sin(t)**2)
    ccmax = 2*q + delta*(2*p*np.sin(t)+q*np.sin(t)**2)
    cctmax = delta*(2*p+2*q*np.sin(t))
    smax = q*np.sin(t)/ccmin
    stmin = q*np.cos(2*t)/ccmax - q*np.sin(t)*cctmax/ccmin**2
    lower = 1/amax - hmax*smax/amin + stmin
    assert amin > 0 and ccmin > 0 and t < np.pi/4 and lower > 0
    return dict(r_max_m=r_max, theta_max_deg=float(np.rad2deg(t)),
                rho_max=p, A_min=amin, A_max=amax, H_abs_max=hmax,
                curvature_numerator_min=ccmin,
                curvature_numerator_max=ccmax,
                curvature_theta_abs_max=cctmax,
                T_theta_over_mu_lower=lower)


def coarse_constants(model, theta_max):
    """Analytic bounds valid for every real rho if eta < 1."""
    t, q, delta = theta_max, abs(model.q), abs(model.h-1)
    eta = q*np.tan(t)/2
    assert eta < 1
    kk = (q*(2+delta*np.sin(t)**2)+delta*np.sin(t)) / (
        np.cos(t)**2*(1-eta)**2)
    jj = (q/2+(1+delta)*np.tan(t))/(1-eta)
    ll = kk*t
    bb = np.exp(jj*t)*(kk*t*t/2 + q/(1-eta)*(-np.log(np.cos(t))))
    return ll, bb


def geometric_constants(model, rho, theta_max):
    """Analytic lower bound for mu and upper bound for plane bending R."""
    aa = 1+rho*rho-abs(model.q*rho)*np.tan(theta_max)
    assert aa > 0
    jj = (abs(model.q*rho)+(abs(model.h)+rho*rho)*np.tan(theta_max))/aa
    ww = np.exp(jj*theta_max)
    mu_lower = aa/ww
    bending = ww*(rho*rho*theta_max
                  + abs(model.q*rho)*(theta_max**2/2+theta_max*np.tan(theta_max))
                  + (abs(model.h)+rho*rho)/np.cos(theta_max)**2*theta_max**3/3)
    return mu_lower, bending


def solve_envelope(model, rho_path, rho_rate, theta_max, initial_label, end):
    def rhs(time, labels):
        rho, rate = rho_path(time), rho_rate(time)
        low_min, low_max = model.extrema(rho, labels[0], theta_max)
        high_min, high_max = model.extrema(rho, labels[1], theta_max)
        return [rate*(low_min if rate >= 0 else low_max),
                rate*(high_max if rate >= 0 else high_min), abs(rate)]
    return solve_ivp(rhs, (0, end), [initial_label, initial_label, 0],
                     rtol=2e-9, atol=2e-11, dense_output=True,
                     max_step=end/70)


def solve_path(model, rho_path, rho_rate, theta_path, theta_rate,
               initial_label, end):
    mu, nu, _, _ = model.chart(rho_path(0), theta_path(0))
    u0 = (initial_label-nu)/mu
    def rhs(time, state):
        rho, rate = rho_path(time), rho_rate(time)
        th, thd = theta_path(time), theta_rate(time)
        aa, hh = model.ah(rho, th)
        return [((hh*thd-2*rho*rate)*state[0]-thd)/aa]
    sol = solve_ivp(rhs, (0, end), [u0], rtol=2e-10, atol=2e-12,
                    dense_output=True, max_step=end/500)
    return sol


def plane_range(model, rho, labels, theta_max, plane_label=0):
    """Numerically evaluate the exact one-dimensional range formula."""
    grid = np.linspace(-theta_max, theta_max, 101)
    def val(th, label):
        mu, nu, _, _ = model.chart(rho, th)
        return ((label-nu)/mu+th-plane_label)/np.sqrt(2)
    vals = []
    for label, sign in [(labels[0], 1), (labels[1], -1)]:
        vs = np.array([val(t, label) for t in grid])
        candidates = [vs[0], vs[-1]]
        signed = sign*vs
        for j in range(1, len(grid)-1):
            if signed[j] <= signed[j-1] and signed[j] <= signed[j+1]:
                opt = minimize_scalar(lambda z: sign*val(z, label),
                                      bounds=(grid[j-1], grid[j+1]),
                                      method="bounded", options={"xatol":1e-12})
                candidates.append(val(opt.x, label))
        vals.append(min(candidates) if sign == 1 else max(candidates))
    return vals


def loop_counterexample(model):
    rho0, dr, dt = .1, .005, .002
    u0, u = .2, .2
    for ra, rb, ta, tb in [(rho0,rho0+dr,0,0),
                           (rho0+dr,rho0+dr,0,dt),
                           (rho0+dr,rho0,dt,dt),
                           (rho0,rho0,dt,0)]:
        def rhs(v, state):
            rho, th = ra+(rb-ra)*v, ta+(tb-ta)*v
            aa, hh = model.ah(rho, th)
            return [((hh*(tb-ta)-2*rho*(rb-ra))*state[0]-(tb-ta))/aa]
        u = solve_ivp(rhs,(0,1),[u],rtol=1e-12,atol=1e-14).y[0,-1]
    prediction = 2*model.q*u0/(1+rho0*rho0)**2*dr*dt
    return dict(rho_start=rho0, rho_end=rho0, theta_start=0, theta_end=0,
                u_start=u0, u_end=u, net_change=u-u0,
                leading_area_prediction=prediction)


def main():
    model = Model.from_project()
    cert = domain_certificate(model)
    assert cert["T_theta_over_mu_lower"] > 1.0
    rows = []
    for degrees in [5, 10]:
        theta_max = np.deg2rad(degrees)
        ll, bb = coarse_constants(model, theta_max)
        for travel in [.02, .10]:
            rho_end = travel/model.length
            env = solve_envelope(model, lambda t:rho_end*t,
                                 lambda t:rho_end, theta_max, 0, 1)
            low, high, total = env.y[:,-1]
            coarse = bb/ll*np.expm1(ll*total)
            drange = plane_range(model, rho_end, [low,high], theta_max)
            # Distance to the nonlinear frozen-r reference curve is at most
            # vertical separation in the dimensionless (u,rho,theta) metric.
            mu_lower,bending = geometric_constants(model,rho_end,theta_max)
            vertical = max(abs(low),abs(high))/mu_lower
            analytic_plane = (max(abs(low),abs(high))+bending)/(np.sqrt(2)*mu_lower)
            rows.append(dict(theta_deg=degrees,rod_travel_m=travel,
                             label_lower=low,label_upper=high,
                             coarse_label_bound=coarse,
                             upper_reduction_factor=coarse/high,
                             plane_signed_lower=drange[0],
                             plane_signed_upper=drange[1],
                             mu_analytic_lower_bound=mu_lower,
                             nonlinear_surface_distance_upper=vertical,
                             plane_distance_analytic_upper=analytic_plane,
                             plane_bending_analytic_bound=bending))

    # Independent prescribed angle paths, including oscillatory rod motion.
    validation = []
    plot_data = None
    end = 1.
    for case in ["monotone", "rod_cycle"]:
        theta_max = np.deg2rad(10)
        scale = .02/model.length
        if case == "monotone":
            rp=lambda t:scale*t
            rd=lambda t:scale
        else:
            rp=lambda t:scale*np.sin(2*np.pi*t)
            rd=lambda t:scale*2*np.pi*np.cos(2*np.pi*t)
        env=solve_envelope(model,rp,rd,theta_max,0,end)
        ts=np.linspace(0,end,301)
        lower,upper,total=env.sol(ts)
        for freq in [2.,15.,50.]:
            tp=lambda t,freq=freq:theta_max*np.sin(freq*t+.3)
            td=lambda t,freq=freq:theta_max*freq*np.cos(freq*t+.3)
            sol=solve_path(model,rp,rd,tp,td,0,end)
            us=sol.sol(ts)[0]
            labels=np.array([model.label(rp(t),tp(t),u)
                             for t,u in zip(ts,us)])
            violation=max(float(np.max(lower-labels)),
                          float(np.max(labels-upper)),0.)
            assert violation < 1e-8
            validation.append(dict(case=case,theta_frequency=freq,
                                   maximum_envelope_violation=violation,
                                   final_label=float(labels[-1])))
            if case=="monotone" and freq==15:
                plot_data=(ts,lower,upper,total,labels,
                           np.array([rp(t) for t in ts]),
                           np.array([tp(t) for t in ts]),us)

    # Check extremum characterization against an independent dense scan.
    rng=np.random.default_rng(241127)
    max_gap=0.
    for _ in range(25):
        rho=rng.uniform(-cert["rho_max"],cert["rho_max"])
        label=rng.uniform(-.3,.3)
        theta_max=np.deg2rad(10)
        low,high=model.extrema(rho,label,theta_max)
        vals=[model.f(rho,th,label)
              for th in np.linspace(-theta_max,theta_max,121)]
        gap=max(low-min(vals),max(vals)-high,0.)
        max_gap=max(max_gap,gap)
        assert gap < 2e-10

    loop=loop_counterexample(model)
    assert abs(loop["net_change"]) > 1e-7
    # Rod moves while theta=u=0; subsequently rod is held and theta changes.
    # J remains exactly zero on both legs, but the fixed linear plane is left.
    rho_bias=.1/model.length
    theta_bias=-np.deg2rad(10)
    mu_bias,nu_bias,_,_=model.chart(rho_bias,theta_bias)
    u_bias=-nu_bias/mu_bias
    bias_example=dict(r_final_m=.1,theta_final_deg=-10.,
                      label_initial=0.,label_final=model.label(rho_bias,theta_bias,u_bias),
                      u_final=u_bias,
                      distance_to_linear_plane=abs(u_bias+theta_bias)/np.sqrt(2),
                      distance_to_corrected_surface=0.)
    summary=dict(parameters=dict(c=model.c,chat=model.chat,m=model.mass,
                                 R=model.radius,length_scale=model.length,
                                 q=model.q,h=model.h),
                 domain_certificate=cert,bound_comparison=rows,
                 validation=validation,
                 extremum_scan_max_violation=max_gap,
                 loop_counterexample=loop,
                 zero_drift_plane_bias=bias_example,
                 numerical_status="Theorems are analytic; numerical ODE and quadrature evaluations are not interval certified.")
    HERE.mkdir(parents=True,exist_ok=True)
    (HERE/"results.json").write_text(json.dumps(summary,indent=2))

    ts,lower,upper,total,labels,rhos,thetas,us=plot_data
    ll,bb=coarse_constants(model,np.deg2rad(10))
    coarse=bb/ll*np.expm1(ll*total)
    plt.rcParams.update({"font.size":12,"axes.titlesize":13,"axes.labelsize":12,
                         "xtick.labelsize":11,"ytick.labelsize":11})
    fig,axs=plt.subplots(1,2,figsize=(10.4,3.8),layout="constrained")
    ax=axs[0]
    ax.fill_between(ts,-coarse,coarse,color="#dadfe7",label="Constant bound")
    ax.fill_between(ts,lower,upper,color="#91c7df",label="Extremal bound")
    ax.plot(ts,labels,color="#123c56",lw=1.8,label="Admissible path")
    ax.set(xlabel="Normalized time",ylabel="Label J",title="Scalar comparison bounds")
    ax.legend(fontsize=11,loc="upper left")
    ax=axs[1]
    thgrid=np.linspace(-np.deg2rad(10),np.deg2rad(10),150)
    finalrho=rhos[-1]
    curves=[]
    for lab in [lower[-1],upper[-1]]:
        curves.append([(lab-model.chart(finalrho,th)[1])/
                       model.chart(finalrho,th)[0] for th in thgrid])
    ax.fill_between(np.rad2deg(thgrid),(np.array(curves[0])+thgrid)/np.sqrt(2),
                    (np.array(curves[1])+thgrid)/np.sqrt(2),
                    color="#91c7df",alpha=.7,label="Final-r range")
    frozen=[-model.chart(finalrho,th)[1]/model.chart(finalrho,th)[0] for th in thgrid]
    ax.plot(np.rad2deg(thgrid),(np.array(frozen)+thgrid)/np.sqrt(2),
            color="#123c56",lw=1.4,label="J = 0 reference")
    ax.axhline(0,ls="--",color="#a65a32",label="Linear plane")
    ax.scatter([np.rad2deg(thetas[-1])],[(us[-1]+thetas[-1])/np.sqrt(2)],
               s=30,c="#123c56",zorder=3)
    ax.set(xlabel="Lean angle (degrees)",ylabel="Signed normal distance d",
           title="Plane distance: bending + drift")
    ax.legend(fontsize=11)
    for ax in axs:
        ax.grid(alpha=.2)
    fig.savefig(HERE/"comparison.png",dpi=190)
    plt.close(fig)
    print(json.dumps(dict(domain_certificate=cert,bound_comparison=rows,
                          loop_counterexample=loop,
                          zero_drift_plane_bias=bias_example,
                          max_validation_violation=max(v["maximum_envelope_violation"]
                                                       for v in validation)),indent=2))


if __name__ == "__main__":
    main()
