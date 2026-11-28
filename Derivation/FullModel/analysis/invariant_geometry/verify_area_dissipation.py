"""Dissipation of hysteresis area near the active rolling-balance family.

Reads the exact scalar formulas from the MATLAB full model rather than
maintaining a second handwritten model.  MATLAB itself is unavailable in
this environment (processor / Qt incompatibility).  This is a Python
verification of the equations and active preset, not a MATLAB replay.
"""

from __future__ import annotations

import json
from pathlib import Path
import re

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import solve_continuous_lyapunov
from scipy.optimize import brentq, root

from verify_invariant_geometry import Model


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]


def read_assignments(path, name, count):
    source = path.read_text().replace("...\n", " ")
    source = re.sub(r"%[^\n]*", "", source)
    source = source[source.index(f"{name}=zeros"):]
    result = []
    for indices, expression in re.findall(
            rf"{name}\(([^)]+)\)\s*=\s*([^;]+);", source):
        index = tuple(int(v)-1 for v in indices.split(","))
        expression = expression.replace("^", "**")
        expression = re.sub(r"\b(sin|cos|tan)\(", r"np.\1(", expression)
        expression = re.sub(r"M\((\d+),(\d+)\)",
                            lambda m: f"M[{int(m[1])-1},{int(m[2])-1}]",
                            expression)
        result.append((index, compile(expression.strip(), str(path), "eval")))
    assert len(result) == count, (path, len(result))
    return result


class FullModel:
    def __init__(self):
        parameter_text = (ROOT/"MATLAB/Full/config/model_parameters.m").read_text()
        self.p = {name: float(value) for name, value in re.findall(
            r"p\.(\w+)\s*=\s*([-+\d.eE]+)\s*;", parameter_text)}
        preset = (ROOT/"MATLAB/Full/config/simulation_preset.m").read_text()
        self.p["BR"] = float(re.search(r"experiment.parameters.BR=([\d.]+);", preset)[1])
        self.speed = float(re.search(r"experiment.design.forward_speed=([\d.]+);", preset)[1])
        self.V = self.speed/self.p["R"]
        self.lateral_poles = np.fromstring(re.search(
            r"experiment.design.rolling_poles=\[([^]]+)\]", preset)[1], sep=" ")
        self.longitudinal_poles = np.fromstring(re.search(
            r"experiment.design.longitudinal=\[([^]]+)\]", preset)[1], sep=" ")
        assert "parameter_groups={'rolling_balance'}" in (ROOT/"MATLAB/Full/run_simulation.m").read_text()
        assert "experiment.design.method='acker'" in preset
        base = ROOT/"MATLAB/Full/model"
        self.mass_expressions = read_assignments(base/"mass_matrix.m", "M", 11)
        self.residual_expressions = read_assignments(base/"model_residual.m", "c", 5)
        self.kinematic_expressions = read_assignments(base/"model_kinematics.m", "dq", 7)
        self.x0 = np.zeros(12)
        self.x0[1] = self.V
        self.scale = Model.from_project().length
        self.q = self.p["R"]/self.scale
        self.A = self.jacobian(lambda x: self.rhs(x, np.zeros(2)), self.x0)
        self.B = self.jacobian(lambda u: self.rhs(self.x0, u), np.zeros(2))
        lateral = [6,8,0,3]
        embed = np.zeros((12,4))
        embed[lateral,:] = np.eye(4)
        embed[2,0] = self.A[2,0]
        al = self.A[lateral,:]@embed
        bl = self.B[lateral,0]
        lon = [7,9,1,4]
        self.K = np.zeros((2,12))
        self.K[0,lateral] = self.acker(al,bl,self.lateral_poles)
        self.K[1,lon] = self.acker(self.A[np.ix_(lon,lon)],self.B[lon,1],self.longitudinal_poles)
        self.phase_factor = -(self.K[1,1]+self.K[1,4])/self.K[1,7]
        self.eq_jac = self.jacobian(lambda v: self.equilibrium_residual(v,0.),np.zeros(2))
        self.eq_slope = -np.linalg.solve(self.eq_jac,self.jacobian(
            lambda r: self.equilibrium_residual(np.zeros(2),r[0]),np.zeros(1)).ravel())
        self.cache = {}

    @staticmethod
    def jacobian(fun, value):
        columns = []
        for j in range(len(value)):
            z = np.array(value,dtype=complex)
            z[j] += 1e-20j
            columns.append(np.imag(fun(z))/1e-20)
        return np.array(columns).T

    @staticmethod
    def acker(a,b,poles):
        n = len(b)
        ctrb = np.column_stack([np.linalg.matrix_power(a,j)@b for j in range(n)])
        coeff = np.poly(poles)
        polynomial = np.eye(n)
        for value in coeff[1:]:
            polynomial = a@polynomial+value*np.eye(n)
        last = np.zeros(n)
        last[-1] = 1
        gain = np.linalg.solve(ctrb.T,last)@polynomial
        assert np.max(np.abs(np.poly(a-b[:,None]*gain)-coeff)) < 2e-7
        return gain

    def context(self,x,u):
        names = ["s1","s2","s3","sr","sg","psi","theta","phi","r","gamma","xG","yG"]
        context = dict(self.p)
        context.update(zip(names,x))
        context.update(np=np,F1=-u[0],M2=u[1])
        return context

    def arrays(self,x,u):
        context = self.context(x,u)
        dtype = np.result_type(x,u,float)
        mass = np.zeros((5,5),dtype=dtype)
        context["M"] = mass
        for index,code in self.mass_expressions:
            mass[index] = eval(code,{"__builtins__":{}},context)
        residual = np.zeros(5,dtype=dtype)
        for index,code in self.residual_expressions:
            residual[index] = eval(code,{"__builtins__":{}},context)
        kinematics = np.zeros(7,dtype=dtype)
        for index,code in self.kinematic_expressions:
            kinematics[index] = eval(code,{"__builtins__":{}},context)
        return mass,residual,kinematics

    def rhs(self,x,u):
        mass,residual,kinematics = self.arrays(x,u)
        return np.r_[np.linalg.solve(mass,-residual),kinematics]

    def control(self,x):
        return -self.K@(x-self.x0)

    def eq_state(self,r,theta,omega):
        x = np.zeros(12,dtype=np.result_type(r,theta,omega,float))
        spin_shift = omega*np.tan(theta)
        x[1] = self.V+spin_shift
        x[2] = omega
        x[4] = spin_shift
        x[6] = theta
        x[7] = self.phase_factor*spin_shift
        x[8] = r
        return x

    def equilibrium_residual(self,unknown,r):
        x = self.eq_state(r,*unknown)
        _,residual,_ = self.arrays(x,self.control(x))
        return residual[[0,3]]

    def equilibrium(self,rho):
        rho = float(rho)
        if rho in self.cache:
            return self.cache[rho]
        r = rho*self.scale
        solution = root(lambda z:self.equilibrium_residual(z,r),self.eq_slope*r,
                        tol=1e-11)
        # MINPACK can report poor progress after already finding the root.
        assert np.linalg.norm(solution.fun,np.inf) < 2e-10, solution.message
        theta,omega = solution.x
        jac = self.jacobian(lambda z:self.equilibrium_residual(z,r),solution.x)
        rr = self.jacobian(lambda z:self.equilibrium_residual(solution.x,z[0]),np.array([r]))
        derivative = -np.linalg.solve(jac,rr.ravel())*self.scale
        tp,op = derivative
        shiftp = op*np.tan(theta)+omega/np.cos(theta)**2*tp
        x = self.eq_state(r,theta,omega)
        xp = np.zeros(12)
        xp[1] = shiftp
        xp[2] = op
        xp[4] = shiftp
        xp[6] = tp
        xp[7] = self.phase_factor*shiftp
        xp[8] = self.scale
        dx = self.rhs(x,self.control(x))
        expected = np.zeros(12)
        expected[5] = omega/np.cos(theta)
        expected[7] = self.V
        expected[10:12] = dx[10:12]
        assert np.linalg.norm(dx-expected,np.inf) < 2e-9
        self.cache[rho] = (x,xp)
        return x,xp

    def embed(self,rho,z):
        x,xp = self.equilibrium(rho)
        x = x.astype(np.result_type(z,float))
        # z=[s1, sr/ell, theta-g, s3-omega_e, s2-s2e, sg-sge, gamma, phi_phase-phi_e]
        x[0] += z[0]
        x[3] += self.scale*z[1]
        x[6] += z[2]
        x[2] += z[3]
        x[1] += z[4]
        x[4] += z[5]
        x[9] += z[6]
        x[7] += z[7]
        return x,xp

    def field(self,rho,z):
        x,xp = self.embed(rho,z)
        dx = self.rhs(x,self.control(x))
        v = dx[8]/self.scale
        zdot = np.array([dx[0],dx[3]/self.scale,dx[6]-xp[6]*v,
                         dx[2]-xp[2]*v,dx[1]-xp[1]*v,
                         dx[4]-xp[4]*v,dx[9],dx[7]-self.V-xp[7]*v])
        return v,zdot

    def extract(self,x):
        rho = x[8]/self.scale
        xe,_ = self.equilibrium(rho)
        z = np.array([x[0],x[3]/self.scale,x[6]-xe[6],x[2]-xe[2],
                      x[1]-xe[1],x[4]-xe[4],x[9],x[7]-xe[7]])
        return rho,z


def storage(model,rho,q,derivative=False):
    a = model.jacobian(lambda z:model.field(rho,z)[1],np.zeros(8))
    p = solve_continuous_lyapunov(a.T,-q)
    if not derivative:
        return p
    h = 1e-5
    da = (model.jacobian(lambda z:model.field(rho+h,z)[1],np.zeros(8))
          -model.jacobian(lambda z:model.field(rho-h,z)[1],np.zeros(8)))/(2*h)
    dp = solve_continuous_lyapunov(a.T,-(da.T@p+p@da))
    return p,dp


def exact_linear_checks(model):
    """Rational checks of the pole polynomial and implicit-function condition."""
    import sympy as sp

    p = {key:sp.Rational(str(value)) for key,value in model.p.items()}
    rr,m,g,h,mp,mw = [p[key] for key in ["R","mr","g","h","mp","mw"]]
    speed = sp.Rational(str(model.speed))
    vv = speed/rr
    cc = p["JPz"]+p["JR"]+p["JW2"]
    inertia = cc+rr**2*(mp+mw)+2*rr*h*mp+p["JPx"]-p["JPz"]+h**2*mp
    gl = g*(rr*(mp+mw)+h*mp)
    ll = p["JW1"]+rr**2*(mp+mw)+rr*h*mp
    kappa = p["JW1"]*vv/cc
    br = p["BR"]
    a5 = sp.Matrix([[0,0,1,0,0],[0,0,rr,1,0],
        [gl/inertia,-g*m/inertia,-br*rr**2/inertia,-br*rr/inertia,ll*vv/inertia],
        [-g,0,-br*rr/m,-br/m,-rr*vv],[0,0,-kappa,0,0]])
    b5 = sp.Matrix([0,0,rr/inertia,1/m,0])
    embed = sp.zeros(5,4)
    embed[:4,:] = sp.eye(4)
    embed[4,0] = -kappa
    al = a5[:4,:]*embed
    bl = b5[:4,:]

    def exact_acker(aa,bb,poles):
        n = aa.rows
        controllability = sp.Matrix.hstack(*[aa**j*bb for j in range(n)])
        lam = sp.Symbol('lambda')
        poly = sp.Poly(sp.prod(lam-sp.Rational(str(value)) for value in poles),lam)
        polynomial = sp.eye(n)
        for coefficient in poly.all_coeffs()[1:]:
            polynomial = aa*polynomial+coefficient*sp.eye(n)
        last = sp.zeros(1,n); last[0,n-1] = 1
        gain = last*controllability.inv()*polynomial
        return gain,poly

    gain,poly = exact_acker(al,bl,model.lateral_poles)
    feedback = gain.row_join(sp.zeros(1,1))
    lam = poly.gen
    assert sp.Poly((a5-b5*feedback).charpoly(lam).as_expr(),lam) == sp.Poly(lam*poly.as_expr(),lam)
    eqjac = sp.Matrix([[rr*gain[0,0]-gl,-ll*vv],
                       [gain[0,0]+m*g,rr*m*vv]])
    determinant = eqjac.det()
    assert determinant != 0

    assert p["BP"] == 0
    mass = sp.Matrix([[p["JW1"]+rr**2*(mp+mw+m),rr*h*mp],
                      [rr*h*mp,p["JPy"]+h**2*mp]])
    force = mass.inv()*sp.Matrix([1,-1])
    restoring = mass.inv()*sp.Matrix([0,g*h*mp])
    an = sp.Matrix([[0,0,1,0],[0,0,0,1],[0,restoring[0],0,0],
                    [0,restoring[1],0,0]])
    bn = sp.Matrix([0,0,*force])
    gain_lon,poly_lon = exact_acker(an,bn,model.longitudinal_poles)
    assert sp.Poly((an-bn*gain_lon).charpoly(poly_lon.gen).as_expr(),poly_lon.gen) == poly_lon
    lateral = [6,8,0,3]
    numeric_gain = np.array(gain,dtype=float).ravel()
    numeric_lon = np.array(gain_lon,dtype=float).ravel()
    error = max(np.max(np.abs(numeric_gain-model.K[0,lateral]))/(1+np.max(np.abs(numeric_gain))),
                np.max(np.abs(numeric_lon-model.K[1,[7,9,1,4]]))/(1+np.max(np.abs(numeric_lon))))
    assert error < 1e-9
    assert np.linalg.norm(np.array(eqjac,dtype=float)-model.eq_jac,np.inf) < 2e-8
    return dict(exact_lateral_polynomial_identity=True,
                exact_longitudinal_polynomial_identity=True,
                exact_equilibrium_determinant_nonzero=True,
                exact_equilibrium_determinant_sign=int(sp.sign(determinant)),
                relative_numeric_gain_difference=float(error))


def coordinate_chain_rule_check(model):
    rng = np.random.default_rng(14)
    errors = []
    for _ in range(12):
        rho = rng.uniform(-.04,.04)
        z = rng.normal(size=8)*1e-4
        x,_ = model.embed(rho,z)
        dx = model.rhs(x,model.control(x))
        dx[7] -= model.V
        step = 1e-6
        plus = model.extract(x+step*dx)[1]
        minus = model.extract(x-step*dx)[1]
        errors.append(float(np.max(np.abs((plus-minus)/(2*step)-model.field(rho,z)[1]))))
    assert max(errors) < 2e-8
    return max(errors)


def simulate(model,q,theta_deg):
    # Phase and position coordinates not used by the controller are removed.
    idx = [0,1,2,3,4,6,7,8,9]
    x0 = model.x0.copy()
    x0[6] = np.deg2rad(theta_deg)

    def embed(y):
        x = np.zeros(12)
        x[idx] = y
        return x

    def rhs(t,y):
        x = embed(y)
        dx = model.rhs(x,model.control(x))
        dx[7] -= model.V
        return dx[idx]

    def event(t,y):
        x = embed(y)
        return .030-abs(x[8])
    event.terminal = True
    event.direction = -1
    solution = solve_ivp(rhs,(0,40),x0[idx],rtol=2e-10,atol=1e-12,
                         dense_output=True,max_step=.03,events=event)
    assert solution.success
    times = np.linspace(0,solution.t[-1],601)
    points = [embed(solution.sol(t)) for t in times]
    data = [model.extract(x) for x in points]
    integrand = np.array([abs(z[2]*(model.q*z[0]+z[1])) for _,z in data])
    area = np.r_[0,np.cumsum((integrand[1:]+integrand[:-1])*np.diff(times)/2)]
    energies = np.array([z@storage(model,rho,q)@z for rho,z in data])
    ratios = []
    for rho,z in data[::12]:
        dissipation = z@q@z
        if dissipation < 1e-15:
            continue
        p,dp = storage(model,rho,q,derivative=True)
        v,f = model.field(rho,z)
        vd = 2*z@p@f+v*(z@dp@z)
        ratios.append(-vd/dissipation)
    output = dict(theta0_deg=theta_deg,reached_40s=bool(solution.t[-1]>=39.99),
                  final_time=float(solution.t[-1]),final_r_m=float(points[-1][8]),
                  maximum_abs_r_m=float(max(abs(x[8]) for x in points)),
                  initial_storage=float(energies[0]),
                  accumulated_normalized_area=float(area[-1]),
                  accumulated_area_m_rad=float(model.scale*area[-1]),
                  sampled_minimum_dissipation_ratio=float(min(ratios)),
                  sampled_maximum_area_plus_storage_minus_initial=float(np.max(area+energies-energies[0])),
                  final_theta_relation_error_rad=float(data[-1][1][2]),
                  max_gamma_deg=float(max(abs(np.rad2deg(x[9])) for x in points)),
                  max_phi_rate_error=float(max(abs(x[1]-x[2]*np.tan(x[6])-model.V) for x in points)))
    return output,(times,area,energies)


def main():
    model = FullModel()
    exact_checks = exact_linear_checks(model)
    chain_error = coordinate_chain_rule_check(model)
    zero = np.zeros(8)
    a = model.jacobian(lambda z:model.field(0.,z)[1],zero)
    poles = np.linalg.eigvals(a)
    e = np.zeros(8); e[2] = 1
    v = np.zeros(8); v[0] = model.q; v[1] = 1
    margin = .1
    q = np.outer(e,e)+np.outer(v,v)+margin*np.eye(8)
    p = solve_continuous_lyapunov(a.T,-q)
    assert np.min(np.linalg.eigvalsh(p)) > 0
    assert np.max(np.real(poles)) < -.1
    residual = np.linalg.norm(a.T@p+p@a+q,np.inf)
    family = []
    for r in [-.10,-.05,-.02,0.,.02,.05,.10]:
        x,xp = model.equilibrium(r/model.scale)
        ar = model.jacobian(lambda z:model.field(r/model.scale,z)[1],zero)
        l = -(ar.T@p+p@ar)
        relative_margin = np.min(np.linalg.eigvalsh(l-.5*q))
        family.append(dict(r_m=r,theta_deg=float(np.rad2deg(x[6])),sigma3=float(x[2]),
                           max_real_transverse_pole=float(np.max(np.real(np.linalg.eigvals(ar)))),
                           common_P_minus_half_Q_min_eigenvalue=float(relative_margin)))
    critical_r = brentq(lambda r:np.max(np.real(np.linalg.eigvals(model.jacobian(
        lambda z:model.field(r/model.scale,z)[1],zero)))),.02,.05)
    cases,plot_data = [],[]
    for theta in [.001,.005,.01,.02,.05,.1]:
        case,data = simulate(model,q,theta)
        cases.append(case)
        plot_data.append((theta,*data))
        print(json.dumps(case),flush=True)
    output = dict(scope="active rolling_balance preset, unsaturated full model, relative coordinates",
                  speed_m_s=model.speed,parameters=model.p,K=model.K.tolist(),
                  length_scale_m=model.scale,eq_slope_per_m=model.eq_slope.tolist(),
                  equilibrium_jacobian_determinant=float(np.linalg.det(model.eq_jac)),
                  transverse_A=a.tolist(),storage_P=p.tolist(),dissipation_Q=q.tolist(),
                  transverse_poles=poles.tolist(),P_eigenvalues=np.linalg.eigvalsh(p).tolist(),
                  lyapunov_residual=residual,family=family,exact_linear_checks=exact_checks,
                  coordinate_chain_rule_max_error=chain_error,
                  numerical_transverse_stability_boundary_r_m=float(critical_r),cases=cases,
                  local_nonlinear_theorem="With the parameter-dependent storage P(rho), a sufficiently small rho,z neighborhood satisfies Vdot <= -0.5*z'Qz by smoothness. Numeric radius not certified.")
    (HERE/"area_dissipation_results.json").write_text(json.dumps(output,indent=2))
    print(json.dumps({k:output[k] for k in ["speed_m_s","eq_slope_per_m",
          "equilibrium_jacobian_determinant","transverse_poles","P_eigenvalues",
          "lyapunov_residual","family","numerical_transverse_stability_boundary_r_m","cases"]},indent=2))
    import matplotlib.pyplot as plt
    fig,axs = plt.subplots(1,2,figsize=(10.5,3.7),constrained_layout=True)
    rr = np.linspace(0,.1,81)
    growth = [np.max(np.real(np.linalg.eigvals(model.jacobian(
        lambda z:model.field(r/model.scale,z)[1],zero)))) for r in rr]
    axs[0].plot(rr*100,growth,lw=2)
    axs[0].axhline(0,color="black",lw=.8)
    axs[0].axvline(critical_r*100,color="tab:red",ls="--",label="Numerical stability boundary")
    axs[0].set(xlabel="Equilibrium rod position (cm)",ylabel="Largest real transverse pole (1/s)")
    axs[0].legend(fontsize=8)
    for theta,t,area,energy in plot_data:
        if theta <= .02:
            axs[1].plot(t,(area+energy)/energy[0],label=f"Initial tilt {theta:g} deg")
    axs[1].axhline(1,color="black",ls="--",lw=.8)
    axs[1].set(xlabel="Time (s)",ylabel="(Accumulated area + storage) / initial storage")
    axs[1].legend(fontsize=8)
    for ax in axs: ax.grid(alpha=.2)
    fig.savefig(HERE/"area_dissipation.png",dpi=180)
    plt.close(fig)


if __name__ == "__main__":
    main()
