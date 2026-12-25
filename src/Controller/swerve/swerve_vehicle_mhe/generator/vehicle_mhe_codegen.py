#!/usr/bin/env python3
"""Full planar swerve MHE; source of truth for the C solver ABI.

x = [v_body(3), wheel_speed(4), steer_angle(4), steer_rate(4), theta(35)].
Normalized theta = [mass, Izz, radius, Jd(4), bd(4), cd(4), Js(4), bs(4),
                   cs(4), drive_offset(4), steer_offset(4)].
u = [body/wheel_collocation_rates(14), steer_node_rates(8), contact_model_noise(8)].
Contact forces are eliminated analytically through the compliant-contact law.
p = [known joint torque(8), interval_dt, Coulomb deadbands(8), tire_stiffness(2)].

Torque is DATA, never a free optimization input. Tire forces couple wheel and
rigid-body dynamics. Soft rolling constraints allow model mismatch/slip. theta
is constant within a window and has a soft arrival prior, not a fixed x0.
Unobservable parameters are frozen by the runtime at their prior; all other
parameters are optimized jointly with the entire state/force trajectory.
"""
from pathlib import Path
import os as _os
import sys
import numpy as np

# Read the shared chassis physical parameters and geometry.
SHARED_PARAMETERS_DIR = Path(__file__).resolve().parent
ROOT = Path(__file__).resolve().parents[5]  # .../27_engibot_k2（修复 main() 未定义 ROOT）
if str(SHARED_PARAMETERS_DIR) not in sys.path:
    sys.path.insert(0, str(SHARED_PARAMETERS_DIR))
from swerve_parameters import (
    BODY_VELOCITY_LIMIT, DEFAULT_DYNAMICS, DEFAULT_GEOMETRY,
    DRIVE_OMEGA_LIMIT, PREDICTION_DT, STEER_OMEGA_LIMIT)

D = DEFAULT_DYNAMICS
GEOMETRY = DEFAULT_GEOMETRY
X, Y = zip(*GEOMETRY.xy_tuple)

# MHE-owned numeric normalization and residual scales. Modeling nominal values
# in swerve_parameters.py and these numerical estimator scales can vary
# independently even when their current magnitudes match.
MHE_RADIUS_SCALE = 0.065
MHE_DRIVE_INERTIA_SCALE = 0.006
MHE_STEER_INERTIA_SCALE = 0.02

NX, NU, NP, NY, NY0, NYE, N = 50, 30, 19, 56, 106, 24, 20
SCALE = np.r_[40., 2., MHE_RADIUS_SCALE,
              np.full(4, MHE_DRIVE_INERTIA_SCALE), np.full(4, .02),
              np.full(4, .1), np.full(4, MHE_STEER_INERTIA_SCALE), np.full(4, .01),
              np.full(4, .1), np.full(8, .1)]
LOWER = np.r_[1., .05, .02, np.full(4, 1e-5), np.zeros(8),
              np.full(4, 1e-5), np.zeros(8), np.full(8, -5.)] / SCALE
UPPER = np.r_[500., 100., .3, np.ones(4), np.full(4, 2.), np.full(4, 5.),
              np.ones(4), np.full(4, 2.), np.full(4, 5.), np.full(8, 5.)] / SCALE


def build_ocp(export_dir, horizon=N):
    import casadi as ca
    from acados_template import AcadosModel, AcadosOcp
    x, u, p = ca.SX.sym('x', NX), ca.SX.sym('u', NU), ca.SX.sym('p', NP)
    v, w, q, dq = x[:3], x[3:7], x[7:11], x[11:15]
    theta = x[15:] * ca.DM(SCALE)
    mass, izz, radius = theta[0], theta[1], theta[2]
    jd, bd, cd = theta[3:7], theta[7:11], theta[11:15]
    js, bs, cs = theta[15:19], theta[19:23], theta[23:27]
    od, os = theta[27:31], theta[31:35]
    dt = p[8]
    c, s = ca.cos(q), ca.sin(q)
    xm = ca.DM(list(X))
    ym = ca.DM(list(Y))
    vx_w, vy_w = v[0]-ym*v[2], v[1]+xm*v[2]
    longitudinal=p[17]*(radius*w-c*vx_w-s*vy_w)+u[22:26]
    lateral=-p[18]*(-s*vx_w+c*vy_w)+u[26:30]
    fx, fy = c * longitudinal - s * lateral, s * longitudinal + c * lateral
    inertial_acc = ca.vertcat(ca.sum1(fx)/mass, ca.sum1(fy)/mass)
    dv = ca.vertcat(inertial_acc[0] + v[2]*v[1],
                    inertial_acc[1] - v[2]*v[0], ca.sum1(xm*fy-ym*fx)/izz)
    dw = (p[:4] - bd*w - cd*ca.tanh(w/p[9:13]) - od - radius*longitudinal)/jd
    rolling = ca.vertcat(v[0]-ym*v[2]-radius*w*c, v[1]+xm*v[2]-radius*w*s)
    measurement = ca.vertcat(w, q, dq, v[2], rolling, v)
    # Coupled contact/body dynamics use two lifted Radau IIA stages. Steering
    # is observed at both ends: integrate its independent motor momentum using
    # Simpson quadrature along the observed rate trajectory, with trapezoidal
    # angle kinematics. This avoids a stiff motor forward solve under a held
    # approximation to the measured, time-varying effort.
    rate1, rate2 = u[:7], u[7:14]
    steer_rate = u[14:22]
    endpoint = ca.vertcat(x[:7]+dt*(.75*rate1+.25*rate2), x[7:15]+dt*steer_rate)
    node1 = ca.vertcat(x[:7]+dt*(5./12*rate1-1./12*rate2), x[7:15]+dt/3*steer_rate)
    momentum_scale = ca.vertcat(mass, mass, izz, jd)
    residual_scale = ca.vertcat(mass, mass, izz, ca.DM(np.full(4, MHE_DRIVE_INERTIA_SCALE)))
    flow = ca.Function('physical_flow', [x, u, p], [ca.vertcat(dv,dw)*momentum_scale])
    defect1 = (momentum_scale*rate1-flow(ca.vertcat(node1,x[15:]),u,p))/residual_scale
    defect2 = (momentum_scale*rate2-flow(ca.vertcat(endpoint,x[15:]),u,p))/residual_scale
    midpoint_rate = .5*(dq+endpoint[11:15])
    average_sign = (ca.tanh(dq/p[13:17])+4*ca.tanh(midpoint_rate/p[13:17])+
                    ca.tanh(endpoint[11:15]/p[13:17]))/6
    steer_momentum = (js*u[18:22]-p[4:8]+bs*midpoint_rate+cs*average_sign+os)/MHE_STEER_INERTIA_SCALE
    steer_defect = ca.vertcat(u[14:18]-midpoint_rate,steer_momentum)
    stage = ca.vertcat(measurement,inertial_acc,defect1,defect2,steer_defect,u[22:30])
    model = AcadosModel()
    model.name = 'swerve_vehicle_mhe'
    model.x, model.u, model.p = x, u, p
    model.cost_y_expr = stage
    model.cost_y_expr_0 = ca.vertcat(stage, x)
    model.cost_y_expr_e = measurement
    ocp = AcadosOcp()
    ocp.model = model
    ocp.name = model.name
    opt = ocp.solver_options
    opt.N_horizon = horizon
    opt.tf = float(horizon)
    model.disc_dyn_expr = ca.vertcat(endpoint, x[15:])
    opt.integrator_type = 'DISCRETE'
    opt.nlp_solver_type = 'SQP'
    opt.nlp_solver_max_iter = 30
    opt.nlp_solver_tol_stat = 1e-3
    opt.nlp_solver_tol_eq = 1e-5
    opt.nlp_solver_tol_ineq = 1e-5
    opt.nlp_solver_tol_comp = 1e-5
    opt.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    # 2026-12-26: N=20 时 min(5, horizon) 会把 20 个区间 partial-condense 成 5 块稠密大 QP，
    # RDK X5(A55) 上单次 MHE 求解 ~127ms；默认改为不 condense（cond_N=horizon），
    # 可用环境变量 MHE_COND_N 覆盖做单变量对比（留痕见板端 worklog/2026-12-26.md）。
    cond_n_env = _os.environ.get("MHE_COND_N", "").strip()
    opt.qp_solver_cond_N = int(cond_n_env) if cond_n_env else horizon
    opt.qp_solver_ric_alg = 0
    opt.qp_solver_cond_ric_alg = 0
    opt.qp_solver_iter_max = 100
    opt.hessian_approx = 'GAUSS_NEWTON'
    opt.levenberg_marquardt = 1e-5
    # Discrete residuals have explicit noise variances; do not multiply the
    # measurement/arrival cost by the integration period a second time.
    opt.cost_scaling = np.ones(horizon+1)
    opt.print_level = 0
    for suffix, dim in [('', NY), ('_0', NY0), ('_e', NYE)]:
        setattr(ocp.cost, 'cost_type'+suffix, 'NONLINEAR_LS')
        setattr(ocp.cost, 'W'+suffix, np.eye(dim))
        setattr(ocp.cost, 'yref'+suffix, np.zeros(dim))
    for suffix in ('_0',):
        setattr(ocp.constraints, 'idxbx'+suffix, np.arange(15, NX))
        setattr(ocp.constraints, 'lbx'+suffix, LOWER.copy())
        setattr(ocp.constraints, 'ubx'+suffix, UPPER.copy())
    # Stage zero is an estimated arrival state, with NO hard initial equality.
    ocp.constraints.idxbxe_0 = np.array([], dtype=int)
    ocp.parameter_values = np.r_[np.zeros(8), PREDICTION_DT,
                                 np.full(4, D.drive_coulomb_scale),
                                 np.full(4, D.steer_coulomb_scale), 500., 1000.]
    ocp.code_gen_options.code_export_directory = str(Path(export_dir).resolve())
    return ocp


def write_model_header(path):
    constants = dict(
        mx=X, my=Y, scale=SCALE, mass=D.mass, yaw_inertia=D.yaw_inertia,
        wheel_radius=GEOMETRY.wheel_d_radius, dt=PREDICTION_DT,
        wheel_deadband=D.drive_coulomb_scale, steer_deadband=D.steer_coulomb_scale,
        drive_eff_inertia=D.drive_eff_inertia, steer_eff_inertia=D.steer_eff_inertia,
        drive_b=D.drive_b, steer_b=D.steer_b, drive_tau_c=D.drive_tau_c,
        steer_tau_c=D.steer_tau_c, drive_tau_0=D.drive_tau_0, steer_tau_0=D.steer_tau_0,
        drive_limit=DRIVE_OMEGA_LIMIT, steer_limit=STEER_OMEGA_LIMIT,
        body_limit=BODY_VELOCITY_LIMIT)
    with path.open('x') as header:
        header.write('// 由 vehicle_mhe_codegen.py 根据 k2 分配器模型生成。\n'
                     '#ifndef SWERVE_VEHICLE_MHE__MODEL_HPP_\n'
                     '#define SWERVE_VEHICLE_MHE__MODEL_HPP_\n'
                     '#include <array>\n\nnamespace swerve_mhe::model {\n')
        for key, value in constants.items():
            if np.isscalar(value):
                header.write(f'inline constexpr double {key} = {value};\n')
            else:
                items = ', '.join(str(float(v)) for v in value)
                header.write(f'inline constexpr std::array<double, {len(value)}> {key}'
                             f'{{{items}}};\n')
        header.write('}  // namespace swerve_mhe::model\n'
                     '#endif  // SWERVE_VEHICLE_MHE__MODEL_HPP_\n')


def main():
    from acados_template import AcadosOcpSolver, utils

    # Fail locally instead of allowing the template library to fetch a renderer.
    renderer = utils.get_tera_exec_path()
    if not Path(renderer).is_file() or not utils.is_tera_version_sufficient(
            renderer, utils.TERA_DEFAULT_VERSION):
        raise RuntimeError("生成前请安装匹配的本地 acados t_renderer")
    utils.get_tera = lambda: renderer
    output = ROOT / "generated" / "swerve_vehicle_mhe"
    output.mkdir(parents=True, exist_ok=False)
    ocp = build_ocp(output)
    ocp.code_gen_options.json_file = 'acados_ocp_swerve_vehicle_mhe.json'
    AcadosOcpSolver.generate(ocp)
    write_model_header(output / "model.hpp")


if __name__ == '__main__':
    main()
