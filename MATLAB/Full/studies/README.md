# 专题研究

在 Full 目录运行 `run_study('list')` 查看名称；`report=run_study('名称')` 执行。
脚本型专题的参数在本目录对应文件顶部修改；函数型专题可通过 `run_study` 继续传参。

| 名称 | 实现 | 类型 |
|---|---|---|
| `eigenline_lqr_comparison` | `run_eigenline_lqr_comparison.m` | 函数 |
| `eigenline_manifold` | `run_eigenline_manifold_study.m` | 函数 |
| `equilibrium_balance` | `run_equilibrium_balance_study.m` | 脚本 |
| `mate_speed_relinearization` | `run_mate_speed_relinearization.m` | 脚本 |
| `allowable_theta_vs_speed` | `run_allowable_theta_vs_speed.m` | 脚本 |
| `zero_yaw_manifold` | `run_zero_yaw_manifold_study.m` | 脚本 |
| `manifold_hardware` | `run_manifold_hardware.m` | 函数 |
| `manifold_hardware_tuning` | `run_manifold_hardware_tuning.m` | 函数 |
| `manifold_overshoot` | `run_manifold_overshoot_study.m` | 函数 |
| `direct_upright_turning` | `verify_direct_upright_turning.m` | 函数 |

新增 `report=run_study('eigenline_manifold')`：以给定右零特征向量直线为目标的完整模型仿真，
显示状态、非线性平衡曲面及向量／曲线／轨迹对照；[公式与用法](../../../Derivation/FullModel/analysis/eigenline_reduced_lqr_comparison.md)。
此专题默认不保存图片或数值文件。

本目录脚本默认 `save_figures=false`，显示图窗并保留原有 MAT/CSV 数值结果保存。
需要 PNG 时将对应脚本的 `save_figures` 改为 `true`。

`analysis/manifold/` 保持原样，因此调用其中分析函数的专题仍沿用其内部的图片和数据保存逻辑；
尤其 `zero_yaw_manifold` 调用的 `straight_test` 和 `manifold_overshoot` 会保存图片。
历史生成图已经清理，以下表格是既有实验记录，未重新计算。

## 仿真过程中在线重新线性化

运行 `run_study('mate_speed_relinearization')`，参数在 `studies/run_mate_speed_relinearization.m` 中修改 可按 Máté 之前采用的流程进行在线 gain scheduling。脚本先在速度网格上分别重新线性化完整模型并进行 pole placement，得到 `K(v)` 表。固定时间步循环每一步读取当前模拟速度 `v(t)=R*sigma2(t)`，在相邻设计点之间插值得到 `K(t)`，然后用 forward Euler 更新完整非线性状态。该入口不使用 `ode45`。

每轮初始速度与固定目标速度相等；仿真过程中目标速度保持不变，但线性化速度和 K 随实际速度变化。期望极点保持不变。默认比较 `theta0=0 deg` 和 `theta0=1 deg`，两者的初始偏航角速度均为零，并扫描多个临界速度以下的目标速度。

滚动路径状态在零速度处失去可控性，因此脚本在实际速度降至 `min_design_speed` 时停止该轮，而不会静默切换为静止控制器。这里仍使用本仓库的完整模型和当前物理参数，并不声称数值参数与 Máté 的模型完全相同。结果保存到 `results/mate_online_relinearization/`。

速度表间隔由 `gain_schedule_step` 设置，默认 `0.01 m/s`。减小它可更精细地逼近每次按当前速度重新设计的结果，但会增加启动时的预计算时间。若用于诊断并确实需要在每次控制器求值时重新计算 Jacobian，可将脚本中的 `gain_schedule.exact` 改为 `true`；该模式会非常慢。

固定积分步长由脚本中的 `fixed_step` 设置，默认 `0.001 s`，与 `MATLAB/Lat/simulation/timeConstantSimu.m` 一样采用显式 forward Euler。增大步长会加快运行，但也会降低数值精度和稳定性。

## 初始侧倾允许范围随速度变化

运行 `run_study('allowable_theta_vs_speed')`，参数在 `studies/run_allowable_theta_vs_speed.m` 中修改。脚本对每个速度重新线性化一次并计算固定 K，然后从 `theta0=0` 分别向正、负方向搜索能完成 30 s 仿真的最大初始侧倾，绘制允许区间。初始速度始终等于设计／参考速度，初始偏航角速度为零。大量边界试验使用固定步长 forward Euler；步长由 `fixed_step` 设置。

当前“allowable”要求未触发 80° 侧倾终止、完成整个仿真，并在最后5秒满足 theta、r、psi、gamma 的速度及前进速度误差阈值。阈值集中在脚本顶部的 `acceptance` 中。该定义仍不包含杆行程或执行器饱和。搜索上限和角度精度分别由 `maximum_test_angle` 和 `angle_tolerance` 设置；若边界达到搜索上限，结果表中的 `*_limit_capped` 会标记该值只是下界。结果保存在 `results/allowable_theta_vs_speed/`。

## Manifold LQR：1.2 m/s、7.5 cm 杆行程调参

运行 `report=run_study('manifold_hardware')`，默认初始侧倾 1.5°、速度 1.2 m/s，
杆质量 2.3 kg、BR=6.5，仿真 30 s。`run_study('manifold_hardware',-1.5,false)`
可验证负侧倾并关闭绘图。原 manifold 实验保留原 Q/R；力限幅为 27.5 N。

选定参数为 `Q=diag([2 1 1 2 1 0.5 20 200 5])`、`R=diag([0.01 0.1])`。
Q 对应 `[sigma1 sigma2 sigma3 sigma_r sigma_g psi theta r gamma]`，
先投影到八维可控子空间，再求 LQR；K 随目标平衡点重新计算。

| 初始侧倾 | 速度 m/s | 原杆峰值 cm | 调参后 cm | 原始峰值力 N | 峰值力矩 N m | 筛选通过 |
|---|---|---|---|---|---|---|
| ±1° | 1.2 | 4.6674 | 4.08 | 14.5266 | 0.0339 | 是 |
| ±1.5° | 1.2 | 6.9024 | 6.017 | 21.7456 | 0.0755 | 是 |
| 2° | 1.2 | 9.0474 | 7.866 | 28.9138 | 0.1323 | 否 |
| 3° | 1.2 | 提前终止 | 11.49 | 43.0491 | 0.2862 | 否 |
| 1.5° | 1.1 | 7.8625 | 6.73 | 24.9830 | 0.0736 | 是 |
| 1.5° | 1.3 | 6.0327 | 5.37 | 19.0173 | 0.0738 | 是 |

表中力为限幅前请求；实际施加的力始终限幅在 ±27.5 N。
1.2 m/s、±1.5° 的最后 5 s 力峰值约 0.2864 N，最终侧倾约 ±0.0064°。
因此通过行程/输入/稳态变化率筛选，但仍不满足原函数 0.001° 的精确直立判据。

`study=run_study('manifold_hardware_tuning')` 可复现 27 组权重搜索，以及 0.005 s
最大积分步长的正负侧倾和邻近速度复核；可用 `(speed,angles)` 自定义搜索工况。
结果位于 `results/manifold_hardware_tuning_v1.2/`。旧 2.375 m/s 数值结果保存在
`results/manifold_hardware_tuning/`，不再是当前默认配置。
搜索筛选要求完成 30 s、max|r|<0.075 m、原始力/力矩请求不超过
27.5 N/15 N m、最后 5 s 力不超过连续力 9.2 N，以及终态相对变化率 <1e-4。
`passed` 仅表示这些仿真筛选条件；`exact_target_reached` 单独记录精确目标条件。
2° 在本轮 27 组搜索中未找到通过项；这不证明所有 LQR 权重均不可行。

上述结果只覆盖表中离散工况，不构成连续吸引域证明。
模型使用连续状态反馈，尚未包括硬件 10 ms 采样保持、IMU 延迟/噪声和热模型；
短时力超过 9.2 N，不能据此证明热约束通过。15 N m 沿用既有仿真力矩限幅，
尚未独立核实为实际轮电机额定值。

`study=run_study('eigenline_reduced_comparison')` 比较两个 reduced-model 控制器，
在同一个 full model 中使用相同初值、参数、限幅和目标 `theta_e=0`。
红色为平移到共同目标的 eigenline 控制律，蓝色为 reduced balancing LQR。
默认显示状态空间对比图与状态时间响应叠加图，不保存文件。
时间响应包含全部 12 状态、F、M2、前进速度及 invariant 漂移；`plot_state_history=false` 可关闭。
`plant='linear'` 可验证两者收敛到同一个目标。
[控制律与图](../../../Derivation/FullModel/analysis/eigenline_reduced_lqr_comparison.md)。

`study=run_study('feedforward_comparison')` 比较给定 balancing 控制律中的固定平衡点前馈
与当前状态前馈。保持相同初值、目标和增益，默认 full model、一张状态空间图、不保存文件。
可传 `struct('theta0_deg',3)` 修改初始侧倾，或 `struct('plant','linear')` 验证线性模型。
[公式、参数与方法](../../../Derivation/FullModel/analysis/feedforward_comparison.md)。

`study=run_study('intersection_manifold')` 或 `run_study('intersection_sliding')`
运行交线平衡力前馈与始终同时生效的 F/M2 直接反馈，无状态相关矩阵求逆或边界层项：`normal_gain=20` 调节到线反馈，
`tangent_gain=1` 调节弱目标点反馈，无阶段切换、俯仰参考或幅值标定。
默认 120 s，显示状态空间图和全部状态时间响应，不自动保存。
`position_enable=false` 或 `tangent_gain=0` 可只测试到线；`target_theta_deg` 设置目标位置。
增益分离不保证消除目标位置偏差：最终位置以当前 full model 仿真结果为准，不保证达到 0°。
旧的仅反馈蓝面控制保留为 `run_study('intersection_sheet')`。
[交线表达式、控制律与图](../../../Derivation/FullModel/analysis/intersection_manifold_controller.md)。

`scan=run_study('controller_gain_scan')` 在四个 gain 坐标上做结构化网格扫描，
默认 `grid_levels=[11 11 5 5]`，即每种控制器 3025 组，范围为原值 ±30%。
Current-state FF 采用 `ell_i=alpha_i*ell_i0`；交线直接控制的法向反馈矩阵是 2x7，
因此四个坐标定义为前四个误差通道的列缩放：`C_s(:,1:4)=C_s0(:,1:4)*diag(alpha)`，
对应 sigma1、sigma_r、r-r_c、sigma3+kappa*theta-C0；其余三列、弱位置项及前馈保持不变。
网格每个轴必须有奇数个点，确保包含原始 gain。所有热图格子都是实际 full-model 仿真，
不插值，也不把四维随机点投影后取最小值。

脚本直接显示四张图：两张四维 gain 热图，以及两种控制器各自的原始/最优 theta 时间响应。
热图横纵坐标为 alpha1、alpha2，分面列/行为 alpha3、alpha4，颜色为 theta overshoot；
灰色代表未通过筛选，圆圈标原始 gain，星形标经过长时间复核的最优合格 gain。
两张热图共用颜色范围。每组先模拟 30 s，前五名再严格复核 120 s；
默认不保存文件。`summary` 包含每点的四维坐标、实际 gain 和指标，`validation` 包含复核结果。
只按 theta overshoot 排序、着色：`max(abs(theta(t)))-abs(theta(0))`，单位为度，最小为 0。
取消最终位置、杆位移峰值和控制力峰值相对 baseline 的限制；只保留完成仿真、
theta 已稳定、无输入饱和的有效性筛选，以及原来的物理限位停止条件。
Theta 稳定条件为末 5 s 的摆幅小于 0.01°、最大角速度小于 0.01°/s。
扫描采用自适应时间点，最优候选仍用 120 s、严格积分和固定采样复核。

```matlab
scan = run_study('controller_gain_scan');  % 3025 points/controller, 4 figures
scan = run_study('controller_gain_scan',struct('grid_levels',[5 5 3 3])); % 225 each
% Replay selected gains:
a = run_study('intersection_manifold',scan.controllers.intersection.replay_config);
b = run_study('feedforward_comparison',scan.controllers.state_ff.replay_config);
% Explicitly save MAT/CSV and all four figures:
scan = run_study('controller_gain_scan',struct('save_results',true,'save_figures',true));
```

本次 3025 点/控制器的 theta-only 扫描，最优候选经过 120 s 复核：
交线直接控制 overshoot 从 2.447° 降至 1.444°，current-state FF 从 1.952° 降至 1.687°。
MAT/CSV、两张加密热图和两张 theta 响应图更新在 `results/controller_gain_scan/`。

默认交线控制和 feedforward 比较使用扫描选中的 #1718/#3024 gain（FF 已按 theta-only 初值重新扫描）（原 #1701/#2300 为扫描基准）。
完整精度常数集中在 `config/tuned_controller_gains.m`；feedforward 比较中的固定/当前状态
前馈共用更新后的 balancing gain。`curve_gain` / `balance_gain` 可传入自定义矩阵，
显式设置为 `[]` 可重新计算原始 LQR gain；修改 Q/R 后若要重新设计也使用此方式。
Matched reduced-eigenline 和旧 sheet 实验仍保留各自的 LQR 设计。
后续 gain scan 将围绕当前默认 gain 扫描。

Current-state FF 仅更新 `F_ff=mr*(g*theta+R*V*sigma3)`；
两种前馈控制使用相同的固定目标 `r_des=r_e` 和 `theta_e`，反馈项与 gain 相同。
`current_rate='yaw_rate'` 时仅力前馈使用 `sigma3/cos(theta)`。
已恢复 #2300 扫描时采用的控制律。

交线控制现仅将 curve/point gain 的第一行用于 F；M2 独立使用原纵向 LQR，
可通过 `Q_long=[1 1 5]`、`rho_long=0.1` 调整。原双输入扫描结果不代表该分离版本的性能。

### Intersection controller: initial lean boundary

```matlab
scan = run_study('intersection_initial_theta_scan');
% Refine the first passing/failing boundary to 0.005 deg:
scan = run_study('intersection_initial_theta_scan',struct( ...
    'angle_tolerance_deg',0.005));
% Change the other fixed ICs or operating speed:
scan = run_study('intersection_initial_theta_scan',struct( ...
    'case_config',struct('speed',1.2,'rod0',0.02,'yaw_rate0',0.05)));
```

This scans both signs of theta(0), with fixed other ICs and the current
separated force/longitudinal controller. The production design still constructs
C0 and the point-reference gain for each initial condition; gains are not tuned
by the search. Expansion stops at the first failure on each side, then bisects
that bracket. This is a sampled one-dimensional IC slice, not a proof of the
full region of attraction or absence of disconnected passing intervals.

Passing means completing the configured duration (now 20 s by default) without hitting the 45 deg lean, 0.4 m rod,
or 45 deg body stops, and settling over the final 5 s: lean/body rates below
0.01 deg/s, rod rate below 1e-4 m/s, and speed error below 1e-3 m/s.
Actuator saturation is allowed and reported, with the existing 27.5 N / 15 Nm
limits. Passing does not require reaching theta=0. Defaults display one figure
and save no files; `save_data` / `save_figures` explicitly enable export.

Previous r0=0.02 m boundary (1.2 m/s, yaw_rate0=0.05 rad/s):
last passing / first failing theta0 is -2.47656250 / -2.47753906 deg on the
negative side and +4.02539062 / +4.02636719 deg on the positive side.
Boundary cases were rerun for 180 s with sample_time=0.005 s (MaxStep=0.005 s),
confirming passing/failing classifications. Both immediately adjacent failing
cases hit the 0.4 m rod stop in about 2.78 / 2.76 s.
Passing boundary cases peak at approximately 14.62 / 15.87 deg and settle
at approximately -4.11 / +6.55 deg; this is recovery to steady motion, not
zero-lean regulation. Results are in `results/intersection_initial_theta_scan/`.

The intersection study and IC scan now default to `rod0=0` (centered rod).
Yaw-rate IC remains 0.05 rad/s; set it explicitly to zero for lean-only perturbations.

For centered rod r0=0 (same 1.2 m/s and yaw_rate0=0.05 rad/s), the refined
last-pass / first-fail ICs are -3.46582031 / -3.46679688 deg and
+2.95410156 / +2.95507813 deg. The four cases were rechecked for 180 s
with sample_time=0.005 s. Both failing cases hit the 0.4 m rod stop.
Passing boundary cases peak near 14.89 / 15.29 deg and settle near
-5.28 / +5.87 deg. Results: `results/intersection_initial_theta_scan_rod0/`.

Current intersection simulation, initial-theta scan, and feedforward comparison
default to 20 s. Earlier 120/180 s boundary results above are historical checks.
Run `studies/plot_intersection_controller.m` for a single case; edit
`theta0_deg` at the top. This displays the trajectory and state histories without saving files.

Centered-rod gain rescan (20 s, theta0=1.5 deg, rod0=0, yaw_rate0=0.05 rad/s):
3025 candidates/controller within +/-30% of the previous tuned gains.
Validated intersection candidate #1718 reduces theta overshoot 5.0408 -> 4.4070 deg;
state-FF candidate #2941 reduces it 5.6636 -> 5.0279 deg. Both complete 20 s,
meet tail-settling criteria and avoid input saturation. Formal production
replays agree with the scanner trajectories. The new gains are applied in
`config/tuned_controller_gains.m` and both user-facing plot scripts.
Scan data and before/after figures: `results/controller_gain_scan_rod0/`.
Historical IC boundaries above used the prior gains; they do not establish
the allowable initial angles under these new gains.

```matlab
scan = run_study('controller_gain_scan',struct( ...
    'common',struct('rod0',0,'theta0_deg',1.5), ...
    'duration',20,'validation_duration',20));
```

The scanner now defaults to rod0=0 and 20 s for both horizons. The objective
is max(0,max(abs(theta_deg))-abs(theta0_deg)); other metrics only determine
eligibility. The point term and longitudinal controller are not retuned.

The current default IC is now theta-only: all 12 initial states are zero except
theta and sigma2=phi_dot=V. Both plot scripts construct this vector explicitly.
The production studies, gain scan and IC scan now default to yaw_rate0=0.
The recorded centered-rod gains above were optimized at yaw_rate0=0.05 rad/s;
that historical optimization is not a new scan for the theta-only ICs.

To scan only current-state FF with theta-only initial conditions:

```matlab
scan = run_study('controller_gain_scan',struct( ...
    'controllers',{{'state_ff'}}, ...
    'common',struct('theta0_deg',1.5,'rod0',0,'yaw_rate0',0), ...
    'duration',20,'validation_duration',20));
```

Selecting one controller returns one gain heatmap and one before/after figure;
it does not scan or modify the other controller.

Latest current-state FF scan: theta0=1.5 deg and phi_dot0=V only; every other
initial state is zero. Only state_ff was scanned (3025 points, +/-30%, 20 s).
Validated candidate #3024: theta overshoot 3.9584 -> 3.6368 deg, peak lean
5.4584 -> 5.1368 deg, final lean -0.0520 deg. Both scan and production replay
complete 20 s, meet settling criteria and avoid saturation. The new FF gain
is applied to the shared config and plot_state_ff_controller.m. Intersection
gains were not changed. Results: `results/controller_gain_scan_theta_only_ff/`.
Earlier maximum-IC results belong to previous gains/initial conditions.

Nonlinear balancing update: plot_state_ff_controller.m now exposes
`equilibrium_model='nonlinear'`, `force_reference='state'` and
`rod_reference='fixed'`. Force and rod choices are independent. Nonlinear FF
uses actual theta, Omega=sigma3/cos(theta), and actual rod position; the
current rod reference is the exact small-root equilibrium branch. The fixed
reference is also recalculated from the nonlinear equilibrium. Existing
gains are retained, not rescanned. The nonlinear default completes 20 s
at theta0=1.5 and 3 deg; state-dependent rod reference with these gains
hits the rod stop (about 0.698 s at 1.5 deg). It needs a new feedback design.
The intersection controller already uses nonlinear force/rod equilibrium
references and is unchanged. Historical linear-reference scans must pass
`equilibrium_model='linear'` when replayed. Reduced-design pole diagnostics
are labeled as such; they are not full nonlinear target Jacobian poles.

`studies/plot_linear_vs_nonlinear_ff.m` overlays the previous linear-reference
current-state FF and the new nonlinear current-state FF. Both run in the same
full nonlinear plant, with identical initial conditions, gains and limits.
Edit theta0_deg, duration and rod_reference at the top. Defaults: theta0=3 deg,
20 s, fixed rod reference, all ICs zero except theta and phi_dot. Two figures
show the overlaid state-space trajectories and full state/input histories;
red dashed = linear-reference FF, blue solid = nonlinear FF. The console
reports peak/final lean and maximum theta difference. No files are saved.

`studies/plot_current_rod_ff_controller.m` is an isolated trial of nonlinear
current-state force FF AND a current-state equilibrium rod reference. It
redesigns the four gains using `analysis/feedforward/balance_current_rod_design.m`.
The design uses z=[sigma1;sigma_r;r-R(theta,Omega);eta*(theta-theta_e)] and
includes the current-state force FF in the linearized plant. No fixed-target
gain is reused. Edit theta0_deg, Q_error and rho_force at the top. Other ICs
are zero except phi_dot=V; duration is 20 s. It displays two figures and saves
no files. The original fixed-rod scripts and shared tuned gains are unchanged.

At Q_error=[2 2 20 20], rho_force=0.1, theta0=+/-1.5 deg completes 20 s,
with peak lean about 5.946 deg and final lean near zero. Theta0=3 deg also
completes 20 s, peaking near 13.05 deg. Peak rod displacement is about
0.0691 m / 0.1602 m respectively, under the configured 0.4 m simulation limit.
This demonstrates feasibility with redesigned gains; it does not establish
hardware-stroke feasibility or minimum overshoot. The LQR poles are for the
reduced straight-rolling error model, not a nonlinear ROA guarantee.

`studies/plot_fixed_vs_current_rod_ff.m` overlays nonlinear current-state
force FF with fixed-target versus current-state equilibrium rod references.
Defaults: theta0=1.5 deg, rod0=0, 20 s, and two figures (state space and state
histories). Red = fixed rod; blue = current rod; dotted rod traces show each
reference. `gain_mode='separate'` uses the tuned fixed-rod gain and the redesigned
current-rod LQR. Set `gain_mode='shared_fixed'` to isolate the rod-reference
change with identical gains; the current-rod run may stop early at a limit.
The console reports peaks, final lean, duration and gains. No files are saved.

`studies/plot_current_rod_rate_ff.m` compares nonlinear current-state force
FF + current rod reference with the proposed velocity-error feedback:
`-ell2*(dot(r)-dot(r_des))`, where `dot(r)=sigma_r+R*sigma1`.
The analytic derivative of the nonlinear equilibrium rod reference is
combined with the nonlinear reduced yaw equation (gamma=0, phi_dot=V).
This reduced derivative is approximate during full-plant longitudinal/body
transients and introduces no algebraic force loop. Both four-gain controllers
are designed separately; edit Q_error/rho_force and Q_rate_error/rho_rate_force
at the top. Defaults: theta0=1.5 deg, all other ICs zero except phi_dot,
20 s, force_limit=Inf, rod stop 0.4 m. Only two comparison figures are drawn;
the velocity panel shows physical rod velocity and the new desired velocity.
No files are saved automatically. With the default LQR weights, lean peaks
are about 5.946 vs 6.084 deg and peak forces 13.598 vs 13.571 N; this trial
does not demonstrate an overshoot or attraction-region improvement.

`studies/plot_theta_cubic_ff.m` keeps the linear theta feedback and adds
`-eta*ell4*theta_cubic_gain*(theta-theta_e)^3`. It compares against zero cubic
coefficient with identical gains, ICs and nonlinear references. Defaults:
current-rod reference-rate tracking enabled, theta0=1.5 deg, 20 s, unlimited
force. Set track_rod_reference_rate=false to use the original current-rod
controller. `cubic_strength=-0.25` gives an opposite-sign cubic contribution equal to
25% of the linear theta contribution at `theta_scale_deg=5`; radians are used
internally. Positive and negative strengths are both supported.
Two figures show state-space and state/input overlays; no files are saved.
The earlier positive-strength (+0.25) trial gave peaks of theta 6.084 vs
6.326 deg and force 13.571 vs 13.605 N. The added
cubic term leaves the origin linearization unchanged but does not improve
overshoot in that positive-strength trial. Existing scripts retain zero cubic coefficient.
With the current negative-strength default (-0.25), the 1.5-deg IC completes
20 s: peak lean decreases from 6.084 to 5.884 deg, peak force from 13.571 to
13.537 N, and peak rod displacement from 0.07237 to 0.06794 m.

`studies/tune_theta_cubic_ff.m` tunes only the signed cubic coefficient with
all linear gains fixed. It uses a coarse grid, a local fine grid, then tighter
20-s validation of the top candidates. The objective is absolute lean excursion
beyond the initial lean-error magnitude. Candidates that stop early or fail the
last-2-s lean/shape-rate settling checks are excluded. Defaults match the cubic
comparison: theta0=1.5 deg, r0=0, current force/rod/rate references, F unlimited.
Edit theta0_deg, strength_grid, refine_points and the settling tolerances at the
top. Results are in comparison.scan_table and comparison.best. Two figures
show the state-space/scan and before/after full state/input histories; no files
are saved automatically. A best result on the grid boundary is flagged.
Validated default scan result: signed strength about -1.020572917
(theta_cubic_gain=-134.0137301 rad^-2), versus baseline strength -0.25.
Peak lean decreases 5.8843 -> 5.4222 deg and peak force 13.537 -> 13.432 N.
The nearby -1.03125 candidate hits a stop limit; increasing negative cubic
strength is not uniformly beneficial. This script does not overwrite the
coefficient in the standalone comparison controller.

`studies/scan_current_rod_rate_recovery.m` compares the recoverable lean-IC
slice for current FF + current rod, with/without the desired rod-rate term.
All ICs are zero except theta and phi_dot, both signs are scanned, and the
cubic coefficient is zero. Gains are redesigned separately with each error
map; limits, speed and 20-s recovery criteria are identical. Defaults: F is
unlimited, rod stop 0.4 m, lean/body stops 45 deg. Coarse scanning is followed
by strict endpoint checks and bisection to a bracket width <=0.005 deg.
A recovered trial must complete 20 s, remain within 0.1 deg of zero over
the last 2 s, have tail lean span <=0.05 deg and final shape-rate norm <=0.01.
Results are in recovery.boundaries and recovery.records. Exactly two figures
compare the controllers at a common positive initial lean near the observed
boundaries. No files are saved automatically. This is a simulation IC slice,
not a proof of the complete nonlinear ROA or a hardware recovery bound.
Default result (both signs symmetric): original controller recovers at
|theta0|=4.109375 deg and fails at 4.11328125 deg; reference-rate controller
recovers at 4.00390625 deg and fails at 4.0078125 deg. Failed endpoints hit the
rod limit. At the common IC theta0=4.056640625 deg, the original recovers,
whereas the reference-rate controller reaches the rod stop near t=0.373 s.
The proposed term does not enlarge this recoverable IC slice for these gains.

`studies/plot_current_rod_recovery_boundary.m` generates exactly two separate
state/input-history figures for the simple current FF + current rod controller.
Default theta0 values 4.109375 / 4.11328125 deg bracket the previously measured
recovery boundary. The former recovers within 20 s; the latter reaches the
0.4 m rod stop at about 4.0754 s. Only theta and phi_dot are initially nonzero;
F is unlimited, reference-rate tracking and cubic feedback are both disabled.
Each figure uses its own initial invariant value and nominal target. No files
are saved automatically. A stop-limit failure is distinguished from a claim
of divergence of the unlimited-stroke mathematical model.

The insertable LaTeX `latex/Full_Unicycle_Model__Formula_Summary/nonlinearSigma3.tex`
(at repository root) gives the closed nonlinear sigma3 equation for gamma=0,
fixed phi_dot, its variable-speed extension, and an exact full-plant expression
from mass-matrix elimination. `tests/test_nonlinear_sigma3_equation.m` checks
both forms against the MATLAB dynamics; no existing model equations are changed.

Current export settings for `plot_current_rod_recovery_boundary.m`: ICs
4.1 and 4.2 deg, rod_stop=Inf and force_limit=Inf. Each IC exports state-space
PNG + FIG and state-history PNG only, by default, to
`results/current_rod_recovery_4p1_4p2`. No state-history FIG is exported.
The 4.1-deg case recovers; the 4.2-deg case reaches the 45-deg lean stop near
2.6985 s when the rod stop is disabled.

`studies/plot_current_rod_unstable_extended.m` continues the simple controller's
4.2-deg IC past the former 45-deg stop. Force/rod limits remain disabled and
all gains and initial conditions match the previous trial. Lean/body angle
stops are raised to 89 deg; the lean stop avoids the theta=+/-90 coordinate
singularity. With a requested 20-s horizon, it actually reaches theta=89 deg
at about 6.089 s, after large oscillations, and stops without recovery.
A dashed line marks the previous 45-deg cutoff on theta/force histories.
It exports state-space PNG + FIG and state-history PNG to
`results/current_rod_4p2_extended`. These are mathematical-model simulations,
not a ground-impact simulation after falling.

`studies/run_invariant_comparison.m` is the single entry for the nonlinear
invariant work. It replaces the earlier candidate-comparison, midpoint,
residual, surface and validation scripts. From the repository root:

```matlab
run('MATLAB/Full/studies/run_invariant_comparison.m')
```

The settings at the top select ICs, horizons, velocity, controller weights,
plots and validation. Defaults reuse the original full-plant trajectories
for 4.1/4.2-deg ICs with 20-s requested horizons and 89-deg lean/body guards.
The original current-state force FF/current rod-reference controller is used;
force and rod limits are disabled. Backward integration uses the unchanged
closed loop. Actual stop times are recorded; backward divergence is not proof
of a past equilibrium or a region-of-attraction boundary.

The script compares the linear, baseline nonlinear, theta rearrangement, rod,
fixed midpoint and constant three-form combinations.
Cubic and state-dependent empirical corrections are excluded. By default,
`options.tune_weights=false` uses the fixed `options.weights` constants
[0.746066041172,-0.177218777588,0.431152736416], with no fitting or extra
training simulations. Both combination labels use these constants in fixed
mode. Set `options.tune_weights=true` to refit for this run: the single-IC fit
uses `options.training_theta_deg`, and the common fit uses
`options.common_training_theta_deg`, over `options.fit_duration`. Fits minimize
time-weighted RMS drift; the original weights sum to one and may be negative.
Tuning never edits the constants in the script. To persist a new common fit,
copy `report.fit.common_weights` into `options.weights`. The mode is recorded
in `report.fit.tuned`. Default comparison plots include linear, baseline,
theta, rod, midpoint and the common combination.
Time-weighted metrics cover the accepted run, first 4 s and before the first
exit from |theta| <= 20 deg. Actual residuals use the full-model chain rule.
The midpoint decomposition includes full-model mismatch. All candidate functions
use fixed nominal V; the actual phi_dot=sigma2-sigma3*tan(theta) and
v=R*phi_dot are plotted separately in the third comparison row.
The derivation assumes constant phi_dot and gamma=gamma_dot=0; these are
not imposed as constraints on the full-plant simulations.

Fourteen optional one-factor-at-a-time conditions check initial lean/rates,
speed and feedback scales. Speed changes use the same LQR design recipe.
Physical rod velocity is initialized through sigma_r=rod_dot-R*theta_dot.
Trajectories shared by fitting, comparisons and validation are computed once.
All results remain available in `report` (metrics, runs, fits and figures).

Five figures display by default: the forward drift/residual/speed comparison,
and one 3D state-space plus one state-history figure per initial condition.
Yellow surfaces use the common three-form combination. Nothing saves
automatically. Fourteen-case validation is disabled by default; enable
`options.run_validation` when needed. Plot switches are grouped at the top:
`plot_comparison` (drift/residual/speed), `plot_state_space` (3D), and
`plot_state_history` (state curves versus time) are independent. Disable all
three for numerical results without those figures. Other plots are controlled by
`options.plot_backward` and `options.plot_decomposition`;
`options.surface_method` selects the yellow level surface. Optional
`invariant_options` overrides support repeatable calls without editing defaults.
The stand-alone backward-only and forward-endpoint retracing studies remain
separate because they address different numerical questions.

`studies/plot_current_rod_backward.m` is the standalone BACKWARD-ONLY entry
point, using the same simple controller, gains, 4.1/4.2-deg ICs, and full plant.
The ODE time interval is [0,-backward_duration]. Initial rates/forces/gains are
not negated. Each IC has a separate state-space figure with the Eq.12.10
surface, and a state-history figure using its actual negative-time range.
This avoids squeezing the ~0.12-s backward branch against a 20-s forward run.
State-space PNG+FIG and state-history PNG export by default to
results/current_rod_backward. Same 89-deg lean/body and inertia-conditioning
stops apply; actual stop reason/time are recorded in backward_study.metrics.

`studies/run_variable_speed_invariants.m` is a separate, no-tuning study of
three speed-corrected rearrangements and their fixed linear combination.
It reuses the previous weights [0.746066041172,-0.177218777588,0.431152736416] without
refitting, on unchanged full-plant 4.1/4.2-degree trajectories. Settings and
`variable_speed_options` overrides are at the top; output is
`variable_speed_report`. All ICs except lean and wheel speed are zero.
It reconstructs V=phi_dot=sigma2-sigma3*tan(theta) and its analytic derivative,
then substitutes sigma3_tilde=sigma3-R*mr*r*(V-V0)/D into each rearrangement.
Full-model derivatives use the complete chain rule, including Vdot.
The reduced Vdot cancellation still assumes gamma=gamma_dot=0; no exact
full-plant conservation is asserted. A near-zero D invalidates the candidate.
Five figures display: drift/residual/V/Vdot comparison, and four-panel 3D
plus state histories for each IC. The four 3D yellow surfaces are explicitly
V=V0 slices of four-variable candidate level sets. Actual V varies, so these
are not unique three-dimensional invariant surfaces. No files auto-save.

`studies/tune_variable_speed_invariants.m` enables optional tuning of only the
three constant combination weights, preserving sum(weights)=1. It minimizes
equal-case time-weighted RMS level drift over the first 4 s of both displayed
ICs (4.1/4.2 deg), with no sign constraints. The two cases are training data,
not independent validation. The same full-plant/controller simulations are
reused for before/after evaluation. The comparison adds the previous fixed
combination as a dashed curve; four-panel 3D plots use the tuned combination.
Weights, training window and matrix conditioning are in variable_speed_report.fit.
The original run_variable_speed_invariants entry still defaults to no tuning.

`studies/compare_tuned_invariant_forms.m` compares NESTED three- and four-term
fits on identical full-plant trajectories and the same fitting window.
The original I_sigma/I_theta/I_r functions are unchanged. The fourth term is
C=-R*mr*r*cos(theta)*(Vactual-V0)/c, with an independent coefficient kV.
The original three weights sum to one; setting kV=0 recovers the three-term
family exactly. Equal-case time-weighted RMS drift is minimized by linear
least squares, and a non-increasing joint training objective is asserted.
Individual IC errors or residual RMS need not decrease because only the
joint drift objective is minimized. This replaces the earlier non-nested
comparison of two different three-function bases.
Compatible `variable_speed_report` trajectories are reused; otherwise the
script simulates once without intermediate figures. One figure displays
level drift, actual residual and V; the linear approximation
I_L=sigma3+kappa*theta (fixed nominal V0) is included as a dotted reference
in both the drift and residual panels; no files auto-save. Results are in
`tuned_invariant_comparison` (original_fit and four_term_fit). Options may be
overridden with `tuned_invariant_compare_options`. Both ICs enter fitting.

The shared `rearranged_invariant_forms.m` now uses the integral theta form
(mu*sigma3 + integral(mu*q)), matching the latest LaTeX. Its derivative
includes parameter derivatives with respect to r, as evaluated by
rod_parameter_invariant.m. All active fitting/comparison scripts use this
shared basis; cached simulations may be reused because only state functions
change. Cached evaluations/weights must be recomputed. Latest joint
first-4-s weights for 4.1/4.2 degrees are [0.746066041,-0.177218778,
0.431152736] for three terms, and [0.690061463,-0.032855612,0.342794148]
plus kV=0.354414017 for the independent fourth velocity term.
