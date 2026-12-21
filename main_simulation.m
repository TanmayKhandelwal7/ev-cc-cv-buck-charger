%% MAIN_SIMULATION.m
% Closed-Loop CC-CV Synchronous Buck DC-DC Converter for EV Fast Charging
% Runs all design, control, time-domain, switching-level, and loss modules.

clear; clc; close all;

root_dir    = fileparts(mfilename('fullpath'));
src_dir     = fullfile(root_dir, 'src');
results_dir = fullfile(root_dir, 'results');
addpath(src_dir);
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

fprintf('=================================================================\n');
fprintf('  EV FAST CHARGER: 400V -> 72V (84V Max), 60A CC-CV BUCK CONVERTER\n');
fprintf('=================================================================\n\n');

%% 1. Load System Parameters & Passive Sizing
params = converter_params();
fprintf('[1] Passive Component Sizing (fsw = %.1f kHz):\n', params.fsw/1e3);
fprintf('    Calculated L_min = %.2f uH  -> Selected L = %.1f uH\n', ...
    params.L_calc*1e6, params.L*1e6);
fprintf('    Calculated C_min = %.2f uF  -> Selected C = %.1f uF\n\n', ...
    params.C_calc*1e6, params.C*1e6);

%% 2. Laplace & Z-Domain Control Design
ctrl = design_controller(params, results_dir);
fprintf('[2] Control Design (Laplace s-domain & Tustin Z-domain):\n');
fprintf('    CC Current Loop: Kp_i = %.5f, Ki_i = %.2f | fc = %.1f Hz, PM = %.1f deg\n', ...
    ctrl.Kp_i, ctrl.Ki_i, ctrl.fc_actual_i, ctrl.PM_i);
fprintf('    CV Voltage Loop: Kp_v = %.5f, Ki_v = %.2f | fc = %.1f Hz, PM = %.1f deg\n', ...
    ctrl.Kp_v, ctrl.Ki_v, ctrl.fc_actual_v, ctrl.PM_v);
fprintf('    Z-domain CC PI : b0 = %.6f, b1 = %.6f (Ts = %.1f us)\n\n', ...
    ctrl.b0_i, ctrl.b1_i, params.Ts_ctrl*1e6);

%% 3. Full CC-CV Charging Cycle Simulation
sim_out = simulate_cc_cv_charging(params, results_dir);
fprintf('[3] CC-CV Charging Cycle (20%% -> ~99%% SOC):\n');
fprintf('    CC -> CV Transition Time : %.2f min\n', sim_out.t_cc_to_cv_min);
fprintf('    Total Charge Time        : %.2f min\n', sim_out.t_total_min);
fprintf('    Peak Pack Temperature    : %.2f degC (Ambient: %.1f degC)\n\n', ...
    sim_out.T_max, params.T_amb);

%% 4. 50 kHz Switching-Level Ripple Verification
rip_out = simulate_switching_ripple(params, ctrl, results_dir);
fprintf('[4] 50 kHz Switching Ripple Verification (Steady-State CC = 60 A):\n');
fprintf('    Inductor Current Ripple  : %.2f A (Analytical: %.2f A)\n', ...
    rip_out.delta_IL_sim, rip_out.delta_IL_ana);
fprintf('    Output Voltage Ripple    : %.3f V (Analytical: %.3f V)\n\n', ...
    rip_out.delta_Vo_sim, rip_out.delta_Vo_ana);

%% 5. Semiconductor Switch Loss Comparison
loss_out = switch_loss_comparison(params, results_dir);
fprintf('[5] Switch Trade-Off @ 4.5 kW, 50 kHz:\n');
for i = 1:numel(loss_out.devices)
    fprintf('    %-14s | P_cond = %6.1f W | P_sw = %6.1f W | Eff = %.2f%%\n', ...
        loss_out.devices{i}, loss_out.P_cond(i), loss_out.P_sw(i), loss_out.eff_pct(i));
end
fprintf('    SCR/Thyristor  | Unsuitable for 50 kHz PWM (tq ~ 20-50 us > Tsw = 20 us)\n\n');

fprintf('All plots saved to: %s\n', results_dir);
fprintf('=================================================================\n');
