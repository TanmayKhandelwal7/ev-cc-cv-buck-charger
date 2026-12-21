function sim_out = simulate_cc_cv_charging(params, results_dir)
% SIMULATE_CC_CV_CHARGING Simulates a full 20% -> 100% SOC fast-charging
% cycle using a closed-loop CC-CV Synchronous Buck Converter feeding a
% 20S 15Ah Li-ion (1-RC Thevenin + Thermal) battery pack.

dt = 0.05;                      % Macro time step [s]
t_max = 1800;                   % Max simulation window [s] (30 min)
N_max = round(t_max / dt);

% Pre-allocate arrays
t_vec    = zeros(N_max, 1);
soc_vec  = zeros(N_max, 1);
Vbat_vec = zeros(N_max, 1);
OCV_vec  = zeros(N_max, 1);
Ibat_vec = zeros(N_max, 1);
D_vec    = zeros(N_max, 1);
T_vec    = zeros(N_max, 1);
mode_vec = zeros(N_max, 1);     % 1 = CC, 2 = CV

% Initial states (20% SOC, 25 degC)
soc   = 0.20;
V_rc1 = 0.0;                    % Polarization capacitor voltage [V]
T_pack = params.T_amb;          % Pack temperature [degC]

% Averaged PI state for CC and CV outer-loop reference tracking
% Plant DC gain dI/dD = Vin / (R0 + R_L) ~ 8510 A per unit duty
mode = 1;                       % Start in Constant Current (CC)
int_err_i = 0.0;
int_err_v = 0.0;
Kp_i_macro = 5e-5; Ki_i_macro = 5e-4;
Kp_v_macro = 1e-3; Ki_v_macro = 1e-2;

V_ocv = battery_ocv(soc);
D = (V_ocv + params.I_cc * (params.R0 + params.R_L)) / params.Vin;

k_end = N_max;
for k = 1:N_max
    t = (k - 1) * dt;
    V_ocv = battery_ocv(soc);

    % Effective output voltage from averaged buck model:
    % V_buck_avg = D * Vin - I_bat * R_L
    % Equating V_buck_avg = V_ocv + V_rc1 + I_bat * R0:
    % => I_bat = (D * Vin - V_ocv - V_rc1) / (R0 + R_L)
    I_bat = (D * params.Vin - V_ocv - V_rc1) / (params.R0 + params.R_L);
    I_bat = max(0, I_bat);      % Unidirectional charging current
    V_bat = V_ocv + V_rc1 + I_bat * params.R0;

    % Record step
    t_vec(k)    = t;
    soc_vec(k)  = soc * 100;
    Vbat_vec(k) = V_bat;
    OCV_vec(k)  = V_ocv;
    Ibat_vec(k) = I_bat;
    D_vec(k)    = D;
    T_vec(k)    = T_pack;
    mode_vec(k) = mode;

    % Termination check in CV mode
    if mode == 2 && I_bat <= params.I_term
        k_end = k;
        break;
    end

    % Mode transition: CC -> CV when terminal voltage hits Vbat_max
    if mode == 1 && V_bat >= params.Vbat_max
        mode = 2;
        % Bumpless transfer: initialize CV integrator from current duty
        int_err_v = (D - Kp_v_macro * (params.Vbat_max - V_bat)) / Ki_v_macro;
    end

    % Closed-loop PI Duty Cycle Update (with anti-windup)
    if mode == 1
        err = params.I_cc - I_bat;
        int_err_i = int_err_i + err * dt;
        D_ff = (V_ocv + V_rc1 + params.I_cc * (params.R0 + params.R_L)) / params.Vin;
        D_cmd = D_ff + Kp_i_macro * err + Ki_i_macro * int_err_i;
    else
        err = params.Vbat_max - V_bat;
        int_err_v = int_err_v + err * dt;
        D_cmd = Kp_v_macro * err + Ki_v_macro * int_err_v;
    end

    % Saturate duty cycle [0.05, 0.90]
    D = max(0.05, min(0.90, D_cmd));

    % Update Battery States (Forward Euler)
    soc = soc + (I_bat * dt) / params.Q_As;
    dV_rc1 = (I_bat / params.C1) - (V_rc1 / (params.R1 * params.C1));
    V_rc1 = V_rc1 + dV_rc1 * dt;

    % Thermal update: Q_gen = I^2*R0 + V_rc1^2/R1
    Q_gen = (I_bat^2) * params.R0 + (V_rc1^2) / params.R1;
    dT = (Q_gen - (T_pack - params.T_amb) / params.R_th) / params.C_th;
    T_pack = T_pack + dT * dt;
end

% Trim arrays
sim_out.t_min = t_vec(1:k_end) / 60;
sim_out.soc   = soc_vec(1:k_end);
sim_out.Vbat  = Vbat_vec(1:k_end);
sim_out.OCV   = OCV_vec(1:k_end);
sim_out.Ibat  = Ibat_vec(1:k_end);
sim_out.D     = D_vec(1:k_end);
sim_out.Tpack = T_vec(1:k_end);
sim_out.mode  = mode_vec(1:k_end);

idx_cv = find(sim_out.mode == 2, 1, 'first');
if ~isempty(idx_cv)
    sim_out.t_cc_to_cv_min = sim_out.t_min(idx_cv);
else
    sim_out.t_cc_to_cv_min = NaN;
end
sim_out.t_total_min = sim_out.t_min(end);
sim_out.T_max       = max(sim_out.Tpack);

%% Plot CC-CV Charging Profile
if nargin >= 2 && ~isempty(results_dir)
    if ~exist(results_dir, 'dir'), mkdir(results_dir); end
    fig = figure('Visible', 'off', 'Position', [100, 100, 1000, 700]);

    subplot(3, 1, 1);
    plot(sim_out.t_min, sim_out.Vbat, 'b-', 'LineWidth', 1.8); hold on;
    plot(sim_out.t_min, sim_out.OCV, 'k--', 'LineWidth', 1.2);
    yline(params.Vbat_max, 'r:', 'V_{max} = 84 V', 'LineWidth', 1.2);
    if ~isnan(sim_out.t_cc_to_cv_min)
        xline(sim_out.t_cc_to_cv_min, 'g--', 'CC \rightarrow CV', 'LineWidth', 1.4);
    end
    grid on; ylabel('Voltage [V]');
    title('Closed-Loop CC-CV Fast Charging Profile (20% \rightarrow ~99% SOC)');
    legend('Terminal Voltage V_{bat}', 'Open-Circuit Voltage (OCV)', 'Location', 'southeast');

    subplot(3, 1, 2);
    plot(sim_out.t_min, sim_out.Ibat, 'r-', 'LineWidth', 1.8); hold on;
    if ~isnan(sim_out.t_cc_to_cv_min)
        xline(sim_out.t_cc_to_cv_min, 'g--', 'LineWidth', 1.4);
    end
    grid on; ylabel('Current [A]');
    legend('Charging Current I_{bat} (CC = 60 A)', 'Location', 'northeast');

    subplot(3, 1, 3);
    yyaxis left;
    plot(sim_out.t_min, sim_out.soc, 'm-', 'LineWidth', 1.8);
    ylabel('SOC [%]'); ylim([15 105]);
    yyaxis right;
    plot(sim_out.t_min, sim_out.Tpack, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.6);
    ylabel('Pack Temp [^\circC]');
    grid on; xlabel('Charging Time [minutes]');
    legend('State of Charge (SOC)', 'Pack Temperature (Active Cooling)', 'Location', 'southeast');

    saveas(fig, fullfile(results_dir, 'cc_cv_charging_profile.png'));
    close(fig);
end

end
