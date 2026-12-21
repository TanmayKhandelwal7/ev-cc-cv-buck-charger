function rip_out = simulate_switching_ripple(params, ctrl, results_dir)
% SIMULATE_SWITCHING_RIPPLE High-resolution 50 kHz PWM switching-level
% simulation of the synchronous buck converter in steady-state CC mode
% (60 A into 75 V pack), verifying inductor current ripple and voltage ripple
% against analytical formulas.

fsw = params.fsw;
Tsw = params.Tsw;
dt  = Tsw / 200;                % 200 samples per switching period (0.1 us)
t_sim = 50 * Tsw;               % 50 switching cycles (1.0 ms)
N = round(t_sim / dt);

% Steady-state operating point (50% SOC: OCV = 75 V)
V_ocv = 75.0;
R_bat = params.R0;              % High-frequency impedance dominated by R0

% States: i_L (inductor current), v_C (output capacitor voltage)
i_L = params.I_cc;
v_C = V_ocv + params.I_cc * R_bat;

% Discrete Z-domain PI state (Current loop)
err_prev = 0;
u_prev   = (v_C + params.I_cc * params.R_L) / params.Vin;
D = u_prev;

t_vec  = zeros(N, 1);
iL_vec = zeros(N, 1);
vo_vec = zeros(N, 1);
pwm_vec = zeros(N, 1);

for k = 1:N
    t = (k - 1) * dt;
    t_in_period = mod(t, Tsw);

    % Sample Z-domain PI controller once per switching period (at t_in_period == 0)
    if mod(k - 1, 200) == 0
        err = params.I_cc - i_L;
        u = u_prev + ctrl.b0_i * err + ctrl.b1_i * err_prev;
        D = max(0.05, min(0.90, u));
        u_prev = D;
        err_prev = err;
    end

    % PWM gate signal (High-side ON when t_in_period < D * Tsw)
    sw = double(t_in_period < D * Tsw);
    v_sw = sw * params.Vin;

    % Output terminal voltage (including capacitor ESR)
    % i_C = i_L - i_bat, and v_o = v_C + i_C * R_C = V_ocv + i_bat * R_bat
    % => i_bat = (v_C + i_L*R_C - V_ocv) / (R_bat + R_C)
    i_bat = (v_C + i_L * params.R_C - V_ocv) / (R_bat + params.R_C);
    i_C   = i_L - i_bat;
    v_o   = v_C + i_C * params.R_C;

    % Store
    t_vec(k)   = t * 1e6;       % in microseconds
    iL_vec(k)  = i_L;
    vo_vec(k)  = v_o;
    pwm_vec(k) = sw;

    % Circuit ODEs (Forward Euler at 0.1 us step)
    di_L = (v_sw - i_L * params.R_L - v_o) / params.L;
    dv_C = i_C / params.C;
    i_L  = i_L + di_L * dt;
    v_C  = v_C + dv_C * dt;
end

% Measure steady-state ripple over the last 10 cycles
idx_ss = round(0.8 * N):N;
rip_out.delta_IL_sim = max(iL_vec(idx_ss)) - min(iL_vec(idx_ss));
rip_out.delta_Vo_sim = max(vo_vec(idx_ss)) - min(vo_vec(idx_ss));

% Analytical predictions
D_ss = (V_ocv + params.I_cc * (R_bat + params.R_L)) / params.Vin;
Vo_ss = V_ocv + params.I_cc * R_bat;
rip_out.delta_IL_ana = Vo_ss * (1 - D_ss) / (fsw * params.L);
rip_out.delta_Vo_ana = rip_out.delta_IL_ana / (8 * fsw * params.C) + ...
                       rip_out.delta_IL_ana * params.R_C;

%% Plot Zoomed Switching Waveforms (Last 5 Cycles = 100 us)
if nargin >= 3 && ~isempty(results_dir)
    if ~exist(results_dir, 'dir'), mkdir(results_dir); end
    idx_zoom = (N - 5*200 + 1):N;
    fig = figure('Visible', 'off', 'Position', [100, 100, 950, 600]);

    subplot(3, 1, 1);
    plot(t_vec(idx_zoom), pwm_vec(idx_zoom) * params.Vin, 'k-', 'LineWidth', 1.4);
    grid on; ylabel('v_{sw} [V]'); ylim([-30 430]);
    title('50 kHz PWM Switching-Node Voltage v_{sw}(t)');

    subplot(3, 1, 2);
    plot(t_vec(idx_zoom), iL_vec(idx_zoom), 'b-', 'LineWidth', 1.6);
    yline(params.I_cc, 'r--', 'I_{ref} = 60 A', 'LineWidth', 1.2);
    grid on; ylabel('i_L [A]');
    title(sprintf('Inductor Current Ripple: \\DeltaI_L = %.2f A (Analytical: %.2f A)', ...
        rip_out.delta_IL_sim, rip_out.delta_IL_ana));

    subplot(3, 1, 3);
    plot(t_vec(idx_zoom), vo_vec(idx_zoom), 'm-', 'LineWidth', 1.6);
    grid on; ylabel('v_o [V]'); xlabel('Time [\mus]');
    title(sprintf('Output Voltage Ripple: \\DeltaV_o = %.3f V (Analytical: %.3f V)', ...
        rip_out.delta_Vo_sim, rip_out.delta_Vo_ana));

    saveas(fig, fullfile(results_dir, 'switching_ripple_zoom.png'));
    close(fig);
end

end
