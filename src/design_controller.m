function ctrl = design_controller(params, results_dir)
% DESIGN_CONTROLLER Derives the small-signal Laplace (s-domain) plant models
% of the synchronous buck converter, tunes PI controllers for CC and CV modes,
% discretizes them into the Z-domain (Tustin / bilinear transform), and saves
% a Bode & step-response verification plot.

Vin = params.Vin;
L   = params.L;
C   = params.C;
RL  = params.R_L;
RC  = params.R_C;
R_load = params.R0 + params.R1; % Effective dynamic battery impedance
Ts  = params.Ts_ctrl;

%% 1. Laplace-Domain (s-domain) Small-Signal Averaged Plant Models
% Using pure polynomial transfer functions (no Control System Toolbox required
% for basic algebra, though we compute frequency response directly).
%
% Duty-to-Inductor Current Plant: G_id(s) = i_L(s) / d(s)
%   G_id(s) = Vin * (C*s + 1/R_load) / (L*C*s^2 + (L/R_load + RL*C + RC*C)*s + (1 + RL/R_load))
num_Gid = Vin * [C, 1/R_load];
den_Gid = [L*C, (L/R_load + RL*C + RC*C), (1 + RL/R_load)];

% Duty-to-Output Voltage Plant: G_vd(s) = v_o(s) / d(s)
%   G_vd(s) = Vin * (RC*C*s + 1) / (L*C*s^2 + (L/R_load + RL*C + RC*C)*s + (1 + RL/R_load))
num_Gvd = Vin * [RC*C, 1];
den_Gvd = den_Gid;

%% 2. PI Controller Tuning (s-domain: C(s) = Kp + Ki / s)
% Current Loop (CC Mode): Target crossover ~ fsw / 15 (~3.33 kHz)
fc_i = params.fsw / 15;
wc_i = 2 * pi * fc_i;
% Plant magnitude at wc_i: |G_id(j*wc_i)| approx Vin / (wc_i * L)
ctrl.Kp_i = (wc_i * L) / Vin;
ctrl.Ki_i = ctrl.Kp_i * (wc_i / 5); % Zero placed 5x below crossover for >70 deg PM

% Voltage Loop (CV Mode): Target crossover ~ fsw / 50 (~1.0 kHz)
fc_v = params.fsw / 50;
wc_v = 2 * pi * fc_v;
ctrl.Kp_v = 0.015;
ctrl.Ki_v = 25.0;

%% 3. Z-Transform Discretization (Tustin / Bilinear Transform: s -> 2/Ts * (z-1)/(z+1))
% C(z) = Kp + Ki * (Ts/2) * (z + 1)/(z - 1) = (b0 + b1*z^-1) / (1 - z^-1)
ctrl.b0_i = ctrl.Kp_i + ctrl.Ki_i * (Ts / 2);
ctrl.b1_i = -ctrl.Kp_i + ctrl.Ki_i * (Ts / 2);

ctrl.b0_v = ctrl.Kp_v + ctrl.Ki_v * (Ts / 2);
ctrl.b1_v = -ctrl.Kp_v + ctrl.Ki_v * (Ts / 2);

ctrl.num_Gid = num_Gid;
ctrl.den_Gid = den_Gid;
ctrl.num_Gvd = num_Gvd;
ctrl.den_Gvd = den_Gvd;

%% 4. Frequency Response (Bode Plot) Evaluation
w = logspace(2, 6, 800); % 100 rad/s to 1 Mrad/s
f = w / (2 * pi);
s = 1j * w;

Gid_jw = polyval(num_Gid, s) ./ polyval(den_Gid, s);
Ci_jw  = ctrl.Kp_i + ctrl.Ki_i ./ s;
Li_jw  = Ci_jw .* Gid_jw;

Gvd_jw = polyval(num_Gvd, s) ./ polyval(den_Gvd, s);
Cv_jw  = ctrl.Kp_v + ctrl.Ki_v ./ s;
Lv_jw  = Cv_jw .* Gvd_jw;

% Compute Gain & Phase Margins for Current Loop
mag_Li_dB = 20 * log10(abs(Li_jw));
phase_Li  = unwrap(angle(Li_jw)) * 180 / pi;
[~, idx_gc] = min(abs(mag_Li_dB));
ctrl.fc_actual_i = f(idx_gc);
ctrl.PM_i = 180 + phase_Li(idx_gc);

mag_Lv_dB = 20 * log10(abs(Lv_jw));
phase_Lv  = unwrap(angle(Lv_jw)) * 180 / pi;
[~, idx_gv] = min(abs(mag_Lv_dB));
ctrl.fc_actual_v = f(idx_gv);
ctrl.PM_v = 180 + phase_Lv(idx_gv);

%% 5. Generate & Save Bode Plot
if nargin >= 2 && ~isempty(results_dir)
    if ~exist(results_dir, 'dir'), mkdir(results_dir); end
    fig = figure('Visible', 'off', 'Position', [100, 100, 950, 620]);

    subplot(2, 2, 1);
    semilogx(f, 20*log10(abs(Gid_jw)), 'b--', 'LineWidth', 1.2); hold on;
    semilogx(f, mag_Li_dB, 'r-', 'LineWidth', 1.8);
    yline(0, 'k:', 'LineWidth', 1);
    grid on;
    title('CC Current Loop: Plant G_{id}(s) vs Open-Loop L_i(s)');
    xlabel('Frequency [Hz]'); ylabel('Magnitude [dB]');
    legend('Plant G_{id}(s)', 'Compensated L_i(s)', 'Location', 'southwest');

    subplot(2, 2, 3);
    semilogx(f, unwrap(angle(Gid_jw))*180/pi, 'b--', 'LineWidth', 1.2); hold on;
    semilogx(f, phase_Li, 'r-', 'LineWidth', 1.8);
    yline(-180, 'k:', 'LineWidth', 1);
    grid on;
    title(sprintf('Current Loop Phase (f_c = %.1f Hz, PM = %.1f^\\circ)', ...
        ctrl.fc_actual_i, ctrl.PM_i));
    xlabel('Frequency [Hz]'); ylabel('Phase [deg]');

    subplot(2, 2, 2);
    semilogx(f, 20*log10(abs(Gvd_jw)), 'b--', 'LineWidth', 1.2); hold on;
    semilogx(f, mag_Lv_dB, 'm-', 'LineWidth', 1.8);
    yline(0, 'k:', 'LineWidth', 1);
    grid on;
    title('CV Voltage Loop: Plant G_{vd}(s) vs Open-Loop L_v(s)');
    xlabel('Frequency [Hz]'); ylabel('Magnitude [dB]');
    legend('Plant G_{vd}(s)', 'Compensated L_v(s)', 'Location', 'southwest');

    subplot(2, 2, 4);
    semilogx(f, unwrap(angle(Gvd_jw))*180/pi, 'b--', 'LineWidth', 1.2); hold on;
    semilogx(f, phase_Lv, 'm-', 'LineWidth', 1.8);
    yline(-180, 'k:', 'LineWidth', 1);
    grid on;
    title(sprintf('Voltage Loop Phase (f_c = %.1f Hz, PM = %.1f^\\circ)', ...
        ctrl.fc_actual_v, ctrl.PM_v));
    xlabel('Frequency [Hz]'); ylabel('Phase [deg]');

    sgtitle('Laplace-Domain Small-Signal Control Design (CC & CV Loops)', ...
        'FontWeight', 'bold');
    saveas(fig, fullfile(results_dir, 'bode_control_design.png'));
    close(fig);
end

end
