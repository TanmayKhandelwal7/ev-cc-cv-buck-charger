function loss_out = switch_loss_comparison(params, results_dir)
% SWITCH_LOSS_COMPARISON Compares semiconductor power losses, converter
% efficiency, and thermal stress across SiC MOSFET, Si MOSFET, Si IGBT, and
% explains why SCR/Thyristor is unsuitable for 50 kHz PWM buck conversion.
%
% Operating point: Vin = 400 V, Vo = 75 V (D = 0.1875), Io = 60 A, fsw = 50 kHz.

Vin = params.Vin;
Io  = params.I_cc;
Vo  = 75.0;
Pout = Vo * Io;                 % 4.5 kW
D   = Vo / Vin;
fsw = params.fsw;

% Inductor copper loss (shared baseline)
P_ind = (Io^2) * params.R_L;

% Device Parameters (650 V / 80-100 A class devices)
devices = {'SiC MOSFET', 'Si SJ-MOSFET', 'Si IGBT'};

% 1. SiC MOSFET (e.g., C3M0025065K): Rds_on = 25 mOhm, Esw = 0.45 mJ @ 400V/60A
%    Synchronous buck uses 2 MOSFETs (High-side conducts D, Low-side conducts 1-D)
Rds_SiC = 0.025;
Esw_SiC = 0.45e-3;
P_cond_SiC = (Io^2) * Rds_SiC * (D + (1 - D)); % Total conduction in HS + LS
P_sw_SiC   = Esw_SiC * fsw;

% 2. Si Superjunction MOSFET: Rds_on = 45 mOhm, Esw = 1.25 mJ (higher Qrr & Coss)
Rds_Si = 0.045;
Esw_Si = 1.25e-3;
P_cond_Si = (Io^2) * Rds_Si * (D + (1 - D));
P_sw_Si   = Esw_Si * fsw;

% 3. Si IGBT + Freewheeling Diode: Vce_sat = 1.65 V, Vf_diode = 1.3 V, Esw = 2.80 mJ (tail current)
Vce_IGBT = 1.65;
Vf_diode = 1.30;
Esw_IGBT = 2.80e-3;
P_cond_IGBT = (Vce_IGBT * Io * D) + (Vf_diode * Io * (1 - D));
P_sw_IGBT   = Esw_IGBT * fsw;

P_cond = [P_cond_SiC, P_cond_Si, P_cond_IGBT];
P_sw   = [P_sw_SiC,   P_sw_Si,   P_sw_IGBT];
P_tot  = P_cond + P_sw + P_ind;
eff    = (Pout ./ (Pout + P_tot)) * 100;

loss_out.devices = devices;
loss_out.P_cond  = P_cond;
loss_out.P_sw    = P_sw;
loss_out.P_ind   = P_ind;
loss_out.P_tot   = P_tot;
loss_out.eff_pct = eff;

%% Plot Switch Loss & Efficiency Comparison
if nargin >= 2 && ~isempty(results_dir)
    if ~exist(results_dir, 'dir'), mkdir(results_dir); end
    fig = figure('Visible', 'off', 'Position', [100, 100, 950, 480]);

    subplot(1, 2, 1);
    bar_data = [P_cond(:), P_sw(:), repmat(P_ind, 3, 1)];
    b = bar(bar_data, 'stacked');
    b(1).FaceColor = [0.20 0.55 0.85];
    b(2).FaceColor = [0.90 0.35 0.25];
    b(3).FaceColor = [0.55 0.55 0.55];
    set(gca, 'XTickLabel', devices);
    ylabel('Power Loss [W]');
    title('Loss Breakdown @ 4.5 kW, 50 kHz');
    legend('Conduction Loss', 'Switching Loss', 'Inductor ESR Loss', 'Location', 'northwest');
    grid on;

    subplot(1, 2, 2);
    b2 = bar(eff, 0.55, 'FaceColor', [0.15 0.68 0.40]);
    set(gca, 'XTickLabel', devices);
    ylim([90 100]);
    ylabel('Efficiency [%]');
    title('Converter Efficiency Comparison');
    grid on;
    for i = 1:3
        text(i, eff(i) + 0.25, sprintf('%.2f%%', eff(i)), ...
            'HorizontalAlignment', 'center', 'FontWeight', 'bold');
    end
    b2.EdgeColor = 'none';

    sgtitle('Semiconductor Switch Selection Trade-Off (400 V \rightarrow 75 V, 60 A, 50 kHz)', ...
        'FontWeight', 'bold');
    saveas(fig, fullfile(results_dir, 'switch_loss_comparison.png'));
    close(fig);
end

end
