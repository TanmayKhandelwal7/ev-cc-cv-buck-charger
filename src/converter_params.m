function params = converter_params()
% CONVERTER_PARAMS Returns electrical, battery, and control parameters for
% a 400 V to 72 V (84 V max), 60 A (5 kW class) Synchronous Buck EV Fast Charger.
%
% Designed for Light Electric Vehicle (LEV) Li-ion packs (20S NMC/LFP class).

%% 1. Converter Electrical Specifications
params.Vin      = 400;          % DC Input bus voltage [V] (PFC / DC fast charger bus)
params.Vbat_nom = 72.0;         % Nominal battery pack voltage [V] (20S Li-ion)
params.Vbat_max = 84.0;         % Max CV charge voltage [V] (20 * 4.2 V)
params.Vbat_min = 60.0;         % Min cut-off voltage [V] (20 * 3.0 V)
params.I_cc     = 60.0;         % Constant-Current (CC) charging target [A] (~4C for 15Ah pack)
params.I_term   = 3.0;          % CV termination current [A] (0.05C / C/20)
params.fsw      = 50e3;         % Switching frequency [Hz]
params.Tsw      = 1 / params.fsw; % Switching period [s]

%% 2. Passive Component Sizing (Analytical Design)
% Worst-case duty cycle at Vbat_max: D_max = Vbat_max / Vin
D_nom = params.Vbat_nom / params.Vin;
ripple_i_ratio = 0.20;          % Target 20% peak-to-peak inductor current ripple
delta_IL_target = ripple_i_ratio * params.I_cc;

% L = Vout * (1 - D) / (fsw * delta_IL)
L_calc = params.Vbat_nom * (1 - D_nom) / (params.fsw * delta_IL_target);
params.L = 100e-6;              % Selected standard inductance [H] (100 uH)
params.R_L = 12e-3;             % Inductor ESR [Ohm]

% Output capacitor sizing for < 0.5% voltage ripple
delta_Vo_target = 0.005 * params.Vbat_nom;
C_calc = delta_IL_target / (8 * params.fsw * delta_Vo_target);
params.C = 100e-6;              % Selected output capacitance [F] (100 uF >= C_calc)
params.R_C = 15e-3;             % Capacitor ESR [Ohm]

params.L_calc = L_calc;
params.C_calc = C_calc;

%% 3. Battery Pack Model (20S, 15 Ah High-Power XFC Cell Pack, 1-RC Thevenin)
params.Q_Ah     = 15.0;         % Pack capacity [Ah]
params.Q_As     = params.Q_Ah * 3600; % Capacity in Coulombs [A*s]
params.R0       = 0.035;        % Pack internal ohmic resistance [Ohm]
params.R1       = 0.015;        % Polarization resistance [Ohm]
params.C1       = 1500;         % Polarization capacitance [F] (tau = 22.5 s)

% Thermal model (Lumped first-order thermal network)
params.C_th     = 1800;         % Pack thermal capacitance [J/K]
params.R_th     = 0.25;         % Pack-to-coolant thermal resistance [K/W] (Active liquid/immersion cooling)
params.T_amb    = 25.0;         % Ambient / coolant temperature [degC]

%% 4. Digital Control Sampling
params.fs_ctrl  = 50e3;         % Control loop sampling frequency [Hz]
params.Ts_ctrl  = 1 / params.fs_ctrl;

end
