function ocv = battery_ocv(soc)
% BATTERY_OCV Piecewise-smooth Open-Circuit Voltage (OCV) vs. SOC for a
% 20S Li-ion (NMC) pack (60 V at 0% SOC to 84 V at 100% SOC).
%
% Inputs:
%   soc - State of Charge in [0, 1]
% Output:
%   ocv - Pack Open-Circuit Voltage [V]

soc_clamped = max(0, min(1, soc));

% Typical 20S NMC OCV-SOC lookup breakpoints
soc_bp = [0.00, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 0.95, 1.00];
ocv_bp = [60.0, 66.0, 68.8, 71.2, 72.6, 73.8, 75.0, 76.4, 78.2, 80.0, 81.8, 82.9, 84.0];

ocv = interp1(soc_bp, ocv_bp, soc_clamped, 'pchip');

end
