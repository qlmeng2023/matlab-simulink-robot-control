function [g_tau, valid] = GravityCompensation(q_real, inertial_parameters)
%GRAVITYCOMPENSATION Placeholder for a verified robot-specific G(q) model.
%#codegen
% q_real follows HardwareConfig.axes: rad (prismatic axes: m).
% Parameters are numeric data loaded once from the configured MAT.
% Return joint-side N*m (prismatic axes: N) in the q_real shape/order.
% Zero is NOT an identified gravity model: valid remains false.
% Replace this computation, validate units/order/base gravity direction,
% then replace MAT parameters and clear inertial_is_placeholder there.
g_tau = zeros(size(q_real));
valid = false;
unused = numel(inertial_parameters)+numel(q_real); %#ok<NASGU>
end
