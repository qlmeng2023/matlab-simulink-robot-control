function [q_cmd, tau_cmd, operation_mode_cmd, cst_state] = ControlLawStep( ...
        q_ref, dq_ref, ddq_ref, q_real, dq_real, ddq_real, tau_real, ...
        run_mode, operation_mode, controller_enable, apply_sequence, ...
        cst_selection, mode_real, gravity_tau, gravity_valid, ...
        cst_parameters, cst_settings, Ts)
%CONTROLLAWSTEP CSP/impedance, measured-torque takeover and Safety.
%#codegen
% Numeric rows: [Kp Kd physicalTorqueLimit torqueRate impedanceTorqueLimit].
% Settings: [blend time; mode confirmation timeout], seconds.
% State: 0=CSP, 1=await CST, 2=blend, 3=CST, 4=return CSP, 5=rejected.
% Legacy 11-input calls remain CSP-only; CST timing always uses input Ts.
if nargin < 18
    cst_selection = false(size(q_real));
    mode_real = int8(8*ones(size(q_real)));
    gravity_tau = zeros(size(q_real));
    gravity_valid = false;
    cst_parameters = zeros(numel(q_real),5);
    cst_settings = zeros(2,1);
    Ts = 0;
end
persistent armed stopPosition lastApply previousSafety hasExecuted
persistent selected phase tauLast initialTau elapsed blocked
safe = logical(controller_enable);
currentApply = uint32(apply_sequence);
if isempty(armed)
    armed = false;
    stopPosition = q_real;
    lastApply = currentApply;
    previousSafety = safe;
    hasExecuted = false;
end
if isempty(selected)
    selected = false(size(q_real));
    phase = zeros(size(q_real),'uint8');
    tauLast = zeros(size(q_real));
    initialTau = zeros(size(q_real));
    elapsed = zeros(size(q_real));
    blocked = false(size(q_real));
end
applyRequested = currentApply ~= lastApply;
lastApply = currentApply;
requestedCst = int8(operation_mode) == int8(10);
if ~requestedCst && any(selected) && ~applyRequested
    selected(:) = false; armed = false; stopPosition = q_real;
end
configValid = gravity_valid && isfinite(Ts) && Ts > 0 && ...
    all(isfinite(gravity_tau)) && all(isfinite(q_real)) && ...
    all(isfinite(dq_real)) && all(isfinite(tau_real)) && ...
    all(isfinite(cst_settings)) && all(cst_settings > 0);
for k=1:numel(q_real)
    configValid = configValid && all(isfinite(cst_parameters(k,:))) && ...
        cst_parameters(k,1) >= 0 && cst_parameters(k,2) >= 0 && ...
        cst_parameters(k,3) > 0 && cst_parameters(k,4) > 0 && cst_parameters(k,5) > 0;
end
if ~safe
    if previousSafety || armed, stopPosition = q_real; end
    armed = false;
    selected(:) = false;
elseif ~previousSafety
    % Clear never executes a stale or simultaneous Apply.
    armed = false;
    selected(:) = false;
elseif applyRequested
    if ~requestedCst && any(mode_real == int8(10))
        % Do not resume an old/new position trajectory before CSP feedback.
        armed=false; selected(:)=false; stopPosition=q_real;
    elseif requestedCst
        if configValid && any(cst_selection)
            armed = true;
            hasExecuted = true;
            stopPosition = q_real;
            selected = logical(cst_selection);
            for k=1:numel(q_real)
                if mode_real(k) == int8(8), blocked(k) = false; end
            end
        else
            selected(:) = false;
            armed = false;
            stopPosition = q_real;
            for k=1:numel(q_real)
                if cst_selection(k), blocked(k) = true; end
            end
        end
    else
        armed = true;
        hasExecuted = true;
        selected(:) = false;
    end
end
previousSafety = safe;
if safe && ~hasExecuted && ~armed, stopPosition = q_real; end
q_cmd = stopPosition;
if safe && armed && ~requestedCst, q_cmd = q_ref; end
tau_cmd = zeros(size(q_real));
operation_mode_cmd = int8(8*ones(size(q_real)));
cst_state = zeros(size(q_real),'uint8');
for k=1:numel(q_real)
    limit = cst_parameters(k,3);
    owned = safe && armed && requestedCst && selected(k) && ...
        configValid && ~blocked(k);
    if owned && phase(k) == uint8(4)
        if mode_real(k) == int8(8), phase(k) = uint8(0); else, owned = false; end
    end
    if owned && phase(k) == uint8(0)
        if mode_real(k) == int8(8) && abs(tau_real(k)) <= limit
            initialTau(k) = tau_real(k);
            tauLast(k) = tau_real(k);
            elapsed(k) = 0;
            phase(k) = uint8(1);
        else
            blocked(k) = true;
            owned = false;
        end
    end
    if owned
        operation_mode_cmd(k) = int8(10);
        if phase(k) == uint8(1)
            if mode_real(k) == int8(8)
                if abs(tau_real(k)) <= limit
                    initialTau(k)=tau_real(k); tauLast(k)=tau_real(k);
                else
                    blocked(k)=true; owned=false;
                end
            end
            tau_cmd(k) = initialTau(k);
            if mode_real(k) == int8(10)
                phase(k) = uint8(2);
                elapsed(k) = 0;
            else
                elapsed(k) = elapsed(k) + Ts;
                if elapsed(k) >= cst_settings(2)
                    blocked(k) = true;
                    owned = false;
                end
            end
        else
            if mode_real(k) ~= int8(10)
                blocked(k) = true;
                owned = false;
            else
                impedance = cst_parameters(k,1)*(stopPosition(k)-q_real(k)) - ...
                    cst_parameters(k,2)*dq_real(k);
                impedanceLimit = cst_parameters(k,5);
                impedance = min(impedanceLimit,max(-impedanceLimit,impedance));
                target = gravity_tau(k)+impedance;
                target = min(limit,max(-limit,target));
                elapsed(k) = min(cst_settings(1),elapsed(k)+Ts);
                if elapsed(k) >= cst_settings(1)-Ts*1e-6
                    elapsed(k)=cst_settings(1);
                end
                s = elapsed(k)/cst_settings(1);
                alpha = s*s*s*(10+s*(-15+6*s));
                desired = (1-alpha)*initialTau(k)+alpha*target;
                delta = cst_parameters(k,4)*Ts;
                tau_cmd(k) = min(tauLast(k)+delta,max(tauLast(k)-delta,desired));
                tau_cmd(k) = min(limit,max(-limit,tau_cmd(k)));
                if s >= 1, phase(k) = uint8(3); end
            end
        end
    end
    if ~owned
        operation_mode_cmd(k) = int8(8);
        if mode_real(k) == int8(10)
            % Preserve bounded support torque until the drive confirms CSP.
            if phase(k) == uint8(0), tauLast(k) = tau_real(k); end
            if limit > 0 && isfinite(tauLast(k))
                tau_cmd(k) = min(limit,max(-limit,tauLast(k)));
            end
            phase(k) = uint8(4);
        else
            tau_cmd(k) = 0;
            phase(k) = uint8(0);
        end
    end
    tauLast(k) = tau_cmd(k);
    cst_state(k) = phase(k);
    if blocked(k) && phase(k) == uint8(0), cst_state(k) = uint8(5); end
end
unused = sum(dq_ref)+sum(ddq_ref)+sum(ddq_real)+double(run_mode); %#ok<NASGU>
end
