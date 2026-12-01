function controller_enable = SafetySupervisorStep(fault_active, clear_sequence)
%SAFETYSUPERVISORSTEP Latch an unsafe condition until an explicit Clear.
%#codegen
% Safety reports permission only. Apply/re-arming and CSP/CST selection are
% Controller responsibilities. Clear cannot override an active detector.

persistent faultLatched lastClearSequence
currentClear = uint32(clear_sequence);
if isempty(faultLatched)
    faultLatched = false;
    lastClearSequence = currentClear;
end
clearRequested = currentClear ~= lastClearSequence;
lastClearSequence = currentClear;

if logical(fault_active)
    faultLatched = true;
elseif clearRequested
    faultLatched = false;
end
controller_enable = ~faultLatched;
end
