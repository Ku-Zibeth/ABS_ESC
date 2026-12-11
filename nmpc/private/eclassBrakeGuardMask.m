function guard = eclassBrakeGuardMask(slip,wheelSpeed,p)
%ECLASSBRAKEGUARDMASK Use the same slip guard in prediction and execution.
threshold = p.absGuardSlip;
if isfield(p,'lowSpeedGuardSlip')
    start = 12;
    if isfield(p,'lowSpeedGuardStart_kmh'), start = p.lowSpeedGuardStart_kmh; end
    blend = min(max((start-3.6*wheelSpeed)/(start-6),0),1);
    threshold = threshold-(threshold-p.lowSpeedGuardSlip).*blend;
end
guard = slip>threshold & wheelSpeed>p.absMinSpeed;
end
