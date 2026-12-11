function threshold = eclassLowSpeedGuardCalibration(road,nominal,requested,scaleWithGrip)
%ECLASSLOWSPEEDGUARDCALIBRATION Blend the low-speed guard by available grip.
threshold = requested;
if ~scaleWithGrip, return; end
peakGrip = max(road.muLeft,road.muRight);
if peakGrip<=0.20
    threshold = nominal;
elseif peakGrip<0.80
    fraction = (peakGrip-0.20)/(0.80-0.20);
    threshold = nominal+fraction*(requested-nominal);
end
end
