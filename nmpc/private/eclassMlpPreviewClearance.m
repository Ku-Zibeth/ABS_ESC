function clearance = eclassMlpPreviewClearance(model,state,front,firstRequest,road,p,opt)
%ECLASSMLPPREVIEWCLEARANCE Roll out the same control cadence and low-speed handover.
dt = opt.sampleTime/opt.predictionSubsteps;
clearance = eclassRectClearance(state,road,p);
handedOver = false;
request = firstRequest;
for j = 1:sum(opt.blockLengths)
    if j>1 && ~handedOver
        request = eclassMlpPredict(model,eclassMlpFeatures(state,front,road));
    end
    for k = 1:opt.predictionSubsteps
        if handedOver
            request = eclassBrakeBaseline(state,front,road,p,true);
        end
        state = eclass7DoFStep(state,request,front,road,p,dt,opt.wheelResidualTolerance);
        if any(~isfinite(state))
            clearance = NaN;
            return
        end
        clearance = min(clearance,eclassRectClearance(state,road,p));
        speed = hypot(state(1),state(2));
        if speed<=opt.stopSpeed
            return
        end
        handedOver = handedOver || speed<=opt.lowSpeedHandover;
    end
end
end
