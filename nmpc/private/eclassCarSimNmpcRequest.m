function [request,warm,status,detail,active,proposal,riskPreview] = eclassCarSimNmpcRequest( ...
    state,front,road,p,opt,wheelOptions,warm,baseline,active,record,previousState)
%ECLASSCARSIMNMPCREQUEST Apply the existing corridor trigger to one NMPC solve.
proposal = NaN;
riskPreview = NaN;
detail = [];
if isfield(opt,'corridorRecovery') && nargin>=11 && ~isempty(previousState)
    [~,clearance] = eclassRectClearance(state,road,p);
    [~,previous] = eclassRectClearance(previousState,road,p);
    rate = (clearance-previous)/(2*opt.sampleTime);
    riskPreview = min(clearance+opt.corridorRecovery.preview_s*min(rate,0));
end
if ~isempty(wheelOptions) && ~active
    [request,next,status,detail] = eclassNmpcMove(state,front,road,p,wheelOptions,warm,baseline);
    proposal = detail.prediction.minimumClearance(1);
    if isfinite(proposal) && proposal>opt.corridorTrigger && ~(riskPreview<=opt.corridorTrigger)
        warm = next;
        return
    end
    active = true;
    warm = detail.sequence(:);
end
if isfield(opt,'corridorReserveRiskCap_m')
    clearance = eclassRectClearance(state,road,p);
    opt.corridorReserve = eclassRiskCorridorReserve(opt,clearance);
end
if record
    [request,warm,status,detail] = eclassNmpcMove(state,front,road,p,opt,warm,baseline);
else
    [request,warm,status] = eclassNmpcMove(state,front,road,p,opt,warm,baseline);
end
end
