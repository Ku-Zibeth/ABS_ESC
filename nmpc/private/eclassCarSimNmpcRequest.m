function [request,warm,status,detail,active,proposal] = eclassCarSimNmpcRequest( ...
    state,front,road,p,opt,wheelOptions,warm,baseline,active,record)
%ECLASSCARSIMNMPCREQUEST Apply the existing corridor trigger to one NMPC solve.
proposal = NaN;
detail = [];
if ~isempty(wheelOptions) && ~active
    [request,next,status,detail] = eclassNmpcMove(state,front,road,p,wheelOptions,warm,baseline);
    proposal = detail.prediction.minimumClearance(1);
    if isfinite(proposal) && proposal>opt.corridorTrigger
        warm = next;
        return
    end
    active = true;
    warm = detail.sequence(:);
end
if record
    [request,warm,status,detail] = eclassNmpcMove(state,front,road,p,opt,warm,baseline);
else
    [request,warm,status] = eclassNmpcMove(state,front,road,p,opt,warm,baseline);
end
end
