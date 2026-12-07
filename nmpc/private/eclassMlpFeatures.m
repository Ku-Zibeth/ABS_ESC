function features = eclassMlpFeatures(state,front,road)
%ECLASSMLPFEATURES Pack the pre-command state and scenario inputs in SI units.
n = size(state,2);
features = [state([1:7,9:15],:);repmat([front;road.muLeft;road.muRight],1,n)];
end
