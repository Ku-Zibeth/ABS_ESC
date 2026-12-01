function edge = eclassCorridorEdge(state, p)
%ECLASSCORRIDOREDGE Maximum absolute lateral extent of the body envelope.
heading = state(10, :);
edge = abs(state(9, :)) + p.bodyHalfLength .* abs(sin(heading)) + ...
    (p.bodyWidth/2) .* abs(cos(heading));
end
