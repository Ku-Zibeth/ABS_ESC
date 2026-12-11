function reserve = eclassRiskCorridorReserve(opt,clearance)
%ECLASSRISKCORRIDORRESERVE Increase the reserve as the vehicle approaches the boundary.
band = opt.corridorReserveRiskBand_m;
blend = min(max((band(1)-clearance)/(band(1)-band(2)),0),1);
reserve = opt.corridorReserve+(opt.corridorReserveRiskCap_m-opt.corridorReserve).*blend;
end
