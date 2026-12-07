function cases = eclassMlpDaggerCases()
%ECLASSMLPDAGGERCASES Fix off-grid collection and evaluation pairs before training.
collect = [20 46; 20 54; 20 58; 22 47; 22 55; 23 51; 24 44; 24 58; 26 49; 27 54; ...
    20 83; 20 87; 20 94; 20 97; 22 85; 22 92; 22 98; 24 88; 24 96; 27 93; 28 86; 28 99; ...
    25 20; 27 22; 32 20; 33 23; 36 20; 38 22; 37 26; 41 24];
test = [20 49; 21 93; 20 99; 23 57; 31 21; 35 22; 29 95; 43 24];
pairs = [collect;test];
split = [repmat("Collect",size(collect,1),1);repmat("IndependentTest",size(test,1),1)];
assert(size(unique(pairs,'rows'),1)==numel(split) && ~any(all(mod(pairs,10)==0,2)), ...
    'Coaching and evaluation pairs must be distinct and off the original grid.');
id = compose("muL_%03d_muR_%03d_v_050",pairs(:,1),pairs(:,2));
cases = table(id,pairs(:,1)/100,pairs(:,2)/100,split,'VariableNames',{'Case','MuLeft','MuRight','Split'});
end
