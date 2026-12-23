function [trials,stats]=summarize_trials(dirs,refs)
assert(numel(dirs)==numel(refs) && numel(unique(string(dirs)))==numel(dirs));
rows=cell(numel(dirs),1);
for i=1:numel(dirs)
    rows{i}=evaluate_trial(dirs{i},refs{i});
end
trials=vertcat(rows{:});
[G,stats]=findgroups(trials(:,{'site','shape','condition','reference'}));
stats.total=splitapply(@numel,trials.trial,G);
stats.reached=splitapply(@sum,double(trials.status=="OK"),G);
stats.aborted=splitapply(@sum,double(trials.status=="ABORT"),G);
stats.DNF=splitapply(@sum,double(trials.status=="DNF"),G);
stats.NA=splitapply(@sum,double(trials.status=="NA"),G);
for k=["Epath","Ev","Eomega","arrival","final"]
    vals=trials.(k);
    n=splitapply(@(x)sum(isfinite(x)),vals,G);
    stats.(k+"_n")=n;
    stats.(k+"_mean")=splitapply(@(x)mean(x,'omitnan'),vals,G);
    sd=splitapply(@(x)std(x,0,'omitnan'),vals,G);
    sd(n<2)=NaN;
    stats.(k+"_sd")=sd;
end
end
