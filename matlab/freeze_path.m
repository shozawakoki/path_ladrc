function freeze_path(dest,dirs,selected,source)
% Select one reviewed trace before running automatic trials.
assert(~isfile(dest) && numel(dirs)>=2 && ismember(string(source),["ekf","gps"]));
assert(numel(unique(string(dirs)))==numel(dirs));
figure; hold on
for j=1:numel(dirs)
    d=dirs{j};
    m=jsondecode(fileread(fullfile(d,'meta.json')));
    st=jsondecode(fileread(fullfile(d,'status.json')));
    c=m.cfg;
    assert(st.complete && strcmp(c.mode,'manual') && ~strcmp(c.condition,'payload'));
    key=path_key(c,source);
    if j==1, ref.key=key; else, assert(isequal(ref.key,key)); end
    a=readtable(fullfile(d,[char(source) '.csv']));
    k=1+strcmp(source,'gps');
    assert(height(a)>1 && all(a.gap(2:end)>0 & a.gap(2:end)<=c.ages(k)));
    P=[a.x a.y];
    assert(all(isfinite(P),'all') && any(vecnorm(diff(P),2,2)>0));
    plot(P(:,1),P(:,2),'DisplayName',sprintf('%d',j));
    if j==selected, ref.P=P; end
end
axis equal; grid on; legend show; xlabel('x [m]'); ylabel('y [m]');
if selected==0, return; end
assert(isfield(ref,'P') && endsWith(dest,'.mat'));
ref.source=char(source); ref.files=dirs; ref.selected=selected;
save(dest,'ref');
end
