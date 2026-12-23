function test_metrics(root)
assert(isequal(path_distance([-1 0; .5 2; 3 0],[0 0;0 0;1 0]),[1;2;2]));
if nargin==0, return; end
for shape=["straight","square","circle"]
    base=fullfile(root,shape,'flat');
    a=dir(fullfile(base,'manual_*')); b=dir(fullfile(base,'auto_*'));
    dirs=arrayfun(@(x)fullfile(x.folder,x.name),a,'UniformOutput',false);
    file=[tempname '.mat'];
    freeze_path(file,dirs,1,'ekf');
    r=evaluate_trial(fullfile(b(1).folder,b(1).name),file,true);
    disp(r);
    assert(r.status=="OK" && r.final<.001 && r.Epath<.001 && r.Ev<1e-5 && r.Eomega<1e-5);
end
end
