function test_metrics(root)
assert(isequal(path_distance([-1 0; .5 2; 3 0],[0 0;0 0;1 0]),[1;2;2]));
assert(isequal(ideal_distance([-1 0;1 0;2 0],"straight",1),[1;0;1]));
assert(isequal(ideal_distance([0 0;5 5;13 14],"square",10),[0;5;5]));
assert(isequaln(ideal_distance([0 0;0 5;5 5;NaN 0],"circle",10),[0;5;0;NaN]));
if nargin==0, return; end
for shape=["straight","square","circle"]
    base=fullfile(root,shape,'flat');
    a=dir(fullfile(base,'manual_*')); b=dir(fullfile(base,'auto_*'));
    dirs=arrayfun(@(x)fullfile(x.folder,x.name),a,'UniformOutput',false);
    file=[tempname '.mat'];
    freeze_path(file,dirs,1,'ekf');
    r=evaluate_trial(fullfile(b(1).folder,b(1).name),file,true);
    disp(r);
    ideal=evaluate_trial(fullfile(b(1).folder,b(1).name),"ideal-ekf",true);
    assert(ideal.status=="OK" && ideal.Epath<.001);
    assert(r.status=="OK" && r.final<.001 && r.Epath<.001 && r.Ev<1e-5 && r.Eomega<1e-5);
end
end
