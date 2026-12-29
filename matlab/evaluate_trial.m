function out=evaluate_trial(dirName,reference,allowSynthetic)
if nargin<3, allowSynthetic=false; end
m=jsondecode(fileread(fullfile(dirName,'meta.json')));
c=m.cfg;
assert(strcmp(c.mode,'auto'),'manual/shadow cannot be used as driving results');
if isfield(c,'synthetic') && c.synthetic, assert(allowSynthetic,'Synthetic'); end
analytic=ismember(string(reference),["ideal-ekf","ideal-gps"]);
if analytic
    ref.source=char(extractAfter(string(reference),"ideal-"));
    assert(numel(c.origin)==3 && all(isfinite(c.origin(:))));
    offset=c.([ref.source '_offset']);
    assert(numel(offset)==2 && all(isfinite(offset(:))));
    reference=string(reference)+"/"+string(c.side)+"/"+string(c.vmax)+"/"+string(c.wmax);
else
    load(reference,'ref');
    assert(isequal(path_key(c,ref.source),ref.key),'reference mismatch');
end
st=jsondecode(fileread(fullfile(dirName,'status.json')));
out=table(string(c.site),string(c.shape),string(c.condition),c.trial,string(reference),...
    NaN,NaN,NaN,NaN,NaN,NaN,"NA",string(st.reason),...
    'VariableNames',{'site','shape','condition','trial','reference','Epath','Ev',...
    'Eomega','arrival','final','lap','status','reason'});
if ~st.complete
    if isempty(st.log_error) && ~strcmp(st.reason,'complete'), out.status="ABORT"; end
    return
end
T=m.T; dt=.005; N=round(T/dt);
t=(0:N+1000)'*dt;
main=1:N+1;
if ~isfile(fullfile(dirName,'samples.csv')), return; end
s=readtable(fullfile(dirName,'samples.csv'));
if isempty(s) || s.t(1)~=0 || any(diff(s.t)<=0) || s.t(end)<T+5-1e-9, return; end
epoch=double(s.ros_ns(1));
% Only differences in ROS header stamps relative to the start anchor.
p=sample(dirName,ref.source,{'x','y'},epoch,t,c.ages(1+strcmp(ref.source,'gps')));
q=sample(dirName,'joint',{'right','left'},epoch,t,c.ages(3));
v=.032*(q(:,1)+q(:,2)); w=.064/.354*(q(:,1)-q(:,2));
[vd,wd,goal]=desired(c,t,N);
if analytic
    d=ideal_distance(p(main,:),c.shape,c.side);
else
    d=path_distance(p(main,:),ref.P);
end
out.Epath=sqrt(mean(d.^2));
out.Ev=sqrt(mean((v(main)-vd(main)).^2));
out.Eomega=sqrt(mean((w(main)-wd(main)).^2));
dist=vecnorm(p-goal,2,2);
out.final=mean(dist(end-199:end));
closed=~strcmp(c.shape,'straight');
if closed
    if any(~isfinite(p(main,:)),'all'), return; end
    if strcmp(c.shape,'square'), ctr=[c.side c.side]/2; else, ctr=[0 5]; end
    xy=p(main,:)-ctr;
    if any(vecnorm(xy,2,2)<1e-6), return; end
    angle=unwrap(atan2(xy(:,2),xy(:,1)));
    out.lap=double(abs(angle(end)-angle(1)-2*pi)<pi/4);
    if ~out.lap, out.status="DNF"; return; end
end
first=1+closed*N;
valid=isfinite(dist)&isfinite(v)&isfinite(w);
ok=valid & dist<=.05 & abs(v)<=.02 & abs(w)<=.05;
% 201 points span 200 intervals.
hit=find(conv(double(ok(first:end)),ones(201,1),'valid')==201,1);
if isempty(hit)
    if all(valid(first:end)), out.status="DNF"; end
elseif all(valid(first:first+hit+199))
    out.arrival=t(first+hit-1);
    out.status="OK";
end
end

function x=sample(d,k,fields,epoch,t,gap)
x=nan(numel(t),numel(fields));
file=fullfile(d,[k '.csv']);
if ~isfile(file), return; end
a=readtable(file);
u=(double(a.stamp_ns)-epoch)*1e-9;
% Remove sub-microsecond floating point jitter at an exact grid point.
near=abs(u-round(u/.005)*.005)<5e-7;
u(near)=round(u(near)/.005)*.005;
if numel(u)<2 || any(~isfinite(u)) || any(diff(u)<=0), return; end
y=a{:,fields};
i=interp1(u,(1:numel(u))',t,'previous',NaN);
j=interp1(u,(1:numel(u))',t,'next',NaN);
good=isfinite(i)&isfinite(j);
z=find(good);
good(z)=u(j(z))-u(i(z))<=gap+1e-6;
x(good,:)=interp1(u,y,t(good),'linear');
% No extrapolation at the beginning. Short terminal hold only.
tail=t>u(end) & t-u(end)<=gap+1e-6;
x(tail,:)=repmat(y(end,:),sum(tail),1);
end

function [v,w,goal]=desired(c,t,N)
h=.005; goal=[0 0];
v=zeros(size(t)); w=v;
if strcmp(c.shape,'circle')
    assert(N==ceil(1.875*2*pi/min(c.wmax,c.vmax/5)/h-1e-10));
    w=profile(t,N*h,2*pi); v=5*w; return
end
nl=ceil(1.875*c.side/c.vmax/h-1e-10);
nt=ceil(1.875*pi/2/c.wmax/h-1e-10);
if strcmp(c.shape,'straight')
    assert(N==nl); v=profile(t,nl*h,c.side); goal=[c.side 0]; return
end
assert(N==4*(nl+nt));
for i=0:3
    u=t-i*(nl+nt)*h;
    v=v+profile(u,nl*h,c.side);
    w=w+profile(u-nl*h,nt*h,pi/2);
end
end

function y=profile(t,D,b)
u=max(0,min(1,t/D)); y=30*b*u.^2.*(1-u).^2/D;
end
