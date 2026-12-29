function plot_outdoor_route(folder)
% One folder per run. Aborted runs remain available for diagnostics.
if nargin==0
    folder=uigetdir;
    if isequal(folder,0), return; end
end
m=jsondecode(fileread(fullfile(folder,'meta.json')));
s=jsondecode(fileread(fullfile(folder,'status.json')));
a=readtable(fullfile(folder,'samples.csv'));
t=a.t;
f=figure('Color','w','Position',[50 50 1200 870]);
tiledlayout(3,2,'TileSpacing','compact');
nexttile
plot(a.x_ref,a.y_ref,'k--',a.x,a.y,'b'); axis equal; grid on
xlabel('x [m]'); ylabel('y [m]'); legend('Target','Control estimate')
nexttile
plot(t,1000*a.cross_m,t,1000*a.along_m); ylabel('Error [mm]'); legend('Cross','Along')
nexttile
plot(t,a.v_ref,'k--',t,a.v); ylabel('v [m/s]')
nexttile
plot(t,a.omega_ref,'k--',t,a.omega); ylabel('\omega [rad/s]')
nexttile
plot(t,rad2deg(a.yaw_error_rad)); ylabel('Heading error [deg]')
nexttile
plot(t,a.limited_R_A,t,a.limited_L_A); ylabel('Limited current [A]'); legend('R','L')
ax=findall(f,'Type','axes');
for k=1:numel(ax)
    if ~strcmp(ax(k).XLabel.String,'x [m]')
        grid(ax(k),'on'); xlabel(ax(k),'t [s]');
        if t(end)>=m.T, xline(ax(k),m.T,':'); end
    end
end
sgtitle(sprintf('%s / %s / %s / trial %d / synthetic=%d / %s',m.cfg.shape,...
    m.cfg.condition,m.cfg.mode,m.cfg.trial,m.cfg.synthetic,s.reason),'Interpreter','none');
exportgraphics(f,fullfile(folder,'overview.png'),'Resolution',160)
if strcmp(m.cfg.mode,'auto') && ~m.cfg.synthetic
    metrics=evaluate_trial(folder,"ideal-ekf");
    disp(metrics)
    writetable(metrics,fullfile(folder,'metrics.csv'))
end
end
