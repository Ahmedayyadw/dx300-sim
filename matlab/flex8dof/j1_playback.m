function [fig,xyz]=j1_playback(exportOnly,aligned)
% Replay the saved L25 clay states without re-running the Lab 21 model.
% j1_playback opens an interactive viewer. j1_playback(true) exports one frame.
if nargin<1, exportOnly=false; end
if nargin<2, aligned=true; end
R=readtable('rl/j1_virtual.csv','TextType','string');
M=readtable('rl/j1_clay_matlab.csv');
assert(all(R.source=="simulation") && all(diff(R.t_s)>0))
assert(isequal(size(M.t),size(R.t_s)) && max(abs(M.t-R.t_s))<1e-8)
q=deg2rad([R.swing_deg R.boom_deg R.arm_deg R.bucket_deg]);
assert(max(abs(q-[M.swing M.boom M.arm M.bucket]),[],'all')<1e-5)
p=dx300_params();
cfg=jsondecode(fileread('configs/j1_checks.yaml'));
p.L(3)=cfg.bucket_m;
g=pin_geom();
% Preserve secondary Design A pin estimates, align pivots to the L25 lengths.
g.LOC.B3=[p.L(1),0]; g.LOC.C4=[p.L(2),0]; g.LOC.D2=[p.L(3),0];
if aligned, g=j1_linkage(p); end
N=height(R);
nodes={'A','B3','C4','D2','A2','B1','B2','C1','C2','E1','C3','D1'};
xyz=zeros(numel(nodes),3,N);
for k=1:N
    pts=pin_positions(q(k,:),g);
    for j=1:numel(nodes)
        v=pts.(nodes{j});
        xyz(j,:,k)=[(p.r0+v(1))*cos(q(k,1)),(p.r0+v(1))*sin(q(k,1)),p.z0+v(2)];
    end
end
phi=cumsum(q(:,2:4),2);
assert(max(abs(squeeze(xyz(4,3,:))-(p.z0+sin(phi)*p.L(:))))<1e-9)
work=cumsum([M.drive_kJ M.negative_kJ]);
fig=figure('Color','w','Position',[80 80 1100 760],'Name','J1 | L25 clay replay');
ax=axes(fig,'Color','w','XColor',[.1 .2 .3],'YColor',[.1 .2 .3],'ZColor',[.1 .2 .3],'Position',[.06 .18 .65 .72]);
hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); view(ax,35,21)
xlim(ax,[-4 11]); ylim(ax,[-4 11]); zlim(ax,[-5 10]); axis(ax,'vis3d')
xlabel(ax,'x (m)'); ylabel(ax,'y (m)'); zlabel(ax,'z (m)');
% Lab 21 orientation boxes. No physical base contact or support polygon.
draw_box(ax,[-2.45 2.45],[-1.6 1.6],[0 1],[.26 .31 .37],1)
upper=hgtransform('Parent',ax);
draw_box(upper,[-3 1.2],[-1.45 1.45],[1 2.4],[.96 .65 .16],1)
draw_box(upper,[-.3 1.1],[.35 1.45],[2.4 3.5],[.22 .39 .49],1)
tip=squeeze(xyz(4,:,:))';
plot3(ax,tip(:,1),tip(:,2),tip(:,3),':','Color',[.45 .6 .7]);
path=plot3(ax,nan,nan,nan,'LineWidth',2,'Color',[.02 .49 .44]);
links={[1 6 7 2 6],[2 8 9 11 3 2],[3 12 4 3],[11 10 12],[5 6],[7 8],[9 10]};
lines=gobjects(size(links));
for j=1:numel(links)
    lines(j)=plot3(ax,nan,nan,nan,'-o','Color',[.10 .23 .32],'LineWidth',3,'MarkerSize',3);
end
bars=[R.boom_bar R.arm_bar R.bucket_bar];
colors=parula(256);
colormap(ax,colors); clim(ax,[0 330*.980665]);
cb=colorbar(ax,'southoutside'); cb.Color=[.1 .2 .3]; cb.Label.String='Absolute equivalent cylinder pressure (bar)';
panel=annotation(fig,'textbox',[.72 .19 .27 .68],'EdgeColor','none','FontSize',12,...
    'Color',[.08 .2 .3],'Interpreter','none');
annotation(fig,'textbox',[.05 .91 .93 .07],'String','L25   /   Clay excavation      •      Simulated states and loads',...
    'Color',[.1 .2 .3],'EdgeColor','none','FontWeight','bold','FontSize',16);
annotation(fig,'textbox',[.05 .065 .93 .05],'String',...
    'Estimated secondary pins and chassis. Path shows the sampled cut, not a working-range limit. Work from MATLAB replay.',...
    'Color',[.1 .2 .3],'EdgeColor','none','FontSize',10);
if exportOnly
    [~,idx]=max(R.payload_kg);
    show(idx)
    name='runs/j1_playback_light.png';
    if aligned, name='runs/j1_aligned_matlab.png'; end
    exportgraphics(fig,name,'Resolution',150);
else
    slider=uicontrol(fig,'Style','slider','Units','normalized','Position',[.05 .025 .65 .03],...
        'Min',1,'Max',N,'SliderStep',[1 10]/(N-1),'Value',1,'Callback',@(src,~)show(round(src.Value)));
    uicontrol(fig,'Style','pushbutton','Units','normalized','Position',[.72 .02 .11 .04],...
        'String','Play','Callback',@play);
    uicontrol(fig,'Style','pushbutton','Units','normalized','Position',[.85 .02 .11 .04],...
        'String','Top view','Callback',@(~,~)view(ax,0,90));
    speed=uicontrol(fig,'Style','popupmenu','Units','normalized','Position',[.56 .10 .08 .04],...
        'String',{'0.5x','1x','2x'},'Value',2);
    uicontrol(fig,'Style','pushbutton','Units','normalized','Position',[.65 .10 .10 .04],...
        'String','Reset view','Callback',@(~,~)view(ax,35,21));
    show(1)
end
    function show(i)
        v=q(i,1);
        upper.Matrix=makehgtform('zrotate',v);
        for h=1:numel(links)
            a=xyz(links{h},:,i);
            set(lines(h),'XData',a(:,1),'YData',a(:,2),'ZData',a(:,3));
            if h>4
                ci=min(256,1+round(255*abs(bars(i,h-4))/(330*.980665)));
                lines(h).Color=colors(ci,:);
            end
        end
        set(path,'XData',tip(1:i,1),'YData',tip(1:i,2),'ZData',tip(1:i,3));
        panel.String=sprintf(['%5.2f s   %s\n\nPayload     %.0f kg\nCut depth     %.3f m\nSoil force     %.2f kN\nB3 load     %.1f kN\n\n' ...
            'Boom     %+.1f bar\nArm     %+.1f bar\nBucket     %+.1f bar\nSwing     %+.1f bar\n\n' ...
            'Link power     %+.1f kW\nDrive work     %.1f kJ\nNegative work    %.1f kJ'],...
            R.t_s(i),strrep(R.phase(i),'_',' '),R.payload_kg(i),R.depth_m(i),R.soil_kN(i),R.B3_kN(i),...
            bars(i,:),R.swing_bar(i),R.link_kW(i),work(i,:));
        drawnow
    end
    function play(src,~)
        if strcmp(src.String,'Pause'), src.String='Play'; return, end
        src.String='Pause';
        rates=[.5 1 2];
        first=round(slider.Value);
        if first>=N, first=1; end

        for n=first:N
            if ~isgraphics(fig), return, end
            if ~strcmp(src.String,'Pause'), return, end
            clock0=tic;
            slider.Value=n; show(n)
            if ~isgraphics(fig), return, end
            if n<N, pause(max(0,(R.t_s(n+1)-R.t_s(n))/rates(speed.Value)-toc(clock0))); end
            if ~isgraphics(fig), return, end
            if round(slider.Value)~=n, break, end
        end
        if isgraphics(src), src.String='Play'; end
    end
end
