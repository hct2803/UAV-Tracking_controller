tout = out.tout;
xout = squeeze(out.s.Data).';

if size(xout,2) ~= 18
    error('xout must be N x 18 with [p(3) v(3) R(9) Omega(3)].');
end

geom = getGeomFromP(P);

fig = figure('Name','Quadrotor 3D Euclidean Space', ...
             'Color','w', ...
             'NumberTitle','off');
ax = axes('Parent',fig);
hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');
view(ax, 38, 24);
xlabel(ax,'X (m)','FontWeight','bold');
ylabel(ax,'Y (m)','FontWeight','bold');
zlabel(ax,'Z (m)','FontWeight','bold');
set(ax,'FontSize',11,'LineWidth',1);

pAll = xout(:,1:3);
xmin = min(pAll(:,1)) - 1;
xmax = max(pAll(:,1)) + 1;
ymin = min(pAll(:,2)) - 1;
ymax = max(pAll(:,2)) + 1;
zmin = min(pAll(:,3)) - 1;
zmax = max(pAll(:,3)) + 1;

if abs(xmax-xmin) < 1, xmax = xmin + 1; end
if abs(ymax-ymin) < 1, ymax = ymin + 1; end
if abs(zmax-zmin) < 1, zmax = zmin + 1; end

xlim(ax,[xmin xmax]);
ylim(ax,[ymin ymax]);
zlim(ax,[zmin zmax]);

% quỹ đạo tổng
plot3(ax, pAll(:,1), pAll(:,2), pAll(:,3), '--', ...
    'Color', [0.82 0.82 0.82], 'LineWidth', 1.0);

% vệt bay hiện tại
traceHandle = plot3(ax, nan, nan, nan, '-', ...
    'Color', [0.15 0.45 0.95], 'LineWidth', 2.0);

% mặt đất tham chiếu
drawGround(ax, [xmin xmax], [ymin ymax], zmin);

drone = initDroneGraphics(ax, geom);

dtFrame = max(P.plotTs, eps);
nextT = tout(1);
traceXYZ = [];

for k = 1:length(tout)
    if tout(k) + 1e-12 < nextT && k < length(tout)
        continue;
    end
    nextT = nextT + dtFrame;

    p = xout(k,1:3).';
    R = reshape(xout(k,7:15),3,3);

    traceXYZ = [traceXYZ; p.']; %#ok<AGROW>
    set(traceHandle, ...
        'XData', traceXYZ(:,1), ...
        'YData', traceXYZ(:,2), ...
        'ZData', traceXYZ(:,3));

    updateDroneGraphics(drone, p, R, geom, tout(k));
    title(ax, sprintf('Quadrotor Animation   |   t = %.2f s', tout(k)), ...
        'FontWeight','bold');
    drawnow limitrate;
    pause(0.06);
end


%% ========================= FUNCTIONS =========================

function geom = getGeomFromP(P)
    geom.nRotors        = P.nRotors;
    geom.armLength      = P.d;

    % body
    geom.bodyLength     = 0.24;
    geom.bodyWidth      = 0.14;
    geom.bodyHeight     = 0.07;

    % top dome
    geom.topScale       = 0.78;

    % motors
    geom.motorRadius    = 0.035;
    geom.motorHeight    = 0.045;

    % propellers
    geom.propRadius     = 0.115;
    geom.propThickness  = 0.008;

    % arms
    geom.armWidth       = 4.5;

    % front nose
    geom.noseLength     = 0.06;

    % axes
    geom.axisLength     = 0.22;

    % landing gear
    geom.legHeight      = 0.10;
    geom.legSpreadX     = 0.11;
    geom.legSpreadY     = 0.09;
    geom.skidLength     = 0.20;
end


function drawGround(ax, xlimv, ylimv, z0)
    [Xg,Yg] = meshgrid(linspace(xlimv(1),xlimv(2),2), linspace(ylimv(1),ylimv(2),2));
    Zg = 0*Xg + max(z0, min(0,z0+0.02));
    surf(ax,Xg,Yg,Zg, ...
        'FaceColor',[0.96 0.96 0.96], ...
        'EdgeColor','none', ...
        'FaceAlpha',0.35);
end


function drone = initDroneGraphics(ax, geom)

    % ===== Thân dưới dạng hộp bo tròn =====
    [X1,Y1,Z1] = ellipsoid(0,0,0, geom.bodyLength/2, geom.bodyWidth/2, geom.bodyHeight/2, 26);
    drone.bodyMain = surf(ax, X1, Y1, Z1, ...
        'FaceColor', [0.18 0.20 0.24], ...
        'EdgeColor', 'none', ...
        'FaceLighting','gouraud', ...
        'AmbientStrength',0.35, ...
        'DiffuseStrength',0.8, ...
        'SpecularStrength',0.35);

    % ===== Vòm trên =====
    [X2,Y2,Z2] = ellipsoid(0,0,geom.bodyHeight*0.10, ...
        geom.bodyLength*0.28, geom.bodyWidth*0.28, geom.bodyHeight*0.22, 20);
    drone.bodyTop = surf(ax, X2, Y2, Z2, ...
        'FaceColor', [0.28 0.32 0.38], ...
        'EdgeColor', 'none', ...
        'FaceLighting','gouraud');

    % ===== Tay drone =====
    drone.arms(1) = plot3(ax, nan, nan, nan, '-', ...
        'Color', [0.12 0.12 0.12], 'LineWidth', geom.armWidth);
    drone.arms(2) = plot3(ax, nan, nan, nan, '-', ...
        'Color', [0.12 0.12 0.12], 'LineWidth', geom.armWidth);

    % ===== Motor =====
    drone.motors = gobjects(geom.nRotors,1);
    for i = 1:geom.nRotors
        [Xm,Ym,Zm] = cylinder(geom.motorRadius, 28);
        Zm = Zm*geom.motorHeight - geom.motorHeight/2;
        drone.motors(i) = surf(ax, Xm, Ym, Zm, ...
            'FaceColor', [0.08 0.08 0.08], ...
            'EdgeColor', 'none', ...
            'FaceLighting','gouraud');
    end

    % ===== Cánh quạt dạng đĩa mờ =====
    drone.propDisks = gobjects(geom.nRotors,1);
    for i = 1:geom.nRotors
        [Xp,Yp,Zp] = cylinder(geom.propRadius, 60);
        Zp = Zp*geom.propThickness - geom.propThickness/2;
        drone.propDisks(i) = surf(ax, Xp, Yp, Zp, ...
            'FaceColor', [0.25 0.55 0.95], ...
            'EdgeColor', 'none', ...
            'FaceAlpha', 0.16);
    end

    % ===== Vòng ngoài cánh =====
    drone.propRings = gobjects(geom.nRotors,1);
    for i = 1:geom.nRotors
        drone.propRings(i) = plot3(ax, nan, nan, nan, '-', ...
            'Color', [0.10 0.10 0.10], 'LineWidth', 1.0);
    end

    % ===== Mũi drone =====
    drone.nose = plot3(ax, nan, nan, nan, 'o', ...
        'MarkerSize', 8, ...
        'MarkerFaceColor', [0.95 0.18 0.18], ...
        'MarkerEdgeColor', 'none');

    % ===== Đèn trái/phải =====
    drone.lightL = plot3(ax, nan, nan, nan, 'o', ...
        'MarkerSize', 6, ...
        'MarkerFaceColor', [0.10 0.85 0.20], ...
        'MarkerEdgeColor', 'none');
    drone.lightR = plot3(ax, nan, nan, nan, 'o', ...
        'MarkerSize', 6, ...
        'MarkerFaceColor', [0.95 0.20 0.20], ...
        'MarkerEdgeColor', 'none');

    % ===== Chân đáp =====
    drone.legs = gobjects(4,1);
    for i = 1:4
        drone.legs(i) = plot3(ax, nan, nan, nan, '-', ...
            'Color',[0.18 0.18 0.18], 'LineWidth', 2.2);
    end

    drone.skids = gobjects(2,1);
    for i = 1:2
        drone.skids(i) = plot3(ax, nan, nan, nan, '-', ...
            'Color',[0.10 0.10 0.10], 'LineWidth', 2.6);
    end

    % ===== Trục body =====
    drone.axisX = quiver3(ax, 0,0,0,0,0,0, 'r', ...
        'LineWidth', 1.6, 'MaxHeadSize', 0.5);
    drone.axisY = quiver3(ax, 0,0,0,0,0,0, 'g', ...
        'LineWidth', 1.6, 'MaxHeadSize', 0.5);
    drone.axisZ = quiver3(ax, 0,0,0,0,0,0, 'b', ...
        'LineWidth', 1.6, 'MaxHeadSize', 0.5);

    camlight(ax,'headlight');
    camlight(ax,'right');
    lighting(ax,'gouraud');
end


function updateDroneGraphics(drone, p, R, geom, t)

    % ===== Body main =====
    [X1,Y1,Z1] = ellipsoid(0,0,0, geom.bodyLength/2, geom.bodyWidth/2, geom.bodyHeight/2, 26);
    [X1,Y1,Z1] = transformMesh(X1,Y1,Z1,R,p);
    set(drone.bodyMain,'XData',X1,'YData',Y1,'ZData',Z1);

    % ===== Body top =====
    [X2,Y2,Z2] = ellipsoid(0,0,geom.bodyHeight*0.10, ...
        geom.bodyLength*0.28, geom.bodyWidth*0.28, geom.bodyHeight*0.22, 20);
    [X2,Y2,Z2] = transformMesh(X2,Y2,Z2,R,p);
    set(drone.bodyTop,'XData',X2,'YData',Y2,'ZData',Z2);

    % rotor positions in body
    rotorBody = [ geom.armLength/sqrt(2),  geom.armLength/sqrt(2), 0;
                 -geom.armLength/sqrt(2), -geom.armLength/sqrt(2), 0;
                 -geom.armLength/sqrt(2),  geom.armLength/sqrt(2), 0;
                  geom.armLength/sqrt(2), -geom.armLength/sqrt(2), 0 ]';

    rotorWorld = R*rotorBody + p;

    % ===== Arms =====
    set(drone.arms(1), ...
        'XData', [rotorWorld(1,1), rotorWorld(1,2)], ...
        'YData', [rotorWorld(2,1), rotorWorld(2,2)], ...
        'ZData', [rotorWorld(3,1), rotorWorld(3,2)]);

    set(drone.arms(2), ...
        'XData', [rotorWorld(1,3), rotorWorld(1,4)], ...
        'YData', [rotorWorld(2,3), rotorWorld(2,4)], ...
        'ZData', [rotorWorld(3,3), rotorWorld(3,4)]);

    % ===== Motors =====
    [Xm0,Ym0,Zm0] = cylinder(geom.motorRadius,28);
    Zm0 = Zm0*geom.motorHeight - geom.motorHeight/2;

    % ===== Propeller disks =====
    [Xp0,Yp0,Zp0] = cylinder(geom.propRadius,60);
    Zp0 = Zp0*geom.propThickness - geom.propThickness/2;

    th = linspace(0,2*pi,120);
    ringLocal = [geom.propRadius*cos(th);
                 geom.propRadius*sin(th);
                 zeros(size(th))];

    % quay giả propeller
    psi = 18*t;
    Rspin = [cos(psi) -sin(psi) 0;
             sin(psi)  cos(psi) 0;
             0         0        1];

    for i = 1:4
        cBody = rotorBody(:,i);

        [Xm,Ym,Zm] = transformMesh(Xm0,Ym0,Zm0,R,R*cBody + p);
        set(drone.motors(i), 'XData', Xm, 'YData', Ym, 'ZData', Zm);

        % cánh quay
        [Xp,Yp,Zp] = transformMesh(Xp0,Yp0,Zp0, R*Rspin, R*cBody + p);
        set(drone.propDisks(i), 'XData', Xp, 'YData', Yp, 'ZData', Zp);

        ringWorld = R*(ringLocal + cBody) + p;
        set(drone.propRings(i), ...
            'XData', ringWorld(1,:), ...
            'YData', ringWorld(2,:), ...
            'ZData', ringWorld(3,:));
    end

    % ===== Nose =====
    noseBody = [geom.bodyLength/2 + geom.noseLength; 0; 0];
    noseWorld = R*noseBody + p;
    set(drone.nose, ...
        'XData', noseWorld(1), ...
        'YData', noseWorld(2), ...
        'ZData', noseWorld(3));

    % ===== Lights =====
    lightLBody = [0; geom.bodyWidth/2; 0];
    lightRBody = [0; -geom.bodyWidth/2; 0];
    lightLWorld = R*lightLBody + p;
    lightRWorld = R*lightRBody + p;

    set(drone.lightL, 'XData', lightLWorld(1), 'YData', lightLWorld(2), 'ZData', lightLWorld(3));
    set(drone.lightR, 'XData', lightRWorld(1), 'YData', lightRWorld(2), 'ZData', lightRWorld(3));

    % ===== Landing gear =====
    legTop1 = [ geom.legSpreadX;  geom.legSpreadY; -geom.bodyHeight/3];
    legTop2 = [ geom.legSpreadX; -geom.legSpreadY; -geom.bodyHeight/3];
    legTop3 = [-geom.legSpreadX;  geom.legSpreadY; -geom.bodyHeight/3];
    legTop4 = [-geom.legSpreadX; -geom.legSpreadY; -geom.bodyHeight/3];

    legBot1 = legTop1 + [0; 0; -geom.legHeight];
    legBot2 = legTop2 + [0; 0; -geom.legHeight];
    legBot3 = legTop3 + [0; 0; -geom.legHeight];
    legBot4 = legTop4 + [0; 0; -geom.legHeight];

    L1 = R*[legTop1 legBot1] + p;
    L2 = R*[legTop2 legBot2] + p;
    L3 = R*[legTop3 legBot3] + p;
    L4 = R*[legTop4 legBot4] + p;

    set(drone.legs(1),'XData',L1(1,:),'YData',L1(2,:),'ZData',L1(3,:));
    set(drone.legs(2),'XData',L2(1,:),'YData',L2(2,:),'ZData',L2(3,:));
    set(drone.legs(3),'XData',L3(1,:),'YData',L3(2,:),'ZData',L3(3,:));
    set(drone.legs(4),'XData',L4(1,:),'YData',L4(2,:),'ZData',L4(3,:));

    skid1a = legBot1 + [ geom.skidLength/2; 0; 0];
    skid1b = legBot3 + [-geom.skidLength/2; 0; 0];
    skid2a = legBot2 + [ geom.skidLength/2; 0; 0];
    skid2b = legBot4 + [-geom.skidLength/2; 0; 0];

    S1 = R*[skid1a skid1b] + p;
    S2 = R*[skid2a skid2b] + p;

    set(drone.skids(1),'XData',S1(1,:),'YData',S1(2,:),'ZData',S1(3,:));
    set(drone.skids(2),'XData',S2(1,:),'YData',S2(2,:),'ZData',S2(3,:));

    % ===== Axes =====
    ex = R*[geom.axisLength;0;0];
    ey = R*[0;geom.axisLength;0];
    ez = R*[0;0;geom.axisLength];

    set(drone.axisX, 'XData', p(1), 'YData', p(2), 'ZData', p(3), ...
                     'UData', ex(1), 'VData', ex(2), 'WData', ex(3));
    set(drone.axisY, 'XData', p(1), 'YData', p(2), 'ZData', p(3), ...
                     'UData', ey(1), 'VData', ey(2), 'WData', ey(3));
    set(drone.axisZ, 'XData', p(1), 'YData', p(2), 'ZData', p(3), ...
                     'UData', ez(1), 'VData', ez(2), 'WData', ez(3));
end


function [Xo,Yo,Zo] = transformMesh(X,Y,Z,R,p)
    pts = [X(:)'; Y(:)'; Z(:)'];
    pts = R*pts + p;
    Xo = reshape(pts(1,:), size(X));
    Yo = reshape(pts(2,:), size(Y));
    Zo = reshape(pts(3,:), size(Z));
end