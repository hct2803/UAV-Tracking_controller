t = out.rotate.time(:);
y = out.rotate.signals.values;

% 7x1xN -> 7xN -> Nx7
y = squeeze(y);
y = y.';

% Tách tín hiệu
Omega  = y(:,1:3);    % Omega_1, Omega_2, Omega_3
Omegac = y(:,4:6);    % Omega_c1, Omega_c2, Omega_c3
Psi    = y(:,7);      % Psi

figure('Color','w','Position',[100 60 1400 760]);

% ===== Ben trai: Omega =====
ax1 = subplot(3,2,1);
p1 = plot(t, Omega(:,1), 'b', 'LineWidth', 1.8); hold on;
p2 = plot(t, Omegac(:,1), '--', 'LineWidth', 1.8);
grid on;
ylabel('\Omega_1');
xlim([t(1) t(end)]);
title('Rotational States');

subplot(3,2,3)
plot(t, Omega(:,2), 'b', 'LineWidth', 1.8); hold on;
plot(t, Omegac(:,2), '--', 'LineWidth', 1.8);
grid on;
ylabel('\Omega_2');
xlim([t(1) t(end)]);

subplot(3,2,5)
plot(t, Omega(:,3), 'b', 'LineWidth', 1.8); hold on;
plot(t, Omegac(:,3), '--', 'LineWidth', 1.8);
grid on;
ylabel('\Omega_3');
xlabel('t (s)');
xlim([t(1) t(end)]);

% ===== Ben phai: Psi chiem 3 hang =====
axPsi = subplot(1,2,2);
plot(t, Psi, 'b', 'LineWidth', 1.8);
grid on;
ylabel('\Psi');
xlabel('t (s)');
xlim([t(1) t(end)]);

legend(ax1,[p1 p2],{'actual','command'},'Location','northeast');