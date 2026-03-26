t = out.f.time(:);
y = out.f.signals.values;

% 4x1xN -> 4xN -> Nx4
y = squeeze(y);
y = y.';

f1 = y(:,1);
f2 = y(:,2);
f3 = y(:,3);
f4 = y(:,4);

figure('Color','w','Position',[100 60 1400 750]);

subplot(4,1,1)
plot(t, f1, 'LineWidth', 1.8);
grid on;
ylabel('f_1');
xlim([t(1) t(end)]);
title('Actuators');

subplot(4,1,2)
plot(t, f2, 'LineWidth', 1.8);
grid on;
ylabel('f_2');
xlim([t(1) t(end)]);

subplot(4,1,3)
plot(t, f3, 'LineWidth', 1.8);
grid on;
ylabel('f_3');
xlim([t(1) t(end)]);

subplot(4,1,4)
plot(t, f4, 'LineWidth', 1.8);
grid on;
ylabel('f_4');
xlabel('t (s)');
xlim([t(1) t(end)]);