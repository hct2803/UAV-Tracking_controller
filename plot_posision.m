

    % Time
    t = out.trans.time(:);   % 10001x1

    % Data goc: 6x1x10001
    y = out.trans.signals.values;

    % Bo chieu 1 o giua: 6x10001
    y = squeeze(y);

    % Chuyen thanh 10001x6
    y = y.';

    % Tach x va xd
    % Gia su trong Mux ban noi [x; xd]
    x  = y(:,1:3);
    xd = y(:,4:6);

    % Ve hinh
    figure('Color','w','Position',[100 100 700 500]);

    ax1 = subplot(3,1,1);
    p11 = plot(t, x(:,1), 'b', 'LineWidth', 1.5); hold on;
    p12 = plot(t, xd(:,1), '--r', 'LineWidth', 1.5);
    grid on;
    ylabel('x');
    xlim([t(1) t(end)])

    subplot(3,1,2);
    plot(t, x(:,2), 'b', 'LineWidth', 1.5); hold on;
    plot(t, xd(:,2), '--r', 'LineWidth', 1.5);
    grid on;
    ylabel('y');
    xlim([t(1) t(end)])

    subplot(3,1,3);
    plot(t, x(:,3), 'b', 'LineWidth', 1.5); hold on;
    plot(t, xd(:,3), '--r', 'LineWidth', 1.5);
    grid on;
    ylabel('z');
    xlabel('t (s)');
    xlim([t(1) t(end)])

    sgtitle('Translational States');
    legend(ax1,[p11 p12],{'x_d','x'},'Location','northeast');

