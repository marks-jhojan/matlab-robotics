function plot_senoidal(t, f0, tau)
% --- 1. Generación de Señales ---
omega = 2 * pi * f0;
x_base = cos(omega * t);

% Señal Retardada
x_retardada = cos(omega * (t - tau));

% --- 2. Graficación ---
figure('Position', [100, 100, 800, 400]);
plot(t, x_base, 'b-', 'LineWidth', 2.5);
hold on;
plot(t, x_retardada, 'r--', 'LineWidth', 2.5);

% --- 3. Etiquetas y Anotaciones ---
title(['Señal Senoidal y su Retardo (\tau = ' num2str(tau) 's)'], 'FontSize', 14);
xlabel('Tiempo (s)', 'FontSize', 12);
ylabel('Amplitud x(t)', 'FontSize', 12);
legend('Señal Base: x(t)', ...
       ['Señal Retardada: x(t - ' num2str(tau) 's)'], ...
       'Location', 'northeast', 'FontSize', 11);
grid on;
ax = gca;
ax.FontSize = 11;
ylim([-1.2, 1.2]);

% --- Retardo ---
plot([0, tau], [1, 1], 'k:', 'LineWidth', 1.5);
stem([0, tau], [1, 1], 'k', 'filled', 'MarkerSize', 8);
text(tau/2, 1.1, ['\tau = ' num2str(tau) 's'], ...
     'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 12);
     
hold off;
end


