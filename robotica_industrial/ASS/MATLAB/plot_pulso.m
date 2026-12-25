function plot_pulso(t, D, tau)
% --- 1. Generación de Señales ---
u = @(t) (t >= 0); 

% Señal Base: x(t) = u(t) - u(t-D)
x_base = u(t) - u(t - D);

% Señal Retardada: y(t) = x(t-tau)
x_retardada = u(t - tau) - u(t - D - tau);

% --- 2. Graficación ---
figure('Position', [100, 100, 800, 400]);
plot(t, x_base, 'b-', 'LineWidth', 2.5);
hold on;
plot(t, x_retardada, 'r--', 'LineWidth', 2.5);

% --- 3. Etiquetas y Anotaciones ---
title(['Pulso Rectangular y su Retardo (\tau = ' num2str(tau) 's)'], 'FontSize', 14);
xlabel('Tiempo (s)', 'FontSize', 12);
ylabel('Amplitud x(t)', 'FontSize', 12);
legend('Señal Base: x(t)', ...
       ['Señal Retardada: x(t - ' num2str(tau) 's)'], ...
       'Location', 'northeast', 'FontSize', 11);
grid on;
ax = gca;
ax.FontSize = 11;
ylim([-0.2, 1.4]);

% --- Retardo ---
% Flanco de subida
plot([0, tau], [1.1, 1.1], 'k:', 'LineWidth', 1.5); % Línea superior
text(tau/2, 1.2, ['\tau = ' num2str(tau) 's'], ...
     'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 12);
     
% Flechas en los flancos de subida
stem(0, 1, 'b^', 'filled', 'MarkerSize', 8, 'LineWidth', 1.5);
stem(tau, 1, 'r^', 'filled', 'MarkerSize', 8, 'LineWidth', 1.5);
text(0, -0.1, 't=0', 'HorizontalAlignment', 'center');
text(tau, -0.1, ['t=' num2str(tau)], 'HorizontalAlignment', 'center');

hold off;
end

