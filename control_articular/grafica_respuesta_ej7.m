function grafica_respuesta_ej7(resultado, tituloGrafica, rutaImagen)
%GRAFICA_RESPUESTA_EJ7 Grafica qd y q y guarda la imagen.

fig = figure('Visible', 'off', 'Color', 'w');
plot(resultado.t, resultado.qd, 'LineWidth', 1.6);
hold on;
plot(resultado.t, resultado.q, '--', 'LineWidth', 1.6);
grid on;
xlabel('Tiempo [s]');
ylabel('Posicion articular');
title(tituloGrafica, 'Interpreter', 'none');
legend('q_d', 'q', 'Location', 'best');

guardar_figura_ej7(fig, rutaImagen);
close(fig);
end
