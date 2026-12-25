function ejecutar_ejercicio_74()
%EJECUTAR_EJERCICIO_74 Compara PID y PD con compensacion F2.

[mdl, rutaModelo, raiz] = obtener_modelo_ej7();
carpeta = fullfile(raiz, 'resultados', 'Ejercicio_7_4');
if ~exist(carpeta, 'dir')
    mkdir(carpeta);
end

yaCargado = bdIsLoaded(mdl);
load_system(rutaModelo);
configurar_trayectoria_ej7(mdl, 'posicion');

base = struct( ...
    'J', 1, 'B', 10, 'K', 1, ...
    'nR', 1e-15, ...
    'Kp', 1, 'Kd', 0.2, ...
    'actF1', 0, 'actPID', 1, ...
    'qStepTime', 1, 'qRef', 1, ...
    'Tp', 10);

%% Caso a: PID sin compensacion F2
variables_a = base;
variables_a.Ki = 0.025;
variables_a.actF2 = 0;

resultado_a = simular_modelo_ej7(mdl, variables_a, 250);

grafica_respuesta_ej7(resultado_a, ...
    'Ejercicio 7.4a - PID sin compensacion F2', ...
    fullfile(carpeta, 'caso_a_PID_sin_F2.png'));

guardar_datos(fullfile(carpeta, 'datos_caso_a.mat'), resultado_a, variables_a);

%% Caso b: PD con compensacion F2
variables_b = base;
variables_b.Ki = 0;
variables_b.actF2 = 1;

resultado_b = simular_modelo_ej7(mdl, variables_b, 60);

grafica_respuesta_ej7(resultado_b, ...
    'Ejercicio 7.4b - PD con compensacion F2', ...
    fullfile(carpeta, 'caso_b_PD_con_F2.png'));

guardar_datos(fullfile(carpeta, 'datos_caso_b.mat'), resultado_b, variables_b);

%% Comparacion
fig = figure('Visible', 'off', 'Color', 'w');
plot(resultado_a.t, resultado_a.q, 'LineWidth', 1.5);
hold on;
plot(resultado_b.t, resultado_b.q, '--', 'LineWidth', 1.5);
yline(1, ':', 'q_d = 1');
grid on;
xlabel('Tiempo [s]');
ylabel('Posicion articular q');
title('Ejercicio 7.4 - PID frente a PD con compensacion');
legend('PID, K_i = 0.025', 'PD + F2', 'Referencia', ...
    'Location', 'best');
guardar_figura_ej7(fig, fullfile(carpeta, 'comparacion_PID_vs_PD_F2.png'));
close(fig);

texto = sprintf([ ...
    'EJERCICIO 7.4\n\n', ...
    'Datos comunes: qd = 1, Tp = 10, J = 1, B = 10, K = 1.\n\n', ...
    'Caso a: PID con Ki = 0.025 y F2 apagado.\n', ...
    'La integral compensa progresivamente la perturbacion.\n\n', ...
    'Caso b: PD con Ki = 0 y F2 activado.\n', ...
    'F2 aplica Tp/K y cancela la perturbacion desde el comienzo.\n']);

escribir_texto_ej7(fullfile(carpeta, 'resumen.txt'), texto);

configurar_trayectoria_ej7(mdl, 'aceleracion');

if ~yaCargado
    close_system(mdl, 0);
end

fprintf('Ejercicio 7.4 completado: %s\n', carpeta);
end

function guardar_datos(ruta, resultado, variables)
t = resultado.t;
qd = resultado.qd;
q = resultado.q;
error_seguimiento = resultado.error;
save(ruta, 't', 'qd', 'q', 'error_seguimiento', 'variables');
end
