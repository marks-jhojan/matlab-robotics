function ejecutar_ejercicio_73()
%EJECUTAR_EJERCICIO_73 Analiza control PD y PID ante escalon y perturbacion.

[mdl, rutaModelo, raiz] = obtener_modelo_ej7();
carpeta = fullfile(raiz, 'resultados', 'Ejercicio_7_3');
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
    'actF1', 0, 'actPID', 1, 'actF2', 0, ...
    'qStepTime', 1);

%% Caso a: PD, escalon unitario y sin perturbacion
variables_a = base;
variables_a.Ki = 0;
variables_a.qRef = 1;
variables_a.Tp = 0;

resultado_a = simular_modelo_ej7(mdl, variables_a, 60);

grafica_respuesta_ej7(resultado_a, ...
    'Ejercicio 7.3a - Control PD ante escalon unitario', ...
    fullfile(carpeta, 'caso_a_PD_escalon.png'));

guardar_datos(fullfile(carpeta, 'datos_caso_a.mat'), resultado_a, variables_a);

%% Caso b: PD, referencia cero y perturbacion
variables_b = base;
variables_b.Ki = 0;
variables_b.qRef = 0;
variables_b.Tp = 10;

resultado_b = simular_modelo_ej7(mdl, variables_b, 80);

grafica_respuesta_ej7(resultado_b, ...
    'Ejercicio 7.3b - Control PD con perturbacion Tp = 10', ...
    fullfile(carpeta, 'caso_b_PD_perturbacion.png'));

guardar_datos(fullfile(carpeta, 'datos_caso_b.mat'), resultado_b, variables_b);

%% Caso c: PID, referencia cero y perturbacion
valoresKi = [0.015, 0.025, 1];
tiempos = [400, 300, 150];
resultados_c = cell(numel(valoresKi), 1);

for k = 1:numel(valoresKi)
    variables_c = base;
    variables_c.Ki = valoresKi(k);
    variables_c.qRef = 0;
    variables_c.Tp = 10;

    resultado_c = simular_modelo_ej7(mdl, variables_c, tiempos(k));
    resultados_c{k} = resultado_c;

    nombre = sprintf('caso_c_PID_Ki_%s.png', numero_archivo(valoresKi(k)));
    titulo = sprintf('Ejercicio 7.3c - PID con K_i = %.3g', valoresKi(k));

    grafica_respuesta_ej7(resultado_c, titulo, fullfile(carpeta, nombre));

    guardar_datos( ...
        fullfile(carpeta, sprintf('datos_PID_Ki_%s.mat', numero_archivo(valoresKi(k)))), ...
        resultado_c, variables_c);
end

fig = figure('Visible', 'off', 'Color', 'w');
hold on;
for k = 1:numel(resultados_c)
    plot(resultados_c{k}.t, resultados_c{k}.q, 'LineWidth', 1.5);
end
yline(0, '--', 'q_d = 0');
grid on;
xlabel('Tiempo [s]');
ylabel('Posicion articular q');
title('Ejercicio 7.3c - Efecto de la ganancia integral');
legend('K_i = 0.015', 'K_i = 0.025', 'K_i = 1', ...
    'Referencia', 'Location', 'best');
guardar_figura_ej7(fig, fullfile(carpeta, 'comparacion_ganancia_integral.png'));
close(fig);

texto = sprintf([ ...
    'EJERCICIO 7.3\n\n', ...
    'Caso a: PD, qd = escalon unitario, Tp = 0.\n', ...
    'La posicion alcanza la referencia en regimen permanente.\n\n', ...
    'Caso b: PD, qd = 0, Tp = 10.\n', ...
    'El movimiento se detiene, pero queda error permanente.\n', ...
    'Con los signos del modelo, el equilibrio teorico es q = -Tp/(K*Kp) = -10.\n\n', ...
    'Caso c: PID, qd = 0, Tp = 10.\n', ...
    'Se comparan Ki = 0.015, 0.025 y 1.\n', ...
    'La accion integral elimina el error permanente, pero modifica la rapidez ', ...
    'y la sobreoscilacion.\n']);

escribir_texto_ej7(fullfile(carpeta, 'resumen.txt'), texto);

configurar_trayectoria_ej7(mdl, 'aceleracion');

if ~yaCargado
    close_system(mdl, 0);
end

fprintf('Ejercicio 7.3 completado: %s\n', carpeta);
end

function guardar_datos(ruta, resultado, variables)
t = resultado.t;
qd = resultado.qd;
q = resultado.q;
error_seguimiento = resultado.error;
save(ruta, 't', 'qd', 'q', 'error_seguimiento', 'variables');
end

function texto = numero_archivo(valor)
texto = strrep(sprintf('%.3g', valor), '.', '_');
texto = strrep(texto, '-', 'menos_');
end
