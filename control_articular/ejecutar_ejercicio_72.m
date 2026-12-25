function ejecutar_ejercicio_72()
%EJECUTAR_EJERCICIO_72 Analiza el control exclusivamente prealimentado.

[mdl, rutaModelo, raiz] = obtener_modelo_ej7();
carpeta = fullfile(raiz, 'resultados', 'Ejercicio_7_2');
if ~exist(carpeta, 'dir')
    mkdir(carpeta);
end

yaCargado = bdIsLoaded(mdl);
load_system(rutaModelo);
configurar_trayectoria_ej7(mdl, 'aceleracion');

base = struct( ...
    'J', 1, 'B', 10, 'K', 1, ...
    'Kp', 1, 'Ki', 0, 'Kd', 0.2, ...
    'actF1', 1, 'actPID', 0, 'actF2', 0, ...
    'tStep', 1, 'Aacc', 1);

casos = {
    'a', 'Modelo exacto, sin perturbacion', 1e-15, 0
    'b', 'Modelo exacto, perturbacion Tp = 10', 1e-15, 10
    'c', 'Modelo incierto nR = 0.5, sin perturbacion', 0.5, 0
};

resultados = cell(size(casos, 1), 1);

for k = 1:size(casos, 1)
    variables = base;
    variables.nR = casos{k, 3};
    variables.Tp = casos{k, 4};

    resultado = simular_modelo_ej7(mdl, variables, 10);
    resultados{k} = resultado;

    nombre = sprintf('caso_%s.png', casos{k, 1});
    titulo = sprintf('Ejercicio 7.2%s - %s', casos{k, 1}, casos{k, 2});

    grafica_respuesta_ej7(resultado, titulo, fullfile(carpeta, nombre));

    t = resultado.t;
    qd = resultado.qd;
    q = resultado.q;
    error_seguimiento = resultado.error;

    save(fullfile(carpeta, sprintf('datos_caso_%s.mat', casos{k, 1})), ...
        't', 'qd', 'q', 'error_seguimiento', 'variables');
end

fig = figure('Visible', 'off', 'Color', 'w');
hold on;
for k = 1:numel(resultados)
    plot(resultados{k}.t, resultados{k}.error, 'LineWidth', 1.5);
end
grid on;
xlabel('Tiempo [s]');
ylabel('Error e = q_d - q');
title('Ejercicio 7.2 - Comparacion del error de seguimiento');
legend('Caso a', 'Caso b', 'Caso c', 'Location', 'best');
guardar_figura_ej7(fig, fullfile(carpeta, 'comparacion_errores.png'));
close(fig);

texto = sprintf([ ...
    'EJERCICIO 7.2\n\n', ...
    'Control utilizado: solamente F1.\n\n', ...
    'Caso a: nR = 1e-15, Tp = 0.\n', ...
    'Se espera coincidencia entre qd y q.\n\n', ...
    'Caso b: nR = 1e-15, Tp = 10.\n', ...
    'La perturbacion no es compensada porque PID y F2 estan apagados.\n\n', ...
    'Caso c: nR = 0.5, Tp = 0.\n', ...
    'La inversion del modelo deja de ser exacta y aparece error.\n']);

escribir_texto_ej7(fullfile(carpeta, 'resumen.txt'), texto);

configurar_trayectoria_ej7(mdl, 'aceleracion');

if ~yaCargado
    close_system(mdl, 0);
end

fprintf('Ejercicio 7.2 completado: %s\n', carpeta);
end
