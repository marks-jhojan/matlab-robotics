function ejecutar_ejercicio_71()
%EJECUTAR_EJERCICIO_71 Exporta el modelo y valida el control F1 ideal.

[mdl, rutaModelo, raiz] = obtener_modelo_ej7();
carpeta = fullfile(raiz, 'resultados', 'Ejercicio_7_1');
if ~exist(carpeta, 'dir')
    mkdir(carpeta);
end

yaCargado = bdIsLoaded(mdl);
load_system(rutaModelo);

configurar_trayectoria_ej7(mdl, 'aceleracion');

variables = struct( ...
    'J', 1, 'B', 10, 'K', 1, ...
    'nR', 1e-15, ...
    'Kp', 1, 'Ki', 0, 'Kd', 0.2, ...
    'actF1', 1, 'actPID', 0, 'actF2', 0, ...
    'Tp', 0, ...
    'tStep', 1, 'Aacc', 1);

resultado = simular_modelo_ej7(mdl, variables, 10);

grafica_respuesta_ej7(resultado, ...
    'Ejercicio 7.1 - Validacion del control por prealimentacion', ...
    fullfile(carpeta, 'respuesta_validacion_F1.png'));

t = resultado.t;
qd = resultado.qd;
q = resultado.q;
error_seguimiento = resultado.error;
save(fullfile(carpeta, 'datos_validacion_F1.mat'), ...
    't', 'qd', 'q', 'error_seguimiento', 'variables');

exportar_diagrama_ej7(mdl, fullfile(carpeta, 'modelo_general.png'));

subsistemas = {
    'F1', 'subsistema_F1.png'
    'PID', 'subsistema_PID.png'
    'F2', 'subsistema_F2.png'
    'Motor', 'subsistema_Motor.png'
    'Articulacion', 'subsistema_Articulacion.png'
    'Trayectoria_Parabolica', 'trayectoria_parabolica.png'
};

for k = 1:size(subsistemas, 1)
    rutaSub = [mdl '/' subsistemas{k, 1}];
    if getSimulinkBlockHandle(rutaSub) ~= -1
        exportar_diagrama_ej7(rutaSub, ...
            fullfile(carpeta, subsistemas{k, 2}));
    end
end

texto = sprintf([ ...
    'EJERCICIO 7.1\n\n', ...
    'Modelo general de control monoarticular.\n', ...
    'Configuracion de validacion:\n', ...
    'F1 = activado\nPID = desactivado\nF2 = desactivado\n', ...
    'J = 1\nB = 10\nK = 1\nnR = 1e-15\nTp = 0\n\n', ...
    'En condiciones ideales, q debe coincidir con qd.\n']);

escribir_texto_ej7(fullfile(carpeta, 'resumen.txt'), texto);

configurar_trayectoria_ej7(mdl, 'aceleracion');

if ~yaCargado
    close_system(mdl, 0);
end

fprintf('Ejercicio 7.1 completado: %s\n', carpeta);
end
