%% EJERCICIO 1 - POSITION-BASED VISUAL SERVOING (PBVS)
% Literales 1a, 1b, 1c y 1d del Capitulo 15.
%
% Este archivo usa directamente las clases y funciones del toolbox del
% libro. Las funciones propias necesarias para organizar la simulacion,
% el EKF y las figuras estan al final de este mismo archivo.
%
% Archivos seleccionados para el informe:
%   01_ej1a_lambda.png
%   02_ej1a_pose_ruido.png
%   03_ej1b_marcador.png
%   04_ej1c_intrinsecos.png
%   05_ej1d_ekf.png
%   resultados_ej1.csv
%   resultados_ej1.txt

%% CONFIGURACION AUTONOMA
% Permite ejecutar ej1.m directamente, sin pasar primero por main.m.
if ~exist('cfg', 'var') || ~isstruct(cfg)
    ARCHIVO = mfilename('fullpath');
    SCRIPTS = fileparts(ARCHIVO);
    ROOT = fileparts(SCRIPTS);

    addpath(SCRIPTS);

    cfg = struct;
    cfg.root = ROOT;
    cfg.scriptsDir = SCRIPTS;
    cfg.reportDir = fullfile(ROOT, 'Informe');
    cfg.figureVisible = 'off';
    cfg.exportResolution = 300;
    cfg.randomSeed = 15;
    cfg.maxIterations = 320;

    if ~isfolder(cfg.reportDir)
        mkdir(cfg.reportDir);
    end

    rng(cfg.randomSeed, 'twister');
end

fprintf('\n============================================================\n');
fprintf(' EJERCICIO 1 - POSITION-BASED VISUAL SERVOING\n');
fprintf('============================================================\n');

CARPETA = fullfile(cfg.reportDir, 'Ejercicio01_PBVS');
reiniciarCarpeta(CARPETA);

%% DATOS COMUNES

camVerdadera = crearCamara(8e-3, [512 512], 'camara verdadera');

% Cuatro puntos que forman un cuadrado de 0.5 m.
P = mkgrid(2, 0.5);

% Objetivo fijo en el origen del mundo.
T_W_G = se3();

% Relacion deseada: objetivo a 1 m frente a la camara.
T_Cd_G = se3([0 0 1], 'trvec');

% Pose inicial base de la camara respecto del mundo.
T_W_C0 = se3(rotmz(0.6), [1 1 -3]);

opcionesBase = struct;
opcionesBase.Lambda = 0.05;
opcionesBase.PixelNoise = 0;
opcionesBase.MaxIterations = cfg.maxIterations;
opcionesBase.Tolerance = 1e-5;
opcionesBase.TargetPose = T_W_G;
opcionesBase.RandomSeed = cfg.randomSeed;

% Filas de la tabla final.
filas = cell(0, 18);

%% =========================================================
% 1a) VARIAR POSE INICIAL, LAMBDA Y RUIDO
% ==========================================================

fprintf('1a) PBVS: pose inicial, lambda y ruido de pixel\n');

%% 1a.1 Variacion de lambda

lambdas = [0.02 0.05 0.15 0.30];
salidasLambda = cell(numel(lambdas), 1);

for i = 1:numel(lambdas)
    opciones = opcionesBase;
    opciones.Lambda = lambdas(i);
    opciones.RandomSeed = cfg.randomSeed + i;

    salida = simularPBVS( ...
        camVerdadera, camVerdadera, P, T_W_C0, T_Cd_G, opciones);

    salidasLambda{i} = salida;

    filas(end + 1, :) = crearFilaResultado( ...
        '1a', 'lambda', sprintf('lambda_%0.2f', lambdas(i)), ...
        salida, lambdas(i), 0, 8e-3, [512 512]); %#ok<SAGROW>
end

fig = figure( ...
    'Name', 'Ejercicio 1a - lambda', ...
    'Visible', cfg.figureVisible, ...
    'Position', [100 100 1200 760]);

tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

ax = nexttile;
hold(ax, 'on');
for i = 1:numel(lambdas)
    semilogy(ax, max(salidasLambda{i}.translationError, eps), ...
        'LineWidth', 1.3, ...
        'DisplayName', sprintf('lambda = %.2f', lambdas(i)));
end
grid(ax, 'on');
xlabel(ax, 'Iteracion');
ylabel(ax, 'Error traslacional (m)');
title(ax, 'Convergencia traslacional');
legend(ax, 'Location', 'best');

ax = nexttile;
hold(ax, 'on');
for i = 1:numel(lambdas)
    semilogy(ax, max(salidasLambda{i}.rotationError, eps), ...
        'LineWidth', 1.3, ...
        'DisplayName', sprintf('lambda = %.2f', lambdas(i)));
end
grid(ax, 'on');
xlabel(ax, 'Iteracion');
ylabel(ax, 'Error rotacional (rad)');
title(ax, 'Convergencia rotacional');
legend(ax, 'Location', 'best');

erroresLambda = zeros(numel(lambdas), 1);
iteracionesLambda = zeros(numel(lambdas), 1);
for i = 1:numel(lambdas)
    erroresLambda(i) = salidasLambda{i}.translationError(end);
    iteracionesLambda(i) = salidasLambda{i}.iterations;
end

ax = nexttile;
bar(ax, categorical(string(lambdas)), max(erroresLambda, 1e-12));
set(ax, 'YScale', 'log');
grid(ax, 'on');
xlabel(ax, 'lambda');
ylabel(ax, 'Error final (m)');
title(ax, 'Precision final');

ax = nexttile;
bar(ax, categorical(string(lambdas)), iteracionesLambda);
grid(ax, 'on');
xlabel(ax, 'lambda');
ylabel(ax, 'Iteraciones');
title(ax, 'Rapidez de convergencia');

guardarFigura(fig, fullfile(CARPETA, '01_ej1a_lambda.png'), cfg);

%% 1a.2 Variacion de pose inicial

poses = {
    se3(rotmz(0.25), [0.5 0.5 -2.2]), 'suave';
    se3(rotmz(0.95), [1.2 -0.7 -3.5]), 'oblicua';
    se3(eul2rotm([0.25 -0.20 1.10], 'ZYX'), [-1.1 0.7 -3.0]), ...
        'tridimensional'
    };

salidasPose = cell(size(poses, 1), 1);

for i = 1:size(poses, 1)
    opciones = opcionesBase;
    opciones.Lambda = 0.05;
    opciones.RandomSeed = cfg.randomSeed + 20 + i;

    salida = simularPBVS( ...
        camVerdadera, camVerdadera, P, poses{i, 1}, T_Cd_G, opciones);

    salidasPose{i} = salida;

    filas(end + 1, :) = crearFilaResultado( ...
        '1a', 'pose', poses{i, 2}, salida, 0.05, 0, ...
        8e-3, [512 512]); %#ok<SAGROW>
end

%% 1a.3 Variacion de ruido de pixel

nivelesRuido = [0 0.5 1.5 3.0];
salidasRuido = cell(numel(nivelesRuido), 1);

for i = 1:numel(nivelesRuido)
    opciones = opcionesBase;
    opciones.Lambda = 0.05;
    opciones.PixelNoise = nivelesRuido(i);
    opciones.RandomSeed = cfg.randomSeed + 40 + i;

    salida = simularPBVS( ...
        camVerdadera, camVerdadera, P, T_W_C0, T_Cd_G, opciones);

    salidasRuido{i} = salida;

    filas(end + 1, :) = crearFilaResultado( ...
        '1a', 'ruido', sprintf('sigma_%0.1f_px', nivelesRuido(i)), ...
        salida, 0.05, nivelesRuido(i), 8e-3, [512 512]); %#ok<SAGROW>
end

fig = figure( ...
    'Name', 'Ejercicio 1a - pose y ruido', ...
    'Visible', cfg.figureVisible, ...
    'Position', [100 100 1200 850]);

tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

for i = 1:3
    ax = nexttile;
    graficarTrayectorias(ax, salidasPose{i}, ...
        sprintf('Pose inicial: %s', poses{i, 2}));
end

errorRuido = zeros(numel(nivelesRuido), 1);
for i = 1:numel(nivelesRuido)
    errorRuido(i) = salidasRuido{i}.translationError(end);
end

ax = nexttile;
semilogy(ax, nivelesRuido, max(errorRuido, 1e-12), 'o-', ...
    'LineWidth', 1.5, 'MarkerSize', 7);
grid(ax, 'on');
xlabel(ax, 'Desviacion estandar del ruido (pixeles)');
ylabel(ax, 'Error traslacional final (m)');
title(ax, 'Efecto del ruido de pixel');

guardarFigura(fig, fullfile(CARPETA, '02_ej1a_pose_ruido.png'), cfg);

%% =========================================================
% 1b) PBVS CON MARCADOR FIDUCIAL PLANAR
% ==========================================================

fprintf('1b) PBVS respecto a un marcador fiducial planar\n');

% Se simulan las cuatro esquinas fisicas conocidas de un AprilTag.
% En una aplicacion real, readAprilTag entrega las esquinas observadas y la
% pose; el lazo PBVS posterior es el mismo.
ladoMarcador = 0.18;
Ptag = ladoMarcador / 2 * [ ...
    -1 -1 0;
     1 -1 0;
     1  1 0;
    -1  1 0];

T_W_Tag = se3( ...
    eul2rotm([0.10 -0.08 0.15], 'ZYX'), ...
    [0.20 -0.10 0.15]);

T_W_C0_Tag = se3( ...
    eul2rotm([0.18 -0.22 0.70], 'ZYX'), ...
    [0.9 0.55 -2.4]);

T_Cd_Tag = se3([0 0 0.65], 'trvec');

opciones = opcionesBase;
opciones.Lambda = 0.06;
opciones.PixelNoise = 0.35;
opciones.TargetPose = T_W_Tag;
opciones.RandomSeed = 152;

salidaTag = simularPBVS( ...
    camVerdadera, camVerdadera, Ptag, T_W_C0_Tag, T_Cd_Tag, opciones);

filas(end + 1, :) = crearFilaResultado( ...
    '1b', 'marcador', 'fiducial_planar', salidaTag, 0.06, 0.35, ...
    8e-3, [512 512]); %#ok<SAGROW>

fig = figure( ...
    'Name', 'Ejercicio 1b - marcador', ...
    'Visible', cfg.figureVisible, ...
    'Position', [100 100 1150 500]);

tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

ax = nexttile;
graficarTrayectorias(ax, salidaTag, ...
    'Trayectoria de las esquinas del marcador');

ax = nexttile;
yyaxis(ax, 'left');
semilogy(ax, max(salidaTag.translationError, eps), 'LineWidth', 1.4);
ylabel(ax, 'Error traslacional (m)');
yyaxis(ax, 'right');
semilogy(ax, max(salidaTag.rotationError, eps), 'LineWidth', 1.4);
ylabel(ax, 'Error rotacional (rad)');
grid(ax, 'on');
xlabel(ax, 'Iteracion');
title(ax, 'Convergencia con marcador fiducial');

guardarFigura(fig, fullfile(CARPETA, '03_ej1b_marcador.png'), cfg);

%% =========================================================
% 1c) MODELO DE CAMARA INCORRECTO PARA ESTIMAR LA POSE
% ==========================================================

fprintf('1c) Efecto de usar intrinsecos incorrectos en estpose\n');

modelos = {
    camVerdadera, 'correcto', 8e-3, [512 512];
    crearCamara(7.2e-3, [512 512], 'focal corta'), ...
        'focal_-10pct', 7.2e-3, [512 512];
    crearCamara(8.8e-3, [512 512], 'focal larga'), ...
        'focal_+10pct', 8.8e-3, [512 512];
    crearCamara(8e-3, [540 485], 'principal desplazado'), ...
        'principal_desplazado', 8e-3, [540 485];
    crearCamara(7.4e-3, [545 480], 'focal y principal'), ...
        'focal_y_pp', 7.4e-3, [545 480]
    };

salidasModelos = cell(size(modelos, 1), 1);
errorTransModelos = zeros(size(modelos, 1), 1);
errorRotModelos = zeros(size(modelos, 1), 1);

for i = 1:size(modelos, 1)
    opciones = opcionesBase;
    opciones.Lambda = 0.05;
    opciones.PixelNoise = 0;  % Aisla el efecto de calibracion.
    opciones.RandomSeed = 170 + i;

    salida = simularPBVS( ...
        camVerdadera, modelos{i, 1}, P, T_W_C0, T_Cd_G, opciones);

    salidasModelos{i} = salida;
    errorTransModelos(i) = salida.translationError(end);
    errorRotModelos(i) = salida.rotationError(end);

    filas(end + 1, :) = crearFilaResultado( ...
        '1c', 'modelo_camara', modelos{i, 2}, salida, 0.05, 0, ...
        modelos{i, 3}, modelos{i, 4}); %#ok<SAGROW>
end

fig = figure( ...
    'Name', 'Ejercicio 1c - intrinsecos', ...
    'Visible', cfg.figureVisible, ...
    'Position', [100 100 1150 500]);

tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nombresModelos = categorical(string(modelos(:, 2)));

ax = nexttile;
bar(ax, nombresModelos, max(errorTransModelos, 1e-12));
set(ax, 'YScale', 'log');
grid(ax, 'on');
xtickangle(ax, 30);
ylabel(ax, 'Error traslacional final (m)');
title(ax, 'Efecto sobre la posicion final');

ax = nexttile;
bar(ax, nombresModelos, max(errorRotModelos, 1e-12));
set(ax, 'YScale', 'log');
grid(ax, 'on');
xtickangle(ax, 30);
ylabel(ax, 'Error rotacional final (rad)');
title(ax, 'Efecto sobre la orientacion final');

guardarFigura(fig, fullfile(CARPETA, '04_ej1c_intrinsecos.png'), cfg);

%% =========================================================
% 1d) PBVS CON EKF PARA ESTIMAR LA POSE
% ==========================================================

fprintf('1d) PBVS con estimador EKF de pose\n');

opcionesEKF = struct;
opcionesEKF.Lambda = 0.05;
opcionesEKF.PixelNoise = 1.5;
opcionesEKF.MaxIterations = cfg.maxIterations;
opcionesEKF.Tolerance = 1e-5;
opcionesEKF.TargetPose = T_W_G;
opcionesEKF.ProcessStd = 4e-4;
opcionesEKF.InitialCovariance = 0.08;
opcionesEKF.RandomSeed = 191;

salidaEKF = simularPBVSEKF( ...
    camVerdadera, camVerdadera, P, T_W_C0, T_Cd_G, opcionesEKF);

filas(end + 1, :) = crearFilaResultado( ...
    '1d', 'ekf', 'estimacion_online', salidaEKF, 0.05, 1.5, ...
    8e-3, [512 512]); %#ok<SAGROW>

fig = figure( ...
    'Name', 'Ejercicio 1d - EKF', ...
    'Visible', cfg.figureVisible, ...
    'Position', [100 100 1200 800]);

tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

ax = nexttile;
graficarTrayectorias(ax, salidaEKF, ...
    'Trayectoria de caracteristicas con EKF');

ax = nexttile;
semilogy(ax, max(salidaEKF.estimationTranslationError, eps), ...
    'LineWidth', 1.4, 'DisplayName', 'traslacion');
hold(ax, 'on');
semilogy(ax, max(salidaEKF.estimationRotationError, eps), ...
    'LineWidth', 1.4, 'DisplayName', 'rotacion');
grid(ax, 'on');
xlabel(ax, 'Iteracion');
ylabel(ax, 'Error de estimacion');
title(ax, 'Error de pose estimada');
legend(ax, 'Location', 'best');

ax = nexttile;
semilogy(ax, max(salidaEKF.innovationNorm, eps), 'LineWidth', 1.4);
grid(ax, 'on');
xlabel(ax, 'Iteracion');
ylabel(ax, 'Norma de la innovacion');
title(ax, 'Residuo de medicion');

ax = nexttile;
semilogy(ax, max(salidaEKF.covarianceTrace, eps), 'LineWidth', 1.4);
grid(ax, 'on');
xlabel(ax, 'Iteracion');
ylabel(ax, 'tr(P)');
title(ax, 'Incertidumbre del EKF');

guardarFigura(fig, fullfile(CARPETA, '05_ej1d_ekf.png'), cfg);

%% =========================================================
% TABLA Y RESUMEN PARA EL INFORME
% ==========================================================

resultados = cell2table(filas, ...
    'VariableNames', { ...
    'Literal', ...
    'Experimento', ...
    'Caso', ...
    'Lambda', ...
    'SigmaPixel', ...
    'Focal_m', ...
    'u0_px', ...
    'v0_px', ...
    'Iteraciones', ...
    'Estado', ...
    'ErrorTraslacion_m', ...
    'ErrorRotacion_rad', ...
    'Xfinal_m', ...
    'Yfinal_m', ...
    'Zfinal_m', ...
    'YawFinal_rad', ...
    'PitchFinal_rad', ...
    'RollFinal_rad'});

resultados.Literal = string(resultados.Literal);
resultados.Experimento = string(resultados.Experimento);
resultados.Caso = string(resultados.Caso);
resultados.Estado = string(resultados.Estado);

writetable(resultados, fullfile(CARPETA, 'resultados_ej1.csv'));

[~, indiceRapido] = min(iteracionesLambda);
[~, indicePreciso] = min(erroresLambda);

resumen = sprintf([ ...
    'EJERCICIO 1 - POSITION-BASED VISUAL SERVOING\n\n' ...
    'Archivos graficos seleccionados para el informe: 5.\n\n' ...
    '1a) Variacion de parametros\n' ...
    '  Lambda con menos iteraciones: %.2f (%d iteraciones).\n' ...
    '  Lambda con menor error traslacional final: %.2f (%.6g m).\n' ...
    '  El archivo 02_ej1a_pose_ruido.png muestra la dependencia con la pose\n' ...
    '  inicial y el deterioro de precision al aumentar el ruido de pixel.\n\n' ...
    '1b) Marcador fiducial\n' ...
    '  Estado: %s. Iteraciones: %d.\n' ...
    '  Error final: %.6g m y %.6g rad.\n' ...
    '  Se emplearon las cuatro esquinas conocidas de un marcador de %.3f m.\n\n' ...
    '1c) Intrinsecos incorrectos\n' ...
    '  El CSV contiene el error final para focal y punto principal incorrectos.\n' ...
    '  La figura 04_ej1c_intrinsecos.png resume el sesgo final.\n\n' ...
    '1d) EKF-PBVS\n' ...
    '  Estado: %s. Iteraciones: %d.\n' ...
    '  Error final del control: %.6g m y %.6g rad.\n' ...
    '  Traza final de covarianza: %.6g.\n' ...
    '  Norma final de innovacion: %.6g.\n\n' ...
    'La tabla completa de valores numericos se encuentra en resultados_ej1.csv.\n'], ...
    lambdas(indiceRapido), iteracionesLambda(indiceRapido), ...
    lambdas(indicePreciso), erroresLambda(indicePreciso), ...
    char(salidaTag.status), salidaTag.iterations, ...
    salidaTag.translationError(end), salidaTag.rotationError(end), ...
    ladoMarcador, ...
    char(salidaEKF.status), salidaEKF.iterations, ...
    salidaEKF.translationError(end), salidaEKF.rotationError(end), ...
    salidaEKF.covarianceTrace(end), salidaEKF.innovationNorm(end));

escribirTexto(fullfile(CARPETA, 'resultados_ej1.txt'), resumen);

fprintf('\nEjercicio 1 completado.\n');
fprintf('Se generaron solamente 5 figuras, 1 CSV y 1 TXT en:\n');
fprintf('  %s\n', CARPETA);

%% =========================================================
% FUNCIONES LOCALES
% ==========================================================

function cam = crearCamara(focal, puntoPrincipal, nombre)
%CREARCAMARA Crea una camara central con parametros explicitos.
    cam = CentralCamera( ...
        'name', nombre, ...
        'focal', focal, ...
        'pixel', [10e-6 10e-6], ...
        'resolution', [1024 1024], ...
        'center', puntoPrincipal, ...
        'pose', se3());
end

function salida = simularPBVS(camVerdadera, camModelo, P, T0, T_Cd_G, opciones)
%SIMULARPBVS Implementa el lazo PBVS presentado en el libro.

    rng(opciones.RandomSeed, 'twister');

    Tcam = se3(T0);
    T_W_G = se3(opciones.TargetPose);
    T_Cd_G = se3(T_Cd_G);

    % Pose absoluta deseada de la camara.
    TcamDeseada = T_W_G * T_Cd_G.inv();

    numeroPuntos = size(P, 1);
    maxIter = opciones.MaxIterations;

    uvHist = nan(maxIter, 2 * numeroPuntos);
    incrementoHist = nan(maxIter, 6);
    errorTras = nan(maxIter, 1);
    errorRot = nan(maxIter, 1);

    estado = 'max_iterations';
    mensaje = '';

    for k = 1:maxIter
        uvVerdadera = camVerdadera.project( ...
            P, 'pose', Tcam, 'objpose', T_W_G);

        uvMedida = uvVerdadera + ...
            opciones.PixelNoise * randn(size(uvVerdadera));

        if any(~isfinite(uvMedida), 'all')
            estado = 'feature_not_visible';
            mensaje = 'Se obtuvo una coordenada de imagen no finita.';
            break;
        end

        try
            T_Ce_G = estimarPoseSinAdvertencia(camModelo, P, uvMedida);
        catch ME
            estado = 'pose_estimation_failed';
            mensaje = ME.message;
            break;
        end

        % Error de pose relativo y movimiento incremental.
        T_delta = T_Ce_G * T_Cd_G.inv();
        T_inc = interp(se3, T_delta, opciones.Lambda);
        incremento = tform2delta(T_inc);

        Tnueva = Tcam * T_inc;
        matrizNueva = Tnueva.tform;
        Tcam = se3(tformnorm(matrizNueva));

        [errorT, errorR] = medirErrorPose(Tcam, TcamDeseada);

        uvHist(k, :) = reshape(uvMedida', 1, []);
        incrementoHist(k, :) = incremento(:)';
        errorTras(k) = errorT;
        errorRot(k) = errorR;

        if norm(incremento) < opciones.Tolerance
            estado = 'converged';
            break;
        end
    end

    ultimo = find(isfinite(errorTras), 1, 'last');
    if isempty(ultimo)
        error('Capitulo15:PBVS', ...
            'PBVS no completo ninguna iteracion valida: %s', mensaje);
    end

    salida = struct;
    salida.status = estado;
    salida.message = mensaje;
    salida.iterations = ultimo;
    salida.Tfinal = Tcam;
    salida.Tdesired = TcamDeseada;
    salida.uv = uvHist(1:ultimo, :);
    salida.velocity = incrementoHist(1:ultimo, :);
    salida.translationError = errorTras(1:ultimo);
    salida.rotationError = errorRot(1:ultimo);
    salida.desiredImage = camVerdadera.project( ...
        P, 'pose', TcamDeseada, 'objpose', T_W_G);
end

function salida = simularPBVSEKF(camVerdadera, camModelo, P, T0, T_Cd_G, opciones)
%SIMULARPBVSEKF PBVS con pose relativa estimada por un EKF.

    rng(opciones.RandomSeed, 'twister');

    Tcam = se3(T0);
    T_W_G = se3(opciones.TargetPose);
    T_Cd_G = se3(T_Cd_G);
    TcamDeseada = T_W_G * T_Cd_G.inv();

    numeroPuntos = size(P, 1);
    maxIter = opciones.MaxIterations;

    uvInicial = camVerdadera.project( ...
        P, 'pose', Tcam, 'objpose', T_W_G);
    uvInicial = uvInicial + ...
        opciones.PixelNoise * randn(size(uvInicial));

    T_est = estimarPoseSinAdvertencia(camModelo, P, uvInicial);
    x = se3AEstado(T_est);

    Pk = eye(6) * opciones.InitialCovariance^2;
    Q = eye(6) * opciones.ProcessStd^2;
    Rmed = eye(2 * numeroPuntos) * max(opciones.PixelNoise, 1e-3)^2;

    uvHist = nan(maxIter, 2 * numeroPuntos);
    incrementoHist = nan(maxIter, 6);
    errorTras = nan(maxIter, 1);
    errorRot = nan(maxIter, 1);
    errorEstTras = nan(maxIter, 1);
    errorEstRot = nan(maxIter, 1);
    trazaCov = nan(maxIter, 1);
    normaInnovacion = nan(maxIter, 1);

    estado = 'max_iterations';

    for k = 1:maxIter
        uvVerdadera = camVerdadera.project( ...
            P, 'pose', Tcam, 'objpose', T_W_G);

        uvMedida = uvVerdadera + ...
            opciones.PixelNoise * randn(size(uvVerdadera));

        z = reshape(uvMedida', [], 1);

        h = medicionImagen(x, camModelo, P);
        H = jacobianoNumerico( ...
            @(xx) medicionImagen(xx, camModelo, P), x);

        S = H * Pk * H' + Rmed;
        S = (S + S') / 2 + 1e-9 * eye(size(S));

        K = (Pk * H') / S;
        innovacion = z - h;

        xActualizado = x + K * innovacion;

        I6 = eye(6);
        PActualizada = ...
            (I6 - K * H) * Pk * (I6 - K * H)' + K * Rmed * K';
        PActualizada = (PActualizada + PActualizada') / 2;

        T_est_actualizada = estadoASe3(xActualizado);

        T_delta = T_est_actualizada * T_Cd_G.inv();
        T_inc = interp(se3, T_delta, opciones.Lambda);
        incremento = tform2delta(T_inc);

        Tnueva = Tcam * T_inc;
        matrizNueva = Tnueva.tform;
        Tcam = se3(tformnorm(matrizNueva));

        % Prediccion del estado relativo despues del movimiento de camara.
        transicion = @(xx) se3AEstado(T_inc.inv() * estadoASe3(xx));
        F = jacobianoNumerico(transicion, xActualizado);

        x = transicion(xActualizado);
        Pk = F * PActualizada * F' + Q;
        Pk = (Pk + Pk') / 2;

        T_C_G_verdadera = Tcam.inv() * T_W_G;
        T_est_predicha = estadoASe3(x);

        [errorT, errorR] = medirErrorPose(Tcam, TcamDeseada);
        [errorET, errorER] = medirErrorPose( ...
            T_est_predicha, T_C_G_verdadera);

        uvHist(k, :) = reshape(uvMedida', 1, []);
        incrementoHist(k, :) = incremento(:)';
        errorTras(k) = errorT;
        errorRot(k) = errorR;
        errorEstTras(k) = errorET;
        errorEstRot(k) = errorER;
        trazaCov(k) = trace(Pk);
        normaInnovacion(k) = norm(innovacion);

        if norm(incremento) < opciones.Tolerance
            estado = 'converged';
            break;
        end
    end

    ultimo = find(isfinite(trazaCov), 1, 'last');
    if isempty(ultimo)
        error('Capitulo15:EKF', ...
            'El EKF no completo ninguna iteracion valida.');
    end

    salida = struct;
    salida.status = estado;
    salida.iterations = ultimo;
    salida.Tfinal = Tcam;
    salida.Tdesired = TcamDeseada;
    salida.uv = uvHist(1:ultimo, :);
    salida.velocity = incrementoHist(1:ultimo, :);
    salida.translationError = errorTras(1:ultimo);
    salida.rotationError = errorRot(1:ultimo);
    salida.estimationTranslationError = errorEstTras(1:ultimo);
    salida.estimationRotationError = errorEstRot(1:ultimo);
    salida.covarianceTrace = trazaCov(1:ultimo);
    salida.innovationNorm = normaInnovacion(1:ultimo);
    salida.desiredImage = camVerdadera.project( ...
        P, 'pose', TcamDeseada, 'objpose', T_W_G);
end

function T = estimarPoseSinAdvertencia(cam, P, uv)
%ESTIMARPOSESINADVERTENCIA Estima la pose y silencia solo avisos numericos
% esperables del algoritmo PnP planar.

    estado1 = warning('query', 'MATLAB:nearlySingularMatrix');
    estado2 = warning('query', 'MATLAB:singularMatrix');
    warning('off', 'MATLAB:nearlySingularMatrix');
    warning('off', 'MATLAB:singularMatrix');

    restaurar = onCleanup(@() restaurarAdvertencias(estado1, estado2)); %#ok<NASGU>

    T = se3(cam.estpose(P, uv));
end

function restaurarAdvertencias(estado1, estado2)
%RESTAURARADVERTENCIAS Restaura los estados previos de warning.
    warning(estado1);
    warning(estado2);
end

function [errorTraslacion, errorRotacion] = medirErrorPose(Tactual, Tdeseada)
%MEDIRERRORPOSE Calcula los errores traslacional y rotacional.
    Tactual = se3(Tactual);
    Tdeseada = se3(Tdeseada);

    Terror = Tactual.inv() * Tdeseada;
    delta = tform2delta(Terror);

    errorRotacion = norm(delta(1:3));
    errorTraslacion = norm(delta(4:6));
end

function fila = crearFilaResultado(literal, experimento, caso, salida, ...
        lambda, sigma, focal, puntoPrincipal)
%CREARFILARESULTADO Crea una fila homogenea para el CSV final.

    posicion = salida.Tfinal.trvec;
    ypr = rotm2eul(salida.Tfinal.rotm, 'ZYX');

    fila = { ...
        literal, ...
        experimento, ...
        caso, ...
        lambda, ...
        sigma, ...
        focal, ...
        puntoPrincipal(1), ...
        puntoPrincipal(2), ...
        salida.iterations, ...
        salida.status, ...
        salida.translationError(end), ...
        salida.rotationError(end), ...
        posicion(1), ...
        posicion(2), ...
        posicion(3), ...
        ypr(1), ...
        ypr(2), ...
        ypr(3)};
end

function graficarTrayectorias(ax, salida, titulo)
%GRAFICARTRAYECTORIAS Dibuja las trayectorias de puntos en la imagen.

    hold(ax, 'on');

    numeroPuntos = size(salida.uv, 2) / 2;

    for i = 1:numeroPuntos
        u = salida.uv(:, 2 * i - 1);
        v = salida.uv(:, 2 * i);
        plot(ax, u, v, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    end

    inicial = reshape(salida.uv(1, :), 2, [])';
    final = reshape(salida.uv(end, :), 2, [])';
    deseada = salida.desiredImage;

    plot(ax, inicial(:, 1), inicial(:, 2), 'o', ...
        'LineWidth', 1.2, 'DisplayName', 'inicio');
    plot(ax, deseada(:, 1), deseada(:, 2), 'p', ...
        'LineWidth', 1.2, 'DisplayName', 'deseado');
    plot(ax, final(:, 1), final(:, 2), 's', ...
        'LineWidth', 1.2, 'DisplayName', 'final');

    set(ax, 'YDir', 'reverse');
    axis(ax, 'equal');
    xlim(ax, [0 1024]);
    ylim(ax, [0 1024]);
    grid(ax, 'on');
    xlabel(ax, 'u (pixeles)');
    ylabel(ax, 'v (pixeles)');
    title(ax, titulo);
    legend(ax, 'Location', 'best');
end

function y = medicionImagen(x, cam, P)
%MEDICIONIMAGEN Proyeccion de los puntos para el estado EKF.
    T_C_G = estadoASe3(x);
    uv = cam.project(P, 'pose', se3(), 'objpose', T_C_G);
    y = reshape(uv', [], 1);
end

function J = jacobianoNumerico(funcion, x)
%JACOBIANONUMERICO Diferencias centrales para el EKF.
    y0 = funcion(x);
    J = zeros(numel(y0), numel(x));

    pasos = [1e-5 1e-5 1e-5 2e-6 2e-6 2e-6]';

    for i = 1:numel(x)
        xp = x;
        xm = x;
        xp(i) = xp(i) + pasos(i);
        xm(i) = xm(i) - pasos(i);
        J(:, i) = (funcion(xp) - funcion(xm)) / (2 * pasos(i));
    end
end

function x = se3AEstado(T)
%SE3AESTADO Convierte se3 a [tx ty tz rx ry rz].
    T = se3(T);
    traslacion = T.trvec;
    rotacion = logSO3(T.rotm);
    x = [traslacion(:); rotacion(:)];
end

function T = estadoASe3(x)
%ESTADOASE3 Convierte [tx ty tz rx ry rz] a se3.
    x = x(:);
    R = expSO3(x(4:6));
    T = se3(R, x(1:3)');
end

function R = expSO3(vectorRotacion)
%EXPSO3 Formula de Rodrigues.
    vectorRotacion = vectorRotacion(:);
    theta = norm(vectorRotacion);

    if theta < 1e-12
        R = eye(3) + matrizSkew(vectorRotacion);
        return;
    end

    K = matrizSkew(vectorRotacion / theta);
    R = eye(3) + sin(theta) * K + (1 - cos(theta)) * (K * K);
end

function vectorRotacion = logSO3(R)
%LOGSO3 Logaritmo de una matriz de rotacion.

    [U, ~, V] = svd(R);
    R = U * diag([1 1 det(U * V')]) * V';

    cosTheta = max(-1, min(1, (trace(R) - 1) / 2));
    theta = acos(cosTheta);

    if theta < 1e-10
        vectorRotacion = 0.5 * [ ...
            R(3, 2) - R(2, 3);
            R(1, 3) - R(3, 1);
            R(2, 1) - R(1, 2)];
        return;
    end

    if abs(pi - theta) < 1e-6
        A = (R + eye(3)) / 2;
        eje = sqrt(max(diag(A), 0));
        [~, indice] = max(eje);

        if eje(indice) > 1e-8
            if indice == 1
                eje(2) = R(1, 2) / (2 * eje(1));
                eje(3) = R(1, 3) / (2 * eje(1));
            elseif indice == 2
                eje(1) = R(1, 2) / (2 * eje(2));
                eje(3) = R(2, 3) / (2 * eje(2));
            else
                eje(1) = R(1, 3) / (2 * eje(3));
                eje(2) = R(2, 3) / (2 * eje(3));
            end
        end

        if norm(eje) < eps
            eje = [1; 0; 0];
        else
            eje = eje / norm(eje);
        end

        vectorRotacion = theta * eje;
        return;
    end

    vectorRotacion = theta / (2 * sin(theta)) * [ ...
        R(3, 2) - R(2, 3);
        R(1, 3) - R(3, 1);
        R(2, 1) - R(1, 2)];
end

function S = matrizSkew(v)
%MATRIZSKEW Matriz antisimetrica de un vector de tres elementos.
    v = v(:);
    S = [ ...
         0    -v(3)  v(2);
         v(3)  0    -v(1);
        -v(2)  v(1)  0];
end

function guardarFigura(figura, archivo, cfg)
%GUARDARFIGURA Exporta una sola imagen PNG y cierra la figura.
    exportgraphics(figura, archivo, ...
        'Resolution', cfg.exportResolution);
    close(figura);
end

function reiniciarCarpeta(carpeta)
%REINICIARCARPETA Elimina resultados anteriores del ejercicio.
    if isfolder(carpeta)
        rmdir(carpeta, 's');
    end
    mkdir(carpeta);
end

function escribirTexto(archivo, contenido)
%ESCRIBIRTEXTO Guarda texto UTF-8.
    fid = fopen(archivo, 'w', 'n', 'UTF-8');
    if fid < 0
        error('Capitulo15:Archivo', 'No se pudo crear: %s', archivo);
    end
    limpieza = onCleanup(@() fclose(fid)); %#ok<NASGU>
    fprintf(fid, '%s', contenido);
end
