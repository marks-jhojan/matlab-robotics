%% EJERCICIO 7 - VISUAL SERVO END-POINT OPEN-LOOP
% Resuelve los literales 7a, 7b, 7c y 7d de la Seccion 15.3.2.
%
% Una camara permanece fija y observa simultaneamente:
%   - un grupo de puntos unido rigidamente al efector final;
%   - otro grupo equivalente unido al objeto objetivo.
%
% Literales:
%   7a) PBVS end-point open-loop.
%   7b) PBVS usando un modelo de camara incorrecto para estpose.
%   7c) IBVS end-point open-loop.
%   7d) IBVS usando un modelo de camara incorrecto para el Jacobiano.
%
% Resultados:
%   Informe/Ejercicio07_OpenLoop/
%       01_ej7a_pbvs_open_loop.png
%       02_ej7b_pbvs_modelo_camara.png
%       03_ej7c_ibvs_open_loop.png
%       04_ej7d_ibvs_modelo_camara.png
%       resultados_ej7.csv
%       resultados_ej7.txt

%% CONFIGURACION AUTONOMA

if ~exist("cfg", "var") || ~isstruct(cfg)

    SCRIPT_FILE = mfilename("fullpath");
    SCRIPTS_DIR = fileparts(SCRIPT_FILE);
    ROOT = fileparts(SCRIPTS_DIR);

    cfg = struct;
    cfg.root = ROOT;
    cfg.scriptsDir = SCRIPTS_DIR;
    cfg.reportDir = fullfile(ROOT, "Informe");
    cfg.figureVisible = "on";
    cfg.exportResolution = 220;
    cfg.randomSeed = 15;
    cfg.maxIterations = 320;

    rng(cfg.randomSeed, "twister");
end

fprintf("\n============================================================\n");
fprintf(" EJERCICIO 7 - END-POINT OPEN-LOOP\n");
fprintf("============================================================\n");

%% CARPETA DE RESULTADOS

if ~isfolder(cfg.reportDir)
    mkdir(cfg.reportDir);
end

folder = fullfile( ...
    cfg.reportDir, ...
    "Ejercicio07_OpenLoop");

% Al ejecutar ej7 directamente se limpia solo su propia carpeta.
if isfolder(folder)
    rmdir(folder, "s");
end

mkdir(folder);

%% CAMARA FIJA Y GEOMETRIA DEL PROBLEMA

camVerdadera = crearCamara( ...
    8e-3, ...
    [512 512], ...
    "camara verdadera");

% La camara esta fija y coincide con el sistema mundo.
T_W_C = se3();

% Grupo de seis puntos no coplanares. La configuracion no coplanar
% evita la ambiguedad numerica del problema PnP planar.
Pmarca = [
    -0.12 -0.12  0.00
     0.12 -0.12  0.00
     0.12  0.12  0.00
    -0.12  0.12  0.00
     0.06 -0.04  0.08
    -0.05  0.07  0.05
    ];

% Pose fija del objeto objetivo respecto del mundo/camara.
T_W_G = se3( ...
    eul2rotm([0.10 -0.08 0.05], "ZYX"), ...
    [0.10 -0.05 3.00]);

% Pose inicial del efector final.
T_W_E0 = se3( ...
    eul2rotm([-0.25 0.18 -0.12], "ZYX"), ...
    [-0.45 0.35 2.10]);

% El objetivo es hacer coincidir el marco del efector con el marco
% del objeto. Por tanto la pose relativa deseada es la identidad.
T_Ed_G = se3();

% Pose absoluta deseada del efector:
%   W_T_G = W_T_Ed * Ed_T_G
T_W_Ed = T_W_G * T_Ed_G.inv();

% Proyeccion fija de los puntos del objeto objetivo.
pGoal = normalizarPuntos( ...
    camVerdadera.project( ...
    Pmarca, ...
    objpose=T_W_G));

% Modelos usados en 7b y 7d.
modelos = {
    camVerdadera, ...
    "correcto", ...
    8e-3, ...
    [512 512];

    crearCamara(7.2e-3, [512 512], "focal -10 por ciento"), ...
    "focal_-10pct", ...
    7.2e-3, ...
    [512 512];

    crearCamara(8e-3, [545 480], "principal desplazado"), ...
    "principal_desplazado", ...
    8e-3, ...
    [545 480];

    crearCamara(7.4e-3, [545 480], "focal y principal"), ...
    "focal_y_pp", ...
    7.4e-3, ...
    [545 480]
    };

filasResultados = cell(0, 1);

%% =========================================================
% 7a) PBVS END-POINT OPEN-LOOP
% ==========================================================

fprintf("7a) PBVS end-point open-loop\n");

opcionesPBVS = struct;
opcionesPBVS.Lambda = 0.10;
opcionesPBVS.MaxIterations = 180;
opcionesPBVS.PixelNoise = 0;
opcionesPBVS.StopTranslation = 2e-4;
opcionesPBVS.StopRotation = 2e-4;
opcionesPBVS.RandomSeed = 701;

outPBVS = simularPBVSOpenLoop( ...
    camVerdadera, ...
    camVerdadera, ...
    Pmarca, ...
    T_W_E0, ...
    T_W_G, ...
    T_Ed_G, ...
    opcionesPBVS);

filasResultados{end + 1, 1} = crearFila( ...
    "7a", ...
    "PBVS", ...
    "correcto", ...
    outPBVS, ...
    8e-3, ...
    [512 512]); %#ok<SAGROW>

fig = figure( ...
    Name="ej7a_pbvs_open_loop", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 850]);

tl = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

ax = nexttile(tl);
dibujarTrayectoriasImagen( ...
    ax, ...
    outPBVS.pHistory, ...
    pGoal, ...
    "Caracteristicas del efector y del objetivo");

ax = nexttile(tl);
semilogy( ...
    ax, ...
    max(outPBVS.trueTranslationError, 1e-12), ...
    LineWidth=1.4, ...
    DisplayName="traslacion verdadera");
hold(ax, "on");
semilogy( ...
    ax, ...
    max(outPBVS.trueRotationError, 1e-12), ...
    LineWidth=1.4, ...
    DisplayName="rotacion verdadera");
semilogy( ...
    ax, ...
    max(outPBVS.controlTranslationError, 1e-12), ...
    "--", ...
    LineWidth=1.2, ...
    DisplayName="error usado por control");
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Error de pose");
title(ax, "Convergencia de la pose relativa");
legend(ax, Location="best");

ax = nexttile(tl);
dibujarTrayectoria3D( ...
    ax, ...
    outPBVS.positionHistory, ...
    T_W_E0, ...
    T_W_Ed, ...
    T_W_G, ...
    "Trayectoria del efector final");

ax = nexttile(tl);
plot( ...
    ax, ...
    outPBVS.commandNorm, ...
    LineWidth=1.4);
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Norma del incremento");
title(ax, "Comando PBVS");

title( ...
    tl, ...
    "Literal 7a: PBVS end-point open-loop");

guardarFigura( ...
    fig, ...
    fullfile(folder, "01_ej7a_pbvs_open_loop.png"), ...
    cfg);

%% =========================================================
% 7b) PBVS CON MODELO DE CAMARA INCORRECTO
% ==========================================================

fprintf("7b) PBVS con modelo de camara incorrecto\n");

runsPBVSModelos = cell(size(modelos, 1), 1);
errorTPBVS = zeros(size(modelos, 1), 1);
errorRPBVS = zeros(size(modelos, 1), 1);
iterPBVS = zeros(size(modelos, 1), 1);
residuoControlPBVS = zeros(size(modelos, 1), 1);

for i = 1:size(modelos, 1)

    opcionesPBVS.RandomSeed = 720 + i;

    out = simularPBVSOpenLoop( ...
        camVerdadera, ...
        modelos{i, 1}, ...
        Pmarca, ...
        T_W_E0, ...
        T_W_G, ...
        T_Ed_G, ...
        opcionesPBVS);

    runsPBVSModelos{i} = out;
    errorTPBVS(i) = out.finalTrueTranslationError;
    errorRPBVS(i) = out.finalTrueRotationError;
    iterPBVS(i) = out.iterations;
    residuoControlPBVS(i) = out.finalControlTranslationError;

    filasResultados{end + 1, 1} = crearFila( ...
        "7b", ...
        "PBVS", ...
        modelos{i, 2}, ...
        out, ...
        modelos{i, 3}, ...
        modelos{i, 4}); %#ok<SAGROW>
end

fig = figure( ...
    Name="ej7b_pbvs_modelo_camara", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 780]);

tl = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

etiquetasModelos = categorical(string(modelos(:, 2)));

ax = nexttile(tl);
bar(ax, etiquetasModelos, max(errorTPBVS, 1e-12));
set(ax, YScale="log");
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Error final (m)");
title(ax, "Error traslacional relativo verdadero");

ax = nexttile(tl);
bar(ax, etiquetasModelos, max(errorRPBVS, 1e-12));
set(ax, YScale="log");
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Error final (rad)");
title(ax, "Error rotacional relativo verdadero");

ax = nexttile(tl);
bar(ax, etiquetasModelos, iterPBVS);
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Iteraciones");
title(ax, "Rapidez de convergencia estimada");

ax = nexttile(tl);
bar(ax, etiquetasModelos, max(residuoControlPBVS, 1e-12));
set(ax, YScale="log");
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Error estimado final (m)");
title(ax, "Error que observa el controlador");

title( ...
    tl, ...
    "Literal 7b: sensibilidad del PBVS a la calibracion");

guardarFigura( ...
    fig, ...
    fullfile(folder, "02_ej7b_pbvs_modelo_camara.png"), ...
    cfg);

%% =========================================================
% 7c) IBVS END-POINT OPEN-LOOP
% ==========================================================

fprintf("7c) IBVS end-point open-loop\n");

opcionesIBVS = struct;
opcionesIBVS.Gain = 0.08;
opcionesIBVS.MaxIterations = 220;
opcionesIBVS.Vmax = 0.08;
opcionesIBVS.StopRMS = 0.30;
opcionesIBVS.RandomSeed = 751;

outIBVS = simularIBVSOpenLoop( ...
    camVerdadera, ...
    camVerdadera, ...
    Pmarca, ...
    T_W_E0, ...
    T_W_G, ...
    T_Ed_G, ...
    opcionesIBVS);

filasResultados{end + 1, 1} = crearFila( ...
    "7c", ...
    "IBVS", ...
    "correcto", ...
    outIBVS, ...
    8e-3, ...
    [512 512]); %#ok<SAGROW>

fig = figure( ...
    Name="ej7c_ibvs_open_loop", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 850]);

tl = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

ax = nexttile(tl);
dibujarTrayectoriasImagen( ...
    ax, ...
    outIBVS.pHistory, ...
    pGoal, ...
    "Movimiento de los puntos del efector");

ax = nexttile(tl);
semilogy( ...
    ax, ...
    max(outIBVS.featureRMSHistory, 1e-10), ...
    LineWidth=1.4, ...
    DisplayName="error de imagen");
hold(ax, "on");
semilogy( ...
    ax, ...
    max(outIBVS.trueTranslationError, 1e-10), ...
    LineWidth=1.4, ...
    DisplayName="error traslacional (m)");
semilogy( ...
    ax, ...
    max(outIBVS.trueRotationError, 1e-10), ...
    LineWidth=1.4, ...
    DisplayName="error rotacional (rad)");
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Error");
title(ax, "Convergencia IBVS");
legend(ax, Location="best");

ax = nexttile(tl);
dibujarTrayectoria3D( ...
    ax, ...
    outIBVS.positionHistory, ...
    T_W_E0, ...
    T_W_Ed, ...
    T_W_G, ...
    "Trayectoria cartesiana del efector");

ax = nexttile(tl);
yyaxis(ax, "left");
plot( ...
    ax, ...
    outIBVS.commandNorm, ...
    LineWidth=1.4);
ylabel(ax, "Norma de velocidad");
yyaxis(ax, "right");
semilogy( ...
    ax, ...
    max(outIBVS.conditionHistory, 1), ...
    LineWidth=1.3);
ylabel(ax, "Condicion de J");
grid(ax, "on");
xlabel(ax, "Iteracion");
title(ax, "Comando y condicionamiento");

title( ...
    tl, ...
    "Literal 7c: IBVS end-point open-loop");

guardarFigura( ...
    fig, ...
    fullfile(folder, "03_ej7c_ibvs_open_loop.png"), ...
    cfg);

%% =========================================================
% 7d) IBVS CON MODELO DE CAMARA INCORRECTO
% ==========================================================

fprintf("7d) IBVS con modelo de camara incorrecto para el Jacobiano\n");

runsIBVSModelos = cell(size(modelos, 1), 1);
errorTIBVS = zeros(size(modelos, 1), 1);
errorRIBVS = zeros(size(modelos, 1), 1);
errorImagenIBVS = zeros(size(modelos, 1), 1);
iterIBVS = zeros(size(modelos, 1), 1);
maxVelIBVS = zeros(size(modelos, 1), 1);

for i = 1:size(modelos, 1)

    opcionesIBVS.RandomSeed = 770 + i;

    out = simularIBVSOpenLoop( ...
        camVerdadera, ...
        modelos{i, 1}, ...
        Pmarca, ...
        T_W_E0, ...
        T_W_G, ...
        T_Ed_G, ...
        opcionesIBVS);

    runsIBVSModelos{i} = out;
    errorTIBVS(i) = out.finalTrueTranslationError;
    errorRIBVS(i) = out.finalTrueRotationError;
    errorImagenIBVS(i) = out.finalFeatureRMS;
    iterIBVS(i) = out.iterations;
    maxVelIBVS(i) = max(out.commandNorm);

    filasResultados{end + 1, 1} = crearFila( ...
        "7d", ...
        "IBVS", ...
        modelos{i, 2}, ...
        out, ...
        modelos{i, 3}, ...
        modelos{i, 4}); %#ok<SAGROW>
end

fig = figure( ...
    Name="ej7d_ibvs_modelo_camara", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 780]);

tl = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

ax = nexttile(tl);
bar(ax, etiquetasModelos, max(errorImagenIBVS, 1e-12));
set(ax, YScale="log");
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Error RMS final (pixeles)");
title(ax, "Precision en el plano de imagen");

ax = nexttile(tl);
bar( ...
    ax, ...
    etiquetasModelos, ...
    [max(errorTIBVS, 1e-12), max(errorRIBVS, 1e-12)]);
set(ax, YScale="log");
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Error relativo final");
title(ax, "Pose verdadera del efector");
legend(ax, "m", "rad", Location="best");

ax = nexttile(tl);
bar(ax, etiquetasModelos, iterIBVS);
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Iteraciones");
title(ax, "Rapidez de convergencia");

ax = nexttile(tl);
bar(ax, etiquetasModelos, maxVelIBVS);
grid(ax, "on");
xtickangle(ax, 25);
ylabel(ax, "Velocidad maxima");
title(ax, "Esfuerzo de control");

title( ...
    tl, ...
    "Literal 7d: sensibilidad del IBVS al modelo de camara");

guardarFigura( ...
    fig, ...
    fullfile(folder, "04_ej7d_ibvs_modelo_camara.png"), ...
    cfg);

%% =========================================================
% TABLA GENERAL
% ==========================================================

resultados = cell2table( ...
    vertcat(filasResultados{:}), ...
    'VariableNames', { ...
    'Literal', ...
    'Controlador', ...
    'ModeloCamara', ...
    'Focal_m', ...
    'u0_px', ...
    'v0_px', ...
    'Iteraciones', ...
    'Estado', ...
    'ErrorImagenRMS_px', ...
    'ErrorTraslacionRelativa_m', ...
    'ErrorRotacionRelativa_rad', ...
    'ErrorControlTraslacion_m', ...
    'ErrorControlRotacion_rad', ...
    'ComandoMaximo', ...
    'CondicionFinal'});

resultados.Literal = string(resultados.Literal);
resultados.Controlador = string(resultados.Controlador);
resultados.ModeloCamara = string(resultados.ModeloCamara);
resultados.Estado = string(resultados.Estado);

writetable( ...
    resultados, ...
    fullfile(folder, "resultados_ej7.csv"));

%% =========================================================
% RESUMEN Y DESARROLLO PARA EL INFORME
% ==========================================================

rutaTexto = fullfile( ...
    folder, ...
    "resultados_ej7.txt");

fid = fopen( ...
    rutaTexto, ...
    "w", ...
    "n", ...
    "UTF-8");

if fid == -1
    error( ...
        "Ejercicio7:Archivo", ...
        "No se pudo crear resultados_ej7.txt.");
end

cerrarTexto = onCleanup( ...
    @() fclose(fid)); %#ok<NASGU>

fprintf(fid, ...
    "EJERCICIO 7 - END-POINT OPEN-LOOP VISUAL SERVO\n\n");

fprintf(fid, ...
    "CONFIGURACION\n");

fprintf(fid, ...
    "La camara permanece fija en el sistema mundo.\n");

fprintf(fid, ...
    "Observa seis puntos no coplanares unidos al efector final y\n");

fprintf(fid, ...
    "seis puntos equivalentes unidos al objeto objetivo.\n");

fprintf(fid, ...
    "La pose relativa deseada es E_d_T_G = I, es decir, ambos\n");

fprintf(fid, ...
    "marcos y sus grupos de puntos deben coincidir.\n\n");

fprintf(fid, ...
    "7a) PBVS END-POINT OPEN-LOOP\n");

fprintf(fid, ...
    "La camara estima C_T_E y C_T_G a partir de ambos grupos:\n\n");

fprintf(fid, ...
    "    E_T_G = inv(C_T_E) * C_T_G\n");

fprintf(fid, ...
    "    T_delta = E_T_G * inv(E_d_T_G)\n");

fprintf(fid, ...
    "    W_T_E(k+1) = W_T_E(k) * interp(T_delta, lambda)\n\n");

fprintf(fid, ...
    "Estado: %s\n", ...
    char(outPBVS.status));

fprintf(fid, ...
    "Iteraciones: %d\n", ...
    outPBVS.iterations);

fprintf(fid, ...
    "Error relativo final: %.12e m, %.12e rad\n\n", ...
    outPBVS.finalTrueTranslationError, ...
    outPBVS.finalTrueRotationError);

fprintf(fid, ...
    "7b) PBVS Y CALIBRACION\n");

for i = 1:size(modelos, 1)

    fprintf(fid, ...
        "%s: estado=%s, iter=%d, error verdadero=%.8e m, %.8e rad, error estimado=%.8e m\n", ...
        char(string(modelos{i, 2})), ...
        char(runsPBVSModelos{i}.status), ...
        runsPBVSModelos{i}.iterations, ...
        runsPBVSModelos{i}.finalTrueTranslationError, ...
        runsPBVSModelos{i}.finalTrueRotationError, ...
        runsPBVSModelos{i}.finalControlTranslationError);
end

fprintf(fid, "\n");

fprintf(fid, ...
    "En PBVS el error de calibracion afecta directamente la estimacion\n");

fprintf(fid, ...
    "de ambas poses. El controlador puede considerar que termino aunque\n");

fprintf(fid, ...
    "la pose relativa verdadera conserve un sesgo residual.\n\n");

fprintf(fid, ...
    "7c) IBVS END-POINT OPEN-LOOP\n");

fprintf(fid, ...
    "Las posiciones deseadas de los puntos del efector son las\n");

fprintf(fid, ...
    "posiciones observadas de los puntos equivalentes del objetivo:\n\n");

fprintf(fid, ...
    "    e = p_G - p_E\n");

fprintf(fid, ...
    "    J_objeto = -J_camara(p_E,Z_E)\n");

fprintf(fid, ...
    "    nu_E = lambda * pinv(J_objeto) * e\n\n");

fprintf(fid, ...
    "El signo negativo aparece porque se mueve el objeto observado,\n");

fprintf(fid, ...
    "no la camara. La velocidad se expresa en el marco fijo de la\n");

fprintf(fid, ...
    "camara y se integra mediante multiplicacion por la izquierda.\n\n");

fprintf(fid, ...
    "Estado: %s\n", ...
    char(outIBVS.status));

fprintf(fid, ...
    "Iteraciones: %d\n", ...
    outIBVS.iterations);

fprintf(fid, ...
    "Error de imagen final: %.12e pixeles\n", ...
    outIBVS.finalFeatureRMS);

fprintf(fid, ...
    "Error relativo final: %.12e m, %.12e rad\n\n", ...
    outIBVS.finalTrueTranslationError, ...
    outIBVS.finalTrueRotationError);

fprintf(fid, ...
    "7d) IBVS Y MODELO DE CAMARA\n");

for i = 1:size(modelos, 1)

    fprintf(fid, ...
        "%s: estado=%s, iter=%d, error imagen=%.8e px, error verdadero=%.8e m, %.8e rad\n", ...
        char(string(modelos{i, 2})), ...
        char(runsIBVSModelos{i}.status), ...
        runsIBVSModelos{i}.iterations, ...
        runsIBVSModelos{i}.finalFeatureRMS, ...
        runsIBVSModelos{i}.finalTrueTranslationError, ...
        runsIBVSModelos{i}.finalTrueRotationError);
end

fprintf(fid, "\n");

fprintf(fid, ...
    "IBVS utiliza el modelo de camara solamente para convertir el error\n");

fprintf(fid, ...
    "de imagen en velocidad. Una calibracion moderadamente incorrecta\n");

fprintf(fid, ...
    "puede modificar la trayectoria, el numero de iteraciones y el\n");

fprintf(fid, ...
    "esfuerzo de control, pero la realimentacion visual puede mantener\n");

fprintf(fid, ...
    "un error final pequeno si el sistema conserva estabilidad.\n\n");

fprintf(fid, ...
    "Los valores completos se encuentran en resultados_ej7.csv.\n");

fprintf("\nEjercicio 7 completado.\n");
fprintf("Resultados guardados en:\n");
fprintf("  %s\n", char(folder));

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

function out = simularPBVSOpenLoop( ...
    camReal, camModelo, P, T_E0, T_G, T_Ed_G, opt)
%SIMULARPBVSOPENLOOP PBVS con camara fija observando E y G.

rng(opt.RandomSeed, "twister");

T_E = se3(T_E0);
T_G = se3(T_G);
T_Ed_G = se3(T_Ed_G);

N = size(P, 1);
Kmax = opt.MaxIterations;

pHist = nan(Kmax, N, 2);
posHist = nan(Kmax, 3);
trueTErr = nan(Kmax, 1);
trueRErr = nan(Kmax, 1);
controlTErr = nan(Kmax, 1);
controlRErr = nan(Kmax, 1);
commandNorm = nan(Kmax, 1);
conditionHist = nan(Kmax, 1);

pGoal = normalizarPuntos( ...
    camReal.project(P, objpose=T_G));

status = "max_iterations";

for k = 1:Kmax

    pE = normalizarPuntos( ...
        camReal.project(P, objpose=T_E));

    pG = pGoal;

    if opt.PixelNoise > 0
        pE = pE + opt.PixelNoise * randn(size(pE));
        pG = pG + opt.PixelNoise * randn(size(pG));
    end

    try
        Te_C_E = camModelo.estpose(P, pE);
        Te_C_G = camModelo.estpose(P, pG);
    catch
        status = "pose_estimation_failed";
        break;
    end

    Te_E_G = Te_C_E.inv() * Te_C_G;

    Tdelta = Te_E_G * T_Ed_G.inv();

    [controlT, controlR] = errorPose( ...
        Te_E_G, ...
        T_Ed_G);

    Ttrue_E_G = T_E.inv() * T_G;

    [trueT, trueR] = errorPose( ...
        Ttrue_E_G, ...
        T_Ed_G);

    Tinc = interp( ...
        se3, ...
        Tdelta, ...
        opt.Lambda);

    incremento = tform2delta(Tinc);

    pHist(k, :, 1) = pE(:, 1);
    pHist(k, :, 2) = pE(:, 2);
    posHist(k, :) = T_E.trvec();
    trueTErr(k) = trueT;
    trueRErr(k) = trueR;
    controlTErr(k) = controlT;
    controlRErr(k) = controlR;
    commandNorm(k) = norm(incremento);

    try
        Pc = Te_C_E.transform(P);
        conditionHist(k) = cond( ...
            camModelo.visjac_p(pE, Pc(:, 3)));
    catch
        conditionHist(k) = NaN;
    end

    if controlT < opt.StopTranslation && ...
            controlR < opt.StopRotation
        status = "converged";
        break;
    end

    T_E = T_E * Tinc;
    T_E = se3(tformnorm(T_E.tform()));
end

iter = k;

pHist = pHist(1:iter, :, :);
posHist = posHist(1:iter, :);
trueTErr = trueTErr(1:iter);
trueRErr = trueRErr(1:iter);
controlTErr = controlTErr(1:iter);
controlRErr = controlRErr(1:iter);
commandNorm = commandNorm(1:iter);
conditionHist = conditionHist(1:iter);

% Si el lazo termino por alcanzar la tolerancia antes de aplicar el
% ultimo incremento, T_E ya representa la pose final correcta.
Ttrue_E_G = T_E.inv() * T_G;
[finalTrueT, finalTrueR] = errorPose(Ttrue_E_G, T_Ed_G);

try
    pEfinal = normalizarPuntos( ...
        camReal.project(P, objpose=T_E));
    finalFeatureRMS = sqrt(mean((pGoal - pEfinal).^2, "all"));
catch
    pEfinal = nan(size(pGoal));
    finalFeatureRMS = NaN;
end

% Recalcular el residuo estimado final para el modelo empleado.
try
    Te_C_Ef = camModelo.estpose(P, pEfinal);
    Te_C_Gf = camModelo.estpose(P, pGoal);
    Te_E_Gf = Te_C_Ef.inv() * Te_C_Gf;
    [finalControlT, finalControlR] = errorPose(Te_E_Gf, T_Ed_G);
catch
    finalControlT = NaN;
    finalControlR = NaN;
end

out = struct;
out.iterations = iter;
out.status = status;
out.Tfinal = T_E;
out.pHistory = pHist;
out.pGoal = pGoal;
out.pFinal = pEfinal;
out.positionHistory = posHist;
out.trueTranslationError = trueTErr;
out.trueRotationError = trueRErr;
out.controlTranslationError = controlTErr;
out.controlRotationError = controlRErr;
out.commandNorm = commandNorm;
out.conditionHistory = conditionHist;
out.finalCondition = ultimoFinito(conditionHist);
out.finalFeatureRMS = finalFeatureRMS;
out.finalTrueTranslationError = finalTrueT;
out.finalTrueRotationError = finalTrueR;
out.finalControlTranslationError = finalControlT;
out.finalControlRotationError = finalControlR;

end

function out = simularIBVSOpenLoop( ...
    camReal, camModelo, P, T_E0, T_G, T_Ed_G, opt)
%SIMULARIBVSOPENLOOP IBVS con camara fija y objeto movil.
%
% cam.visjac_p entrega la velocidad de imagen causada por movimiento
% de la camara. Cuando la camara esta fija y se mueve el objeto, el
% Jacobiano tiene signo opuesto:
%
%   p_dot = -J_cam * nu_objeto
%
% nu_objeto se expresa en el marco fijo de la camara. Por ello la
% pose del objeto se integra mediante multiplicacion por la izquierda.

rng(opt.RandomSeed, "twister");

T_E = se3(T_E0);
T_G = se3(T_G);
T_Ed_G = se3(T_Ed_G);

N = size(P, 1);
Kmax = opt.MaxIterations;

pGoal = normalizarPuntos( ...
    camReal.project(P, objpose=T_G));

pHist = nan(Kmax, N, 2);
posHist = nan(Kmax, 3);
featureHist = nan(Kmax, 1);
trueTErr = nan(Kmax, 1);
trueRErr = nan(Kmax, 1);
commandNorm = nan(Kmax, 1);
conditionHist = nan(Kmax, 1);

status = "max_iterations";

for k = 1:Kmax

    pE = normalizarPuntos( ...
        camReal.project(P, objpose=T_E));

    Pc = T_E.transform(P);
    Z = Pc(:, 3);

    if any(~isfinite(Z)) || any(Z <= 0)
        status = "invalid_depth";
        break;
    end

    e = pGoal - pE;
    evec = reshape(e.', [], 1);

    % Jacobiano de un objeto que se mueve frente a una camara fija.
    Jobj = -camModelo.visjac_p(pE, Z);

    nu = opt.Gain * pinv(Jobj) * evec;

    if any(~isfinite(nu))
        status = "invalid_command";
        break;
    end

    if norm(nu) > opt.Vmax
        nu = opt.Vmax * nu / norm(nu);
    end

    featureRMS = sqrt(mean(e.^2, "all"));

    Ttrue_E_G = T_E.inv() * T_G;
    [trueT, trueR] = errorPose(Ttrue_E_G, T_Ed_G);

    pHist(k, :, 1) = pE(:, 1);
    pHist(k, :, 2) = pE(:, 2);
    posHist(k, :) = T_E.trvec();
    featureHist(k) = featureRMS;
    trueTErr(k) = trueT;
    trueRErr(k) = trueR;
    commandNorm(k) = norm(nu);
    conditionHist(k) = cond(Jobj);

    if featureRMS < opt.StopRMS
        status = "converged";
        break;
    end

    % La velocidad esta expresada en el marco fijo de la camara.
    T_E = delta2se(nu) * T_E;
    T_E = se3(tformnorm(T_E.tform()));
end

iter = k;

pHist = pHist(1:iter, :, :);
posHist = posHist(1:iter, :);
featureHist = featureHist(1:iter);
trueTErr = trueTErr(1:iter);
trueRErr = trueRErr(1:iter);
commandNorm = commandNorm(1:iter);
conditionHist = conditionHist(1:iter);

pFinal = normalizarPuntos( ...
    camReal.project(P, objpose=T_E));

finalFeatureRMS = sqrt(mean((pGoal - pFinal).^2, "all"));

Ttrue_E_G = T_E.inv() * T_G;
[finalTrueT, finalTrueR] = errorPose(Ttrue_E_G, T_Ed_G);

out = struct;
out.iterations = iter;
out.status = status;
out.Tfinal = T_E;
out.pHistory = pHist;
out.pGoal = pGoal;
out.pFinal = pFinal;
out.positionHistory = posHist;
out.featureRMSHistory = featureHist;
out.trueTranslationError = trueTErr;
out.trueRotationError = trueRErr;
out.commandNorm = commandNorm;
out.conditionHistory = conditionHist;
out.finalCondition = ultimoFinito(conditionHist);
out.finalFeatureRMS = finalFeatureRMS;
out.finalTrueTranslationError = finalTrueT;
out.finalTrueRotationError = finalTrueR;

% En IBVS el residuo de control es el error de imagen. Estas variables
% se conservan para mantener una tabla comun con PBVS.
out.finalControlTranslationError = NaN;
out.finalControlRotationError = NaN;

end

function fila = crearFila( ...
    literal, controlador, modelo, out, focal, pp)
%CREARFILA Construye una fila comun para el archivo CSV.

fila = { ...
    literal, ...
    controlador, ...
    modelo, ...
    focal, ...
    pp(1), ...
    pp(2), ...
    out.iterations, ...
    out.status, ...
    out.finalFeatureRMS, ...
    out.finalTrueTranslationError, ...
    out.finalTrueRotationError, ...
    out.finalControlTranslationError, ...
    out.finalControlRotationError, ...
    max(out.commandNorm), ...
    out.finalCondition};

end

function [et, er] = errorPose(Tactual, Tdeseada)
%ERRORPOSE Error traslacional y angular entre dos poses relativas.

Terr = Tactual.inv() * Tdeseada;

t = Terr.trvec();
R = Terr.rotm();

et = norm(t);

valor = (trace(R) - 1) / 2;
valor = min(max(valor, -1), 1);

er = acos(valor);

end

function valor = ultimoFinito(x)
%ULTIMOFINITO Devuelve el ultimo valor finito o NaN.

idx = find(isfinite(x), 1, "last");

if isempty(idx)
    valor = NaN;
else
    valor = x(idx);
end

end

function p = normalizarPuntos(p)
%NORMALIZARPUNTOS Convierte puntos a formato N x 2.

p = double(p);

if isempty(p)
    return;
end

if size(p, 2) == 2
    return;
end

if size(p, 1) == 2
    p = p.';
    return;
end

error( ...
    "Ejercicio7:Puntos", ...
    "Los puntos deben tener formato N x 2.");

end

function dibujarTrayectoriasImagen(ax, pHist, pGoal, tituloGrafica)
%DIBUJARTRAYECTORIASIMAGEN Trayectorias del marcador del efector.

hold(ax, "on");

N = size(pHist, 2);

for i = 1:N

    u = squeeze(pHist(:, i, 1));
    v = squeeze(pHist(:, i, 2));

    plot( ...
        ax, ...
        u, ...
        v, ...
        LineWidth=1.3, ...
        HandleVisibility="off");
end

pInicio = reshape(pHist(1, :, :), N, 2);
pFinal = reshape(pHist(end, :, :), N, 2);

scatter( ...
    ax, ...
    pInicio(:, 1), ...
    pInicio(:, 2), ...
    55, ...
    "o", ...
    LineWidth=1.4, ...
    DisplayName="efector inicial");

scatter( ...
    ax, ...
    pGoal(:, 1), ...
    pGoal(:, 2), ...
    80, ...
    "*", ...
    LineWidth=1.4, ...
    DisplayName="objetivo fijo");

scatter( ...
    ax, ...
    pFinal(:, 1), ...
    pFinal(:, 2), ...
    45, ...
    "s", ...
    LineWidth=1.3, ...
    DisplayName="efector final");

grid(ax, "on");
axis(ax, "square");
set(ax, YDir="reverse");
xlim(ax, [0 1024]);
ylim(ax, [0 1024]);
xlabel(ax, "u (pixeles)");
ylabel(ax, "v (pixeles)");
title(ax, tituloGrafica);
legend(ax, Location="best");

end

function dibujarTrayectoria3D( ...
    ax, posiciones, T0, Td, Tg, tituloGrafica)
%DIBUJARTRAYECTORIA3D Muestra la trayectoria del efector.

plot3( ...
    ax, ...
    posiciones(:, 1), ...
    posiciones(:, 2), ...
    posiciones(:, 3), ...
    LineWidth=1.5, ...
    DisplayName="trayectoria");

hold(ax, "on");

p0 = T0.trvec();
pd = Td.trvec();
pg = Tg.trvec();

scatter3( ...
    ax, ...
    p0(1), p0(2), p0(3), ...
    70, ...
    "o", ...
    LineWidth=1.5, ...
    DisplayName="inicio");

scatter3( ...
    ax, ...
    pd(1), pd(2), pd(3), ...
    90, ...
    "*", ...
    LineWidth=1.5, ...
    DisplayName="pose deseada");

scatter3( ...
    ax, ...
    pg(1), pg(2), pg(3), ...
    55, ...
    "s", ...
    LineWidth=1.3, ...
    DisplayName="objeto");

grid(ax, "on");
axis(ax, "equal");
xlabel(ax, "X (m)");
ylabel(ax, "Y (m)");
zlabel(ax, "Z (m)");
title(ax, tituloGrafica);
legend(ax, Location="best");
view(ax, 38, 24);

end

function guardarFigura(fig, ruta, cfg)
%GUARDARFIGURA Exporta y cierra una figura.

exportgraphics( ...
    fig, ...
    ruta, ...
    Resolution=cfg.exportResolution);

close(fig);

end
