%% EJERCICIO 4 - IMAGE-BASED VISUAL SERVOING
% Resuelve los literales 4a hasta 4m de la Seccion 15.3.2.
%
% Resultados:
%   Informe/Ejercicio04_IBVS/
%
% Esta version corrige especialmente:
%   - 4e: la comparacion ahora muestra condicionamiento y precision.
%   - 4m: SURF se detecta y asocia en cada iteracion, se filtra con
%         RANSAC, se calcula profundidad por punto y se cierra el lazo.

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
fprintf(" EJERCICIO 4 - IMAGE-BASED VISUAL SERVOING\n");
fprintf("============================================================\n");

%% CARPETA DE RESULTADOS
if ~isfolder(cfg.reportDir)
    mkdir(cfg.reportDir);
end

folder = fullfile(cfg.reportDir, "Ejercicio04_IBVS");

if isfolder(folder)
    rmdir(folder, "s");
end
mkdir(folder);

%% CAMARA Y OBJETIVO BASE
cam = CentralCamera("default");

P4 = [
    -0.25 -0.25 3
    -0.25  0.25 3
     0.25  0.25 3
     0.25 -0.25 3
    ];

Tdes = se3([0 0 2], "trvec");
pd = normalizarPuntos(cam.project(P4, pose=Tdes));

T0 = se3( ...
    eul2rotm([0.30 -0.12 0.08], "ZYX"), ...
    [0.30 -0.20 0.20]);

filas = cell(0, 1);

%% 4a) VARIACION DE LA GANANCIA
fprintf("4a) Variacion de la ganancia lambda\n");

ganancias = [0.02 0.05 0.15 0.30];
runs4a = cell(numel(ganancias), 1);

for i = 1:numel(ganancias)
    opt = opcionesBase(Tdes);
    opt.Gain = ganancias(i);
    opt.MaxIterations = 220;
    opt.RandomSeed = 400 + i;

    runs4a{i} = simularIBVS(cam, cam, P4, T0, pd, opt);

    filas{end + 1, 1} = filaResultado( ...
        "4a", ...
        "lambda_" + string(ganancias(i)), ...
        runs4a{i}, ...
        "Ganancia escalar"); %#ok<SAGROW>
end

opt = opcionesBase(Tdes);
opt.Gain = [0.05 0.05 0.12 0.08 0.08 0.18];
opt.MaxIterations = 220;
opt.RandomSeed = 420;

runDiagonal = simularIBVS(cam, cam, P4, T0, pd, opt);

filas{end + 1, 1} = filaResultado( ...
    "4a", "ganancia_diagonal", runDiagonal, ...
    "Ganancias diferentes por grado de libertad"); %#ok<SAGROW>

fig = figure( ...
    Name="ej4a_ganancias", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 850]);

tl = tiledlayout(fig, 2, 2, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
for i = 1:numel(ganancias)
    semilogy(ax, max(runs4a{i}.errorRMS, 1e-8), ...
        LineWidth=1.3, ...
        DisplayName="lambda=" + string(ganancias(i)));
    hold(ax, "on");
end
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Error RMS (pixeles)");
title(ax, "Convergencia para diferentes ganancias");
legend(ax, Location="best");

ax = nexttile(tl);
iteraciones4a = cellfun(@(x) x.iterations, runs4a);
bar(ax, categorical(string(ganancias)), iteraciones4a);
grid(ax, "on");
xlabel(ax, "lambda");
ylabel(ax, "Iteraciones");
title(ax, "Rapidez de convergencia");

ax = nexttile(tl);
dibujarTrayectorias(ax, runs4a{2}, pd, ...
    "Trayectorias con lambda = 0.05");

ax = nexttile(tl);
semilogy(ax, max(runs4a{2}.errorRMS, 1e-8), ...
    LineWidth=1.3, DisplayName="lambda escalar");
hold(ax, "on");
semilogy(ax, max(runDiagonal.errorRMS, 1e-8), ...
    LineWidth=1.3, DisplayName="ganancia diagonal");
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Error RMS (pixeles)");
title(ax, "Ganancia escalar frente a diagonal");
legend(ax, Location="best");

title(tl, "Literal 4a: efecto de la ganancia");
guardarFigura(fig, fullfile(folder, "01_ej4a_ganancias.png"), cfg);

%% 4b) SATURACION Y 4c) RUIDO
fprintf("4b) Limitacion de la velocidad comandada\n");
fprintf("4c) Ruido de pixel\n");

opt = opcionesBase(Tdes);
opt.Gain = 0.60;
opt.MaxIterations = 100;
opt.Vmax = Inf;
opt.RandomSeed = 431;
runSinLimite = simularIBVS(cam, cam, P4, T0, pd, opt);

opt.Vmax = 0.12;
opt.RandomSeed = 432;
runConLimite = simularIBVS(cam, cam, P4, T0, pd, opt);

filas{end + 1, 1} = filaResultado( ...
    "4b", "sin_limite", runSinLimite, ...
    "Ganancia alta sin saturacion"); %#ok<SAGROW>
filas{end + 1, 1} = filaResultado( ...
    "4b", "vmax_0.12", runConLimite, ...
    "Norma de velocidad limitada"); %#ok<SAGROW>

nivelesRuido = [0 0.5 1.5 3.0];
runsRuido = cell(numel(nivelesRuido), 1);

for i = 1:numel(nivelesRuido)
    opt = opcionesBase(Tdes);
    opt.Gain = 0.08;
    opt.PixelNoise = nivelesRuido(i);
    opt.MaxIterations = 180;
    opt.Vmax = 0.15;
    opt.RandomSeed = 440 + i;

    runsRuido{i} = simularIBVS(cam, cam, P4, T0, pd, opt);

    filas{end + 1, 1} = filaResultado( ...
        "4c", ...
        "ruido_" + string(nivelesRuido(i)), ...
        runsRuido{i}, ...
        "Desviacion estandar en pixeles"); %#ok<SAGROW>
end

fig = figure( ...
    Name="ej4bc_velocidad_ruido", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 750]);

tl = tiledlayout(fig, 1, 2, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
plot(ax, runSinLimite.velocityNormRaw, ...
    LineWidth=1.3, DisplayName="sin limite");
hold(ax, "on");
plot(ax, runConLimite.velocityNormRaw, "--", ...
    LineWidth=1.2, DisplayName="orden original");
plot(ax, runConLimite.velocityNorm, ...
    LineWidth=1.5, DisplayName="orden limitada");
yline(ax, 0.12, ":", DisplayName="vmax");
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Norma de velocidad");
title(ax, "4b: saturacion de velocidad");
legend(ax, Location="best");

ax = nexttile(tl);
erroresRuido = cellfun(@(x) x.finalFeatureRMS, runsRuido);
semilogy(ax, nivelesRuido, max(erroresRuido, 1e-8), ...
    "o-", LineWidth=1.5);
grid(ax, "on");
xlabel(ax, "Desviacion estandar del ruido (pixeles)");
ylabel(ax, "Error RMS final (pixeles)");
title(ax, "4c: efecto del ruido de pixel");

title(tl, "Literales 4b y 4c");
guardarFigura(fig, fullfile(folder, ...
    "02_ej4bc_velocidad_ruido.png"), cfg);

%% 4d) POSES Y REFERENCIAS DIFERENTES
fprintf("4d) Poses iniciales y coordenadas deseadas diferentes\n");

TdesAlt = se3(rotmz(0.22), [0.18 -0.12 1.85]);
pdAlt = normalizarPuntos(cam.project(P4, pose=TdesAlt));

casos4d = {
    se3(), pd, Tdes, "identidad";
    se3(rotmz(0.55), [0.30 0.10 0.20]), pd, Tdes, "rotada";
    se3(eul2rotm([0.20 -0.15 0.08], "ZYX"), ...
        [-0.25 0.20 0.25]), pdAlt, TdesAlt, "referencia_alternativa"
    };

runs4d = cell(size(casos4d, 1), 1);
fig = figure( ...
    Name="ej4d_poses_referencias", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1600 520]);

tl = tiledlayout(fig, 1, 3, ...
    TileSpacing="compact", Padding="compact");

for i = 1:size(casos4d, 1)
    opt = opcionesBase(casos4d{i, 3});
    opt.Gain = 0.08;
    opt.MaxIterations = 180;
    opt.Vmax = 0.15;
    opt.RandomSeed = 460 + i;

    runs4d{i} = simularIBVS( ...
        cam, cam, P4, casos4d{i, 1}, casos4d{i, 2}, opt);

    filas{end + 1, 1} = filaResultado( ...
        "4d", string(casos4d{i, 4}), runs4d{i}, ...
        "Pose inicial o referencia modificada"); %#ok<SAGROW>

    ax = nexttile(tl);
    dibujarTrayectorias(ax, runs4d{i}, casos4d{i, 2}, ...
        string(casos4d{i, 4}));
end

title(tl, "Literal 4d: condiciones iniciales y referencias");
guardarFigura(fig, fullfile(folder, ...
    "03_ej4d_poses_referencias.png"), cfg);

%% 4e) NUMERO Y SELECCION DE PUNTOS
fprintf("4e) Comparacion entre 3 y 10 puntos\n");

numerosPuntos = 3:10;
metodos = ["all"; "first3"; "random3"; "best3"];
datos4e = [];

for N = numerosPuntos
    angulos = linspace(0, 2*pi, N + 1);
    angulos(end) = [];

    Pn = [
        0.32*cos(angulos(:)), ...
        0.32*sin(angulos(:)), ...
        3*ones(N, 1)
        ];

    pdn = normalizarPuntos(cam.project(Pn, pose=Tdes));
    T0n = se3(eul2rotm([0.22 -0.10 0.06], "ZYX"), ...
        [0.20 -0.15 0.30]);

    for m = 1:numel(metodos)
        opt = opcionesBase(Tdes);
        opt.Gain = 0.10;
        opt.MaxIterations = 140;
        opt.Vmax = 0.15;
        opt.SelectionMode = metodos(m);
        opt.RandomSeed = 500 + 10*N + m;

        out = simularIBVS(cam, cam, Pn, T0n, pdn, opt);

        datos4e = [
            datos4e
            N, m, out.iterations, out.finalFeatureRMS, ...
            out.finalCondition, out.poseTranslationError
            ]; %#ok<AGROW>

        filas{end + 1, 1} = filaResultado( ...
            "4e", ...
            "N" + string(N) + "_" + metodos(m), ...
            out, ...
            "Comparacion de seleccion de puntos"); %#ok<SAGROW>
    end
end

fig = figure( ...
    Name="ej4e_seleccion_puntos", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 700]);

tl = tiledlayout(fig, 1, 2, ...
    TileSpacing="compact", Padding="compact");

ax1 = nexttile(tl);
ax2 = nexttile(tl);

for m = 1:numel(metodos)
    idx = datos4e(:, 2) == m;

    semilogy(ax1, datos4e(idx, 1), ...
        max(datos4e(idx, 5), 1e-8), ...
        "o-", LineWidth=1.3, DisplayName=metodos(m));
    hold(ax1, "on");

    semilogy(ax2, datos4e(idx, 1), ...
        max(datos4e(idx, 4), 1e-8), ...
        "o-", LineWidth=1.3, DisplayName=metodos(m));
    hold(ax2, "on");
end

grid(ax1, "on");
xlabel(ax1, "Numero de puntos");
ylabel(ax1, "Numero de condicion final");
title(ax1, "Condicionamiento del Jacobiano");
legend(ax1, Location="best");

grid(ax2, "on");
xlabel(ax2, "Numero de puntos");
ylabel(ax2, "Error RMS final (pixeles)");
title(ax2, "Precision final");
legend(ax2, Location="best");

title(tl, "Literal 4e: pseudoinversa y seleccion de tres puntos");
guardarFigura(fig, fullfile(folder, ...
    "04_ej4e_seleccion_puntos.png"), cfg);

%% 4f) RECTANGULO Y 4g) CORRESPONDENCIAS IMPOSIBLES
fprintf("4f) Referencia rectangular incompatible\n");
fprintf("4g) Correspondencias intercambiadas\n");

pp = reshape(cam.pp, 1, 2);
pdRect = [
    -230 -120
    -230  120
     230  120
     230 -120
    ] + pp;

pdSwap = pd;
pdSwap([2 3], :) = pdSwap([3 2], :);

opt = opcionesBase([]);
opt.Gain = 0.06;
opt.MaxIterations = 130;
opt.Vmax = 0.08;
opt.StopRMS = 0.2;
opt.RandomSeed = 601;
runRect = simularIBVS(cam, cam, P4, T0, pdRect, opt);

opt.RandomSeed = 602;
runSwap = simularIBVS(cam, cam, P4, T0, pdSwap, opt);

filas{end + 1, 1} = filaResultado( ...
    "4f", "rectangulo", runRect, ...
    "Referencia sin pose fisica exacta"); %#ok<SAGROW>
filas{end + 1, 1} = filaResultado( ...
    "4g", "puntos_intercambiados", runSwap, ...
    "Correspondencia imposible"); %#ok<SAGROW>

fig = figure( ...
    Name="ej4fg_imposibles", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 700]);

tl = tiledlayout(fig, 1, 2, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
dibujarTrayectorias(ax, runRect, pdRect, ...
    "4f: referencia rectangular");

ax = nexttile(tl);
dibujarTrayectorias(ax, runSwap, pdSwap, ...
    "4g: correspondencias intercambiadas");

title(tl, "Referencias no realizables");
guardarFigura(fig, fullfile(folder, ...
    "05_ej4fg_referencias_imposibles.png"), cfg);

%% 4h) MODELO INCORRECTO Y 4i) SEGUNDO ORDEN
fprintf("4h) Jacobiano con focal incorrecta\n");
fprintf("4i) IBVS de segundo orden\n");

camIncorrecta = CentralCamera("default");
camIncorrecta.f = 7.2e-3;

opt = opcionesBase(Tdes);
opt.Gain = 0.08;
opt.MaxIterations = 180;
opt.Vmax = 0.15;
opt.RandomSeed = 620;
runModeloCorrecto = simularIBVS(cam, cam, P4, T0, pd, opt);

opt.RandomSeed = 621;
runModeloIncorrecto = simularIBVS( ...
    cam, camIncorrecta, P4, T0, pd, opt);

filas{end + 1, 1} = filaResultado( ...
    "4h", "modelo_correcto", runModeloCorrecto, ...
    "Jacobiano con intrinsecos correctos"); %#ok<SAGROW>
filas{end + 1, 1} = filaResultado( ...
    "4h", "focal_menos_10pct", runModeloIncorrecto, ...
    "Jacobiano con focal incorrecta"); %#ok<SAGROW>

T0SegundoOrden = se3( ...
    eul2rotm([0.45 -0.18 0.12], "ZYX"), ...
    [0.40 -0.30 0.05]);

opt = opcionesBase(Tdes);
opt.Gain = 0.10;
opt.MaxIterations = 160;
opt.Vmax = 0.16;
opt.SecondOrder = false;
opt.RandomSeed = 630;
runPrimerOrden = simularIBVS( ...
    cam, cam, P4, T0SegundoOrden, pd, opt);

opt.SecondOrder = true;
opt.RandomSeed = 631;
runSegundoOrden = simularIBVS( ...
    cam, cam, P4, T0SegundoOrden, pd, opt);

filas{end + 1, 1} = filaResultado( ...
    "4i", "primer_orden", runPrimerOrden, ...
    "Control convencional"); %#ok<SAGROW>
filas{end + 1, 1} = filaResultado( ...
    "4i", "segundo_orden", runSegundoOrden, ...
    "Promedio de pseudoinversas"); %#ok<SAGROW>

fig = figure( ...
    Name="ej4hi_modelo_segundo_orden", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 700]);

tl = tiledlayout(fig, 1, 2, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
bar(ax, categorical(["correcto" "focal -10%"]), ...
    max([runModeloCorrecto.poseTranslationError; ...
         runModeloIncorrecto.poseTranslationError], 1e-8));
set(ax, YScale="log");
grid(ax, "on");
ylabel(ax, "Error final de posicion (m)");
title(ax, "4h: modelo de camara");

ax = nexttile(tl);
semilogy(ax, max(runPrimerOrden.errorRMS, 1e-8), ...
    LineWidth=1.4, DisplayName="primer orden");
hold(ax, "on");
semilogy(ax, max(runSegundoOrden.errorRMS, 1e-8), ...
    LineWidth=1.4, DisplayName="segundo orden");
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Error RMS (pixeles)");
title(ax, "4i: comparacion de convergencia");
legend(ax, Location="best");

title(tl, "Literales 4h y 4i");
guardarFigura(fig, fullfile(folder, ...
    "06_ej4hi_modelo_segundo_orden.png"), cfg);

%% 4j) TRAYECTORIA SENOIDAL
fprintf("4j) Trayectoria no rectilinea de las caracteristicas\n");

opt = opcionesBase(Tdes);
opt.Gain = 0.08;
opt.MaxIterations = 170;
opt.Vmax = 0.14;
opt.ReferenceMode = "constant";
opt.RandomSeed = 650;
runRecta = simularIBVS(cam, cam, P4, T0, pd, opt);

opt.ReferenceMode = "sine";
opt.TrajectorySteps = 90;
opt.SineAmplitude = 45;
opt.SineCycles = 1;
opt.RandomSeed = 651;
runSeno = simularIBVS(cam, cam, P4, T0, pd, opt);

filas{end + 1, 1} = filaResultado( ...
    "4j", "trayectoria_recta", runRecta, ...
    "Referencia fija"); %#ok<SAGROW>
filas{end + 1, 1} = filaResultado( ...
    "4j", "trayectoria_senoidal", runSeno, ...
    "Ciclo lateral senoidal"); %#ok<SAGROW>

fig = figure( ...
    Name="ej4j_trayectoria", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 700]);

tl = tiledlayout(fig, 1, 2, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
dibujarTrayectorias(ax, runSeno, pd, ...
    "Trayectorias senoidales en imagen");

ax = nexttile(tl);
plot3(ax, runRecta.cameraPosition(:, 1), ...
    runRecta.cameraPosition(:, 2), ...
    runRecta.cameraPosition(:, 3), ...
    LineWidth=1.5, DisplayName="referencia recta");
hold(ax, "on");
plot3(ax, runSeno.cameraPosition(:, 1), ...
    runSeno.cameraPosition(:, 2), ...
    runSeno.cameraPosition(:, 3), ...
    LineWidth=1.5, DisplayName="referencia senoidal");
grid(ax, "on");
axis(ax, "equal");
xlabel(ax, "X (m)");
ylabel(ax, "Y (m)");
zlabel(ax, "Z (m)");
title(ax, "Efecto sobre el movimiento cartesiano");
legend(ax, Location="best");

title(tl, "Literal 4j: trayectoria arbitraria de las caracteristicas");
guardarFigura(fig, fullfile(folder, ...
    "07_ej4j_trayectoria_senoidal.png"), cfg);

%% 4k) IBVS ESTEREO
fprintf("4k) IBVS estereo\n");

baseline = 0.20;
outStereo = simularIBVSEstereo( ...
    cam, P4, T0, Tdes, baseline, 0.08, 160, 0.14);

filas{end + 1, 1} = filaResultado( ...
    "4k", "ibvs_estereo", outStereo, ...
    "Jacobianos de camara izquierda y derecha apilados"); %#ok<SAGROW>

fig = figure( ...
    Name="ej4k_estereo", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 750]);

tl = tiledlayout(fig, 1, 2, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
dibujarTrayectoriasGenericas(ax, ...
    outStereo.pLeftHistory, outStereo.pLeftDesired, ...
    "Camara izquierda");

ax = nexttile(tl);
dibujarTrayectoriasGenericas(ax, ...
    outStereo.pRightHistory, outStereo.pRightDesired, ...
    "Camara derecha");

title(tl, "Literal 4k: IBVS estereo");
guardarFigura(fig, fullfile(folder, "08_ej4k_estereo.png"), cfg);

%% 4l) HOMOGRAFIA PLANAR
fprintf("4l) Simulacion de una imagen planar mediante homografia\n");

textura = crearTexturaObjetivo(600);

Pplano = [
    -0.60 -0.60 3
     0.60 -0.60 3
     0.60  0.60 3
    -0.60  0.60 3
    ];

TcamArbitraria = se3( ...
    eul2rotm([0.25 -0.20 0.08], "ZYX"), ...
    [0.15 -0.10 1.15]);

[imagenArbitraria, puntosArbitrarios] = renderizarPlano( ...
    textura, cam, Pplano, TcamArbitraria);
[imagenDeseada, puntosDeseadosPlano] = renderizarPlano( ...
    textura, cam, Pplano, Tdes);

fig = figure( ...
    Name="ej4l_homografia", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 700]);

tl = tiledlayout(fig, 1, 3, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
imshow(textura, Parent=ax);
title(ax, "Textura frontal");

ax = nexttile(tl);
imshow(imagenDeseada, Parent=ax);
hold(ax, "on");
plot(ax, puntosDeseadosPlano([1:4 1], 1), ...
    puntosDeseadosPlano([1:4 1], 2), LineWidth=1.5);
title(ax, "Vista deseada");

ax = nexttile(tl);
imshow(imagenArbitraria, Parent=ax);
hold(ax, "on");
plot(ax, puntosArbitrarios([1:4 1], 1), ...
    puntosArbitrarios([1:4 1], 2), LineWidth=1.5);
title(ax, "Vista desde pose arbitraria");

title(tl, "Literal 4l: homografia de un objetivo planar");
guardarFigura(fig, fullfile(folder, "09_ej4l_homografia.png"), cfg);

filas{end + 1, 1} = { ...
    "4l", "homografia_planar", 1, "completed", 0, ...
    NaN, NaN, NaN, NaN, ...
    "Imagen sintetizada con fitgeotrans e imwarp"}; %#ok<SAGROW>

%% 4m) IBVS ROBUSTO CON SURF
fprintf("4m) IBVS mediante caracteristicas SURF\n");

if exist("detectSURFFeatures", "file") == 0
    error("Ejercicio4:SURF", ...
        "detectSURFFeatures no esta disponible.");
end

% Pose inicial moderada para conservar suficientes rasgos visibles.
T0Surf = se3( ...
    eul2rotm([0.10 -0.07 0.04], "ZYX"), ...
    [0.10 -0.07 1.50]);

outSurf = ejecutarSURFIBVSRobusto( ...
    textura, cam, Pplano, T0Surf, Tdes, 160);

filas{end + 1, 1} = { ...
    "4m", ...
    "surf_ibvs", ...
    outSurf.iterations, ...
    outSurf.status, ...
    outSurf.finalError, ...
    outSurf.poseTranslationError, ...
    outSurf.poseRotationError, ...
    outSurf.maxVelocity, ...
    outSurf.finalCondition, ...
    "SURF, RANSAC, profundidad por punto e IBVS"}; %#ok<SAGROW>

fig = figure( ...
    Name="ej4m_surf", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 850]);

tl = tiledlayout(fig, 2, 2, ...
    TileSpacing="compact", Padding="compact");

ax = nexttile(tl);
showMatchedFeatures( ...
    outSurf.initialImage, ...
    outSurf.desiredImage, ...
    outSurf.initialCurrentPoints, ...
    outSurf.initialDesiredPoints, ...
    "montage", Parent=ax);
title(ax, "Correspondencias iniciales filtradas");

ax = nexttile(tl);
showMatchedFeatures( ...
    outSurf.finalImage, ...
    outSurf.desiredImage, ...
    outSurf.finalCurrentPoints, ...
    outSurf.finalDesiredPoints, ...
    "montage", Parent=ax);
title(ax, "Correspondencias finales filtradas");

ax = nexttile(tl);
semilogy(ax, max(outSurf.errorHistory, 1e-6), LineWidth=1.4);
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Error RMS (pixeles)");
title(ax, "Convergencia de las correspondencias");

ax = nexttile(tl);
plot(ax, outSurf.matchCount, LineWidth=1.4);
hold(ax, "on");
plot(ax, outSurf.inlierCount, LineWidth=1.4);
grid(ax, "on");
xlabel(ax, "Iteracion");
ylabel(ax, "Numero de caracteristicas");
legend(ax, "matches", "inliers RANSAC", Location="best");
title(ax, "Correspondencias SURF validas");

title(tl, "Literal 4m: IBVS basado en SURF");
guardarFigura(fig, fullfile(folder, "10_ej4m_surf.png"), cfg);

%% TABLA GENERAL
resultados = cell2table(vertcat(filas{:}), ...
    'VariableNames', { ...
    'Literal', 'Caso', 'Iteraciones', 'Estado', 'ErrorRMS_px', ...
    'ErrorPose_m', 'ErrorPose_rad', 'VelocidadMaxima', ...
    'CondicionFinal', 'Detalle'});

resultados.Literal = string(resultados.Literal);
resultados.Caso = string(resultados.Caso);
resultados.Estado = string(resultados.Estado);
resultados.Detalle = string(resultados.Detalle);

writetable(resultados, fullfile(folder, "resultados_ej4.csv"));

%% RESUMEN TXT
fid = fopen(fullfile(folder, "resultados_ej4.txt"), ...
    "w", "n", "UTF-8");
if fid == -1
    error("Ejercicio4:Archivo", ...
        "No se pudo crear resultados_ej4.txt.");
end
cerrarTexto = onCleanup(@() fclose(fid)); %#ok<NASGU>

fprintf(fid, "EJERCICIO 4 - IMAGE-BASED VISUAL SERVOING\n\n");
fprintf(fid, "4a) Se compararon ganancias escalares y una matriz diagonal.\n");
fprintf(fid, "4b) Se implemento la saturacion de la norma de velocidad.\n");
fprintf(fid, "4c) Se agrego ruido gaussiano a las coordenadas de imagen.\n");
fprintf(fid, "4d) Se probaron poses iniciales y referencias diferentes.\n");
fprintf(fid, "4e) Se compararon entre 3 y 10 puntos y cuatro estrategias.\n");
fprintf(fid, "4f) Se utilizo una referencia rectangular no realizable.\n");
fprintf(fid, "4g) Se intercambiaron dos correspondencias de puntos.\n");
fprintf(fid, "4h) Se calculo el Jacobiano con focal incorrecta.\n");
fprintf(fid, "4i) Se implemento la ecuacion de segundo orden 15.15.\n");
fprintf(fid, "4j) Se genero una referencia lateral senoidal.\n");
fprintf(fid, "4k) Se apilaron Jacobianos de dos camaras estereo.\n");
fprintf(fid, "4l) Se simulo una imagen planar mediante homografia.\n");
fprintf(fid, "4m) SURF se detecto en cada imagen, las correspondencias se\n");
fprintf(fid, "    filtraron mediante RANSAC y se uso profundidad por punto.\n\n");
fprintf(fid, "RESULTADO DEL LITERAL 4m\n");
fprintf(fid, "Estado: %s\n", char(outSurf.status));
fprintf(fid, "Iteraciones: %d\n", outSurf.iterations);
fprintf(fid, "Error RMS final: %.8g pixeles\n", outSurf.finalError);
fprintf(fid, "Error final de posicion: %.8g m\n", ...
    outSurf.poseTranslationError);
fprintf(fid, "Error final de orientacion: %.8g rad\n", ...
    outSurf.poseRotationError);
fprintf(fid, "Correspondencias finales: %d\n", ...
    outSurf.inlierCount(end));
fprintf(fid, "\nLos valores completos estan en resultados_ej4.csv.\n");

fprintf("\nEjercicio 4 completado.\n");
fprintf("Resultados guardados en:\n  %s\n", char(folder));

%% =========================================================
% FUNCIONES LOCALES
% ==========================================================

function opt = opcionesBase(Tdes)
opt = struct;
opt.Gain = 0.08;
opt.MaxIterations = 160;
opt.PixelNoise = 0;
opt.DepthMode = "true";
opt.DepthValue = 1;
opt.DesiredDepth = 1;
opt.Vmax = Inf;
opt.SecondOrder = false;
opt.SelectionMode = "all";
opt.RandomSeed = 15;
opt.StopRMS = 0.35;
opt.DesiredPose = Tdes;
opt.ReferenceMode = "constant";
opt.TrajectorySteps = 80;
opt.SineAmplitude = 0;
opt.SineCycles = 1;
end

function out = simularIBVS(camReal, camControl, P, T0, pdFinal, opt)
rng(opt.RandomSeed, "twister");
P = double(P);
pdFinal = normalizarPuntos(pdFinal);
N = size(P, 1);
Kmax = opt.MaxIterations;
T = T0;

pInicial = normalizarPuntos(camReal.project(P, pose=T));
pHist = nan(Kmax, N, 2);
pdHist = nan(Kmax, N, 2);
errorHist = nan(Kmax, 1);
vHist = nan(Kmax, 6);
vRawHist = nan(Kmax, 1);
vNormHist = nan(Kmax, 1);
condHist = nan(Kmax, 1);
cameraPos = nan(Kmax, 3);

randomSubset = [];
if opt.SelectionMode == "random3" && N > 3
    randomSubset = randperm(N, 3);
end

status = "max_iterations";

for k = 1:Kmax
    p = normalizarPuntos(camReal.project(P, pose=T));

    if opt.PixelNoise > 0
        p = p + opt.PixelNoise * randn(size(p));
    end

    pdActual = referenciaActual(pInicial, pdFinal, k, opt);
    Zreal = profundidadesPuntos(T, P);

    if any(~isfinite(Zreal)) || any(Zreal <= 0)
        status = "invalid_depth";
        break;
    end

    if opt.DepthMode == "true"
        Zcontrol = Zreal;
    else
        Zcontrol = opt.DepthValue * ones(N, 1);
    end

    indices = seleccionarPuntos( ...
        camControl, p, Zcontrol, opt.SelectionMode, randomSubset);

    pSel = p(indices, :);
    pdSel = pdActual(indices, :);
    ZSel = Zcontrol(indices);

    J = camControl.visjac_p(pSel, ZSel);
    e = pdSel - pSel;
    evec = reshape(e.', [], 1);

    if opt.SecondOrder
        Zd = opt.DesiredDepth * ones(numel(indices), 1);
        Jd = camControl.visjac_p(pdSel, Zd);
        vBase = 0.5 * (pinv(J) + pinv(Jd)) * evec;
    else
        vBase = pinv(J) * evec;
    end

    v = aplicarGanancia(opt.Gain, vBase);
    vRaw = norm(v);

    if isfinite(opt.Vmax) && vRaw > opt.Vmax
        v = opt.Vmax * v / vRaw;
    end

    pHist(k, :, 1) = p(:, 1);
    pHist(k, :, 2) = p(:, 2);
    pdHist(k, :, 1) = pdActual(:, 1);
    pdHist(k, :, 2) = pdActual(:, 2);
    errorHist(k) = sqrt(mean((pdActual - p).^2, "all"));
    vHist(k, :) = v(:).';
    vRawHist(k) = vRaw;
    vNormHist(k) = norm(v);
    condHist(k) = cond(J);
    cameraPos(k, :) = T.trvec();

    T = T * delta2se(v);
    T = se3(tformnorm(T.tform()));

    trayectoriaTerminada = ...
        opt.ReferenceMode == "constant" || k >= opt.TrajectorySteps;

    if errorHist(k) < opt.StopRMS && trayectoriaTerminada
        status = "converged";
        break;
    end
end

iter = k;
pHist = pHist(1:iter, :, :);
pdHist = pdHist(1:iter, :, :);
errorHist = errorHist(1:iter);
vHist = vHist(1:iter, :);
vRawHist = vRawHist(1:iter);
vNormHist = vNormHist(1:iter);
condHist = condHist(1:iter);
cameraPos = cameraPos(1:iter, :);

pFinal = normalizarPuntos(camReal.project(P, pose=T));
[errorT, errorR] = errorPose(T, opt.DesiredPose);

out = struct;
out.iterations = iter;
out.status = status;
out.Tfinal = T;
out.pHistory = pHist;
out.pDesiredHistory = pdHist;
out.pFinal = pFinal;
out.pInitial = pInicial;
out.pDesired = pdFinal;
out.errorRMS = errorHist;
out.velocity = vHist;
out.velocityNormRaw = vRawHist;
out.velocityNorm = vNormHist;
out.conditionHistory = condHist;
out.finalCondition = condHist(end);
out.cameraPosition = cameraPos;
out.finalFeatureRMS = sqrt(mean((pdFinal - pFinal).^2, "all"));
out.poseTranslationError = errorT;
out.poseRotationError = errorR;
end

function indices = seleccionarPuntos(cam, p, Z, modo, randomSubset)
N = size(p, 1);

switch modo
    case "all"
        indices = 1:N;

    case "first3"
        indices = 1:min(3, N);

    case "random3"
        if N <= 3
            indices = 1:N;
        else
            indices = randomSubset;
        end

    case "best3"
        if N <= 3
            indices = 1:N;
            return;
        end

        combinaciones = nchoosek(1:N, 3);
        mejorCondicion = Inf;
        indices = combinaciones(1, :);

        for i = 1:size(combinaciones, 1)
            idx = combinaciones(i, :);
            Jc = cam.visjac_p(p(idx, :), Z(idx));
            c = cond(Jc);

            if c < mejorCondicion
                mejorCondicion = c;
                indices = idx;
            end
        end

    otherwise
        error("Ejercicio4:Seleccion", ...
            "Modo de seleccion desconocido.");
end
end

function v = aplicarGanancia(ganancia, vBase)
if isscalar(ganancia)
    v = ganancia * vBase;
elseif isvector(ganancia) && numel(ganancia) == 6
    v = diag(ganancia(:)) * vBase;
elseif isequal(size(ganancia), [6 6])
    v = ganancia * vBase;
else
    error("Ejercicio4:Ganancia", ...
        "La ganancia debe ser escalar, vector de 6 o matriz 6x6.");
end
end

function pd = referenciaActual(p0, pf, k, opt)
if opt.ReferenceMode == "constant"
    pd = pf;
    return;
end

s = min((k - 1) / max(opt.TrajectorySteps - 1, 1), 1);
pd = (1 - s) * p0 + s * pf;

if opt.ReferenceMode == "sine"
    amplitud = opt.SineAmplitude * sin(2*pi*opt.SineCycles*s);

    for i = 1:size(p0, 1)
        direccion = pf(i, :) - p0(i, :);
        norma = norm(direccion);

        if norma > 1e-9
            normal = [-direccion(2) direccion(1)] / norma;
            pd(i, :) = pd(i, :) + amplitud * normal;
        end
    end
end
end

function Z = profundidadesPuntos(Tcam, P)
T_C_W = Tcam.inv();
Pc = T_C_W.transform(P);
Z = Pc(:, 3);
end

function [et, er] = errorPose(T, Td)
if isempty(Td)
    et = NaN;
    er = NaN;
    return;
end

Terr = T.inv() * Td;
t = Terr.trvec();
R = Terr.rotm();
et = norm(t);
valor = (trace(R) - 1) / 2;
valor = min(max(valor, -1), 1);
er = acos(valor);
end

function p = normalizarPuntos(p)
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

error("Ejercicio4:Puntos", ...
    "Los puntos deben tener formato N x 2.");
end

function fila = filaResultado(literal, caso, out, detalle)
fila = { ...
    literal, caso, out.iterations, out.status, ...
    out.finalFeatureRMS, out.poseTranslationError, ...
    out.poseRotationError, max(out.velocityNorm), ...
    out.finalCondition, detalle};
end

function dibujarTrayectorias(ax, out, pd, tituloGrafica)
dibujarTrayectoriasGenericas(ax, out.pHistory, pd, tituloGrafica);
end

function dibujarTrayectoriasGenericas(ax, pHist, pd, tituloGrafica)
hold(ax, "on");
N = size(pHist, 2);

for i = 1:N
    u = squeeze(pHist(:, i, 1));
    v = squeeze(pHist(:, i, 2));
    plot(ax, u, v, LineWidth=1.3, HandleVisibility="off");
end

pInicio = squeeze(pHist(1, :, :));
pFin = squeeze(pHist(end, :, :));

scatter(ax, pInicio(:, 1), pInicio(:, 2), 55, "o", ...
    LineWidth=1.4, DisplayName="inicio");
scatter(ax, pd(:, 1), pd(:, 2), 80, "*", ...
    LineWidth=1.4, DisplayName="deseado");
scatter(ax, pFin(:, 1), pFin(:, 2), 45, "s", ...
    LineWidth=1.3, DisplayName="final");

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

function guardarFigura(fig, ruta, cfg)
exportgraphics(fig, ruta, Resolution=cfg.exportResolution);
close(fig);
end

function out = simularIBVSEstereo( ...
    cam, P, T0, Tdes, baseline, gain, maxIter, vmax)

T_R_L = se3([-baseline/2 0 0], "trvec");
T_R_R = se3([ baseline/2 0 0], "trvec");
TdesL = Tdes * T_R_L;
TdesR = Tdes * T_R_R;
pdL = normalizarPuntos(cam.project(P, pose=TdesL));
pdR = normalizarPuntos(cam.project(P, pose=TdesR));
T = T0;
N = size(P, 1);

pLHist = nan(maxIter, N, 2);
pRHist = nan(maxIter, N, 2);
errorHist = nan(maxIter, 1);
vHist = nan(maxIter, 1);

rL = [-baseline/2; 0; 0];
rR = [ baseline/2; 0; 0];
GL = [eye(3), zeros(3); -skew3(rL), eye(3)];
GR = [eye(3), zeros(3); -skew3(rR), eye(3)];
status = "max_iterations";

for k = 1:maxIter
    TL = T * T_R_L;
    TR = T * T_R_R;
    pL = normalizarPuntos(cam.project(P, pose=TL));
    pR = normalizarPuntos(cam.project(P, pose=TR));
    ZL = profundidadesPuntos(TL, P);
    ZR = profundidadesPuntos(TR, P);
    JL = cam.visjac_p(pL, ZL) * GL;
    JR = cam.visjac_p(pR, ZR) * GR;
    J = [JL; JR];
    e = [reshape((pdL - pL).', [], 1); ...
         reshape((pdR - pR).', [], 1)];
    v = gain * pinv(J) * e;

    if norm(v) > vmax
        v = vmax * v / norm(v);
    end

    pLHist(k, :, 1) = pL(:, 1);
    pLHist(k, :, 2) = pL(:, 2);
    pRHist(k, :, 1) = pR(:, 1);
    pRHist(k, :, 2) = pR(:, 2);
    errorHist(k) = sqrt(mean(e.^2));
    vHist(k) = norm(v);

    T = T * delta2se(v);
    T = se3(tformnorm(T.tform()));

    if errorHist(k) < 0.35
        status = "converged";
        break;
    end
end

iter = k;
pLHist = pLHist(1:iter, :, :);
pRHist = pRHist(1:iter, :, :);
errorHist = errorHist(1:iter);
vHist = vHist(1:iter);
[et, er] = errorPose(T, Tdes);

out = struct;
out.iterations = iter;
out.status = status;
out.pLeftHistory = pLHist;
out.pRightHistory = pRHist;
out.pLeftDesired = pdL;
out.pRightDesired = pdR;
out.errorRMS = errorHist;
out.finalFeatureRMS = errorHist(end);
out.velocityNorm = vHist;
out.finalCondition = cond(J);
out.poseTranslationError = et;
out.poseRotationError = er;
end

function S = skew3(v)
S = [
     0    -v(3)  v(2)
     v(3)  0    -v(1)
    -v(2)  v(1)  0
    ];
end

function I = crearTexturaObjetivo(n)
try
    I = imread("cameraman.tif");
    if ndims(I) == 3
        I = im2gray(I);
    end
    I = imresize(I, [n n]);
catch
    [X, Y] = meshgrid(1:n, 1:n);
    patron = mod(floor(X/30) + floor(Y/30), 2);
    I = uint8(60 + 150*patron);

    for k = 1:20
        cx = randi([40 n-40]);
        cy = randi([40 n-40]);
        r = randi([8 25]);
        mascara = (X - cx).^2 + (Y - cy).^2 <= r^2;
        I(mascara) = uint8(randi([10 245]));
    end
end
end

function [Iw, puntosDestino, tform] = renderizarPlano( ...
    I, cam, Pplano, Tcam)

[h, w] = size(I);
puntosFuente = [1 1; w 1; w h; 1 h];
puntosDestino = normalizarPuntos(cam.project(Pplano, pose=Tcam));
tform = fitgeotrans(puntosFuente, puntosDestino, "projective");
Rout = imref2d([1024 1024]);
Iw = imwarp(I, tform, OutputView=Rout, FillValues=0);
end

function out = ejecutarSURFIBVSRobusto( ...
    textura, cam, Pplano, T0, Tdes, maxIter)

[Ides, ~, tformDes] = renderizarPlano( ...
    textura, cam, Pplano, Tdes);

puntosDes = detectSURFFeatures(Ides, MetricThreshold=250);
puntosDes = selectStrongest(puntosDes, min(500, puntosDes.Count));
[featuresDes, validDes] = extractFeatures(Ides, puntosDes);

T = T0;
errorHist = nan(maxIter, 1);
matchCount = nan(maxIter, 1);
inlierCount = nan(maxIter, 1);
vHist = nan(maxIter, 1);
condHist = nan(maxIter, 1);
status = "max_iterations";

Iinitial = [];
initialCurrent = [];
initialDesired = [];
finalCurrent = [];
finalDesired = [];
Ifinal = [];

for k = 1:maxIter
    [Iactual, ~] = renderizarPlano(textura, cam, Pplano, T);

    puntosAct = detectSURFFeatures(Iactual, MetricThreshold=250);
    puntosAct = selectStrongest(puntosAct, min(500, puntosAct.Count));

    if puntosAct.Count < 8
        status = "few_features";
        break;
    end

    [featuresAct, validAct] = extractFeatures(Iactual, puntosAct);

    pares = matchFeatures( ...
        featuresAct, featuresDes, ...
        Unique=true, MaxRatio=0.72, MatchThreshold=80);

    matchCount(k) = size(pares, 1);

    if size(pares, 1) < 8
        status = "few_matches";
        break;
    end

    matchedAct = validAct(pares(:, 1));
    matchedDes = validDes(pares(:, 2));

    try
        [~, inlierAct, inlierDes] = estimateGeometricTransform2D( ...
            matchedAct, matchedDes, "projective", ...
            MaxDistance=3.0, Confidence=99.5, MaxNumTrials=2000);
        pAct = inlierAct.Location;
        pDes = inlierDes.Location;
    catch
        pAct = matchedAct.Location;
        pDes = matchedDes.Location;
    end

    if size(pAct, 1) < 6
        status = "few_inliers";
        break;
    end

    idx = seleccionarDistribuidos(pDes, min(60, size(pDes, 1)));
    pAct = pAct(idx, :);
    pDes = pDes(idx, :);
    inlierCount(k) = size(pAct, 1);

    % Convertir los puntos deseados a coordenadas de la textura.
    pTextura = transformPointsInverse(tformDes, pDes);
    Pmundo = texturaAMundo(pTextura, size(textura), Pplano);
    Z = profundidadesPuntos(T, Pmundo);

    validos = isfinite(Z) & Z > 0 & ...
        all(isfinite(pAct), 2) & all(isfinite(pDes), 2);
    pAct = pAct(validos, :);
    pDes = pDes(validos, :);
    Z = Z(validos);

    if size(pAct, 1) < 6
        status = "few_valid_points";
        break;
    end

    J = cam.visjac_p(pAct, Z);
    e = pDes - pAct;
    evec = reshape(e.', [], 1);
    v = 0.06 * pinv(J) * evec;

    vmax = 0.10;
    if norm(v) > vmax
        v = vmax * v / norm(v);
    end

    errorHist(k) = sqrt(mean(e.^2, "all"));
    vHist(k) = norm(v);
    condHist(k) = cond(J);

    if k == 1
        Iinitial = Iactual;
        initialCurrent = pAct;
        initialDesired = pDes;
    end

    Ifinal = Iactual;
    finalCurrent = pAct;
    finalDesired = pDes;

    T = T * delta2se(v);
    T = se3(tformnorm(T.tform()));

    if errorHist(k) < 1.5
        status = "converged";
        break;
    end
end

iter = k;
errorHist = errorHist(1:iter);
matchCount = matchCount(1:iter);
inlierCount = inlierCount(1:iter);
vHist = vHist(1:iter);
condHist = condHist(1:iter);

% Volver a obtener correspondencias en la pose final real.
[Ifinal, ~] = renderizarPlano(textura, cam, Pplano, T);
[pFinalAct, pFinalDes] = obtenerCorrespondenciasSURFRobustas( ...
    Ifinal, Ides, featuresDes, validDes);

if size(pFinalAct, 1) >= 6
    finalCurrent = pFinalAct;
    finalDesired = pFinalDes;
    finalError = sqrt(mean((pFinalDes - pFinalAct).^2, "all"));
else
    finalError = errorHist(end);
end

[et, er] = errorPose(T, Tdes);

out = struct;
out.iterations = iter;
out.status = status;
out.initialImage = Iinitial;
out.finalImage = Ifinal;
out.desiredImage = Ides;
out.initialCurrentPoints = initialCurrent;
out.initialDesiredPoints = initialDesired;
out.finalCurrentPoints = finalCurrent;
out.finalDesiredPoints = finalDesired;
out.errorHistory = errorHist;
out.matchCount = matchCount;
out.inlierCount = inlierCount;
out.finalError = finalError;
out.maxVelocity = max(vHist, [], "omitnan");
out.finalCondition = condHist(find(isfinite(condHist), 1, "last"));
out.poseTranslationError = et;
out.poseRotationError = er;
end

function [pAct, pDes] = obtenerCorrespondenciasSURFRobustas( ...
    Iact, Ides, featuresDes, validDes)

ptsAct = detectSURFFeatures(Iact, MetricThreshold=250);
ptsAct = selectStrongest(ptsAct, min(500, ptsAct.Count));
[fAct, vAct] = extractFeatures(Iact, ptsAct);

pares = matchFeatures(fAct, featuresDes, ...
    Unique=true, MaxRatio=0.72, MatchThreshold=80);

if size(pares, 1) < 6
    pAct = zeros(0, 2);
    pDes = zeros(0, 2);
    return;
end

mAct = vAct(pares(:, 1));
mDes = validDes(pares(:, 2));

try
    [~, inAct, inDes] = estimateGeometricTransform2D( ...
        mAct, mDes, "projective", ...
        MaxDistance=3.0, Confidence=99.5, MaxNumTrials=2000);
    pAct = inAct.Location;
    pDes = inDes.Location;
catch
    pAct = mAct.Location;
    pDes = mDes.Location;
end

idx = seleccionarDistribuidos(pDes, min(60, size(pDes, 1)));
pAct = pAct(idx, :);
pDes = pDes(idx, :);
end

function idx = seleccionarDistribuidos(p, nmax)
% Seleccion por maxima distancia para evitar rasgos concentrados.
N = size(p, 1);

if N <= nmax
    idx = (1:N).';
    return;
end

centro = mean(p, 1);
[~, primero] = max(sum((p - centro).^2, 2));
idx = zeros(nmax, 1);
idx(1) = primero;
dmin = sum((p - p(primero, :)).^2, 2);

for k = 2:nmax
    [~, siguiente] = max(dmin);
    idx(k) = siguiente;
    d = sum((p - p(siguiente, :)).^2, 2);
    dmin = min(dmin, d);
end
end

function P = texturaAMundo(pTex, tamImagen, Pplano)
h = tamImagen(1);
w = tamImagen(2);

xmin = Pplano(1, 1);
xmax = Pplano(2, 1);
ymin = Pplano(1, 2);
ymax = Pplano(4, 2);
z = Pplano(1, 3);

alpha = (pTex(:, 1) - 1) / max(w - 1, 1);
beta = (pTex(:, 2) - 1) / max(h - 1, 1);

X = xmin + alpha * (xmax - xmin);
Y = ymin + beta * (ymax - ymin);
P = [X Y z*ones(size(X))];
end
