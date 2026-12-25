%% EJERCICIO 5 - JACOBIANO DE IMAGEN PARA PAN Y TILT
% Deriva y verifica el Jacobiano de imagen cuando la camara
% esta limitada a movimientos de pan y tilt.
%
% Tambien analiza el caso donde los ejes de giro pasan por un
% punto desplazado respecto del centro optico.
%
% Convencion empleada:
%   q = [q_pan; q_tilt]
%
%   pan  : rotacion alrededor del eje y de la camara
%   tilt : rotacion alrededor del eje x de la camara
%
% Velocidad espacial de la camara:
%
%   nu = [omega_x omega_y omega_z vx vy vz]^T
%
% Resultados:
%   Informe/Ejercicio05_PanTilt/
%       01_ej5_campos_pan_tilt.png
%       02_ej5_verificacion.png
%       resultados_ej5.csv
%       resultados_ej5.txt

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

    rng(cfg.randomSeed, "twister");
end

fprintf("\n============================================================\n");
fprintf(" EJERCICIO 5 - JACOBIANO PAN-TILT\n");
fprintf("============================================================\n");

%% CARPETA DE RESULTADOS

if ~isfolder(cfg.reportDir)
    mkdir(cfg.reportDir);
end

folder = fullfile( ...
    cfg.reportDir, ...
    "Ejercicio05_PanTilt");

% Si se ejecuta directamente, solo elimina su propia carpeta.
if isfolder(folder)
    rmdir(folder, "s");
end

mkdir(folder);

%% CAMARA Y PUNTO DE PRUEBA

cam = CentralCamera("default");

% Punto observado, expresado en el sistema mundo.
P = [0.35 -0.20 3.0];

% La camara comienza coincidente con el sistema mundo.
T0 = se3();

% Proyeccion inicial del punto.
p = normalizarPuntos( ...
    cam.project(P, pose=T0));

Z = P(3);

fprintf("Punto espacial P = [%.4f %.4f %.4f] m\n", ...
    P(1), P(2), P(3));

fprintf("Punto de imagen p = [%.4f %.4f] pixeles\n", ...
    p(1), p(2));

%% JACOBIANO COMPLETO DEL PUNTO

Jp = cam.visjac_p( ...
    p, ...
    Z);

fprintf("\nJacobiano completo Jp, dimension %d x %d:\n", ...
    size(Jp, 1), size(Jp, 2));

disp(Jp);

%% =========================================================
% CASO 1: EJES DE PAN Y TILT PASAN POR EL CENTRO OPTICO
% ==========================================================

fprintf("\nCaso 1: ejes por el centro optico\n");

% Orden de las coordenadas articulares:
%
%   qdot = [pan_dot; tilt_dot]
%
% El pan es una rotacion alrededor de y.
% El tilt es una rotacion alrededor de x.

omegaPan = [
    0
    1
    0
    ];

omegaTilt = [
    1
    0
    0
    ];

% Matriz que convierte velocidades pan-tilt en velocidad
% espacial de la camara.
%
% nu = S_centro * qdot

S_centro = [
    omegaPan,  omegaTilt
    zeros(3, 2)
    ];

% Jacobiano reducido 2x2.
J_panTilt_centro = Jp * S_centro;

fprintf("Matriz de movimiento S_centro:\n");
disp(S_centro);

fprintf("Jacobiano reducido J_panTilt_centro:\n");
disp(J_panTilt_centro);

%% =========================================================
% CASO 2: PIVOTE DESPLAZADO RESPECTO DEL CENTRO OPTICO
% ==========================================================

fprintf("Caso 2: ejes desplazados respecto del centro optico\n");

% Distancia entre el centro optico y el pivote.
d = 0.15;

% Vector desde el centro optico C hasta el punto de giro Q.
%
% Se coloca el pivote 15 cm detras del centro optico,
% sobre el eje z negativo de la camara.
c_CQ = [
    0
    0
    -d
    ];

% Cuando la camara gira alrededor de un punto diferente
% del centro optico, el centro de la camara tambien se traslada.
%
% Para cada eje:
%
%   v_C = -omega x c_CQ

vPan = -cross( ...
    omegaPan, ...
    c_CQ);

vTilt = -cross( ...
    omegaTilt, ...
    c_CQ);

% Nueva matriz de movimiento.
S_desplazado = [
    omegaPan, omegaTilt
    vPan,     vTilt
    ];

J_panTilt_desplazado = Jp * S_desplazado;

fprintf("Vector centro-pivote c_CQ:\n");
disp(c_CQ.');

fprintf("Velocidad lineal causada por pan:\n");
disp(vPan.');

fprintf("Velocidad lineal causada por tilt:\n");
disp(vTilt.');

fprintf("Matriz de movimiento S_desplazado:\n");
disp(S_desplazado);

fprintf("Jacobiano reducido J_panTilt_desplazado:\n");
disp(J_panTilt_desplazado);

%% DIFERENCIA ENTRE AMBOS JACOBIANOS

DeltaJ = ...
    J_panTilt_desplazado - ...
    J_panTilt_centro;

fprintf("Termino adicional debido al desplazamiento del pivote:\n");
disp(DeltaJ);

%% =========================================================
% VERIFICACION POR DIFERENCIAS FINITAS
% ==========================================================

fprintf("Verificacion numerica por diferencias finitas\n");

% Velocidades articulares de prueba.
qdotPrueba = [
     0.25
    -0.18
    ];

% Velocidades espaciales correspondientes.
nuCentro = S_centro * qdotPrueba;
nuDesplazado = S_desplazado * qdotPrueba;

% Prediccion mediante el Jacobiano reducido.
puntoDotCentroPred = ...
    J_panTilt_centro * qdotPrueba;

puntoDotDesplazadoPred = ...
    J_panTilt_desplazado * qdotPrueba;

% Paso pequeno para aproximar la derivada.
epsilon = 1e-7;

% Perturbacion de la pose para el caso centrado.
TcentroPerturbada = ...
    T0 * delta2se(nuCentro * epsilon);

pCentroPerturbado = normalizarPuntos( ...
    cam.project(P, pose=TcentroPerturbada));

puntoDotCentroNum = ...
    (pCentroPerturbado - p).' / epsilon;

% Perturbacion de la pose para el caso desplazado.
TdesplazadaPerturbada = ...
    T0 * delta2se(nuDesplazado * epsilon);

pDesplazadoPerturbado = normalizarPuntos( ...
    cam.project(P, pose=TdesplazadaPerturbada));

puntoDotDesplazadoNum = ...
    (pDesplazadoPerturbado - p).' / epsilon;

% Errores de comprobacion.
errorCentro = norm( ...
    puntoDotCentroPred - ...
    puntoDotCentroNum);

errorDesplazado = norm( ...
    puntoDotDesplazadoPred - ...
    puntoDotDesplazadoNum);

fprintf("qdot de prueba [pan tilt]:\n");
disp(qdotPrueba.');

fprintf("Prediccion centrada [u_dot v_dot]:\n");
disp(puntoDotCentroPred.');

fprintf("Resultado numerico centrado:\n");
disp(puntoDotCentroNum.');

fprintf("Error de verificacion centrado: %.12e\n", ...
    errorCentro);

fprintf("Prediccion desplazada [u_dot v_dot]:\n");
disp(puntoDotDesplazadoPred.');

fprintf("Resultado numerico desplazado:\n");
disp(puntoDotDesplazadoNum.');

fprintf("Error de verificacion desplazado: %.12e\n", ...
    errorDesplazado);

%% =========================================================
% DEPENDENCIA CON LA PROFUNDIDAD
% ==========================================================

% Si los ejes pasan por el centro optico, el Jacobiano pan-tilt
% contiene solamente columnas rotacionales y no depende de Z.
%
% Si el pivote esta desplazado, aparecen columnas traslacionales,
% que contienen terminos inversamente proporcionales a Z.

profundidades = linspace( ...
    0.6, ...
    6.0, ...
    150);

diferenciaProfundidad = zeros( ...
    size(profundidades));

normaCentroProfundidad = zeros( ...
    size(profundidades));

normaDesplazadaProfundidad = zeros( ...
    size(profundidades));

for i = 1:numel(profundidades)

    Zi = profundidades(i);

    Ji = cam.visjac_p( ...
        p, ...
        Zi);

    Jcentro_i = Ji * S_centro;
    Jdesplazado_i = Ji * S_desplazado;

    diferenciaProfundidad(i) = norm( ...
        Jdesplazado_i - Jcentro_i, ...
        "fro");

    normaCentroProfundidad(i) = norm( ...
        Jcentro_i, ...
        "fro");

    normaDesplazadaProfundidad(i) = norm( ...
        Jdesplazado_i, ...
        "fro");
end

%% =========================================================
% FIGURA 1: CAMPOS DE FLUJO PAN-TILT
% ==========================================================

uValores = 100:150:1000;
vValores = 100:150:1000;

[U, V] = meshgrid( ...
    uValores, ...
    vValores);

Zcampo = 2.0;

% Cuatro campos:
%   1. Pan centrado
%   2. Tilt centrado
%   3. Pan desplazado
%   4. Tilt desplazado

[dU1, dV1] = calcularCampoReducido( ...
    cam, U, V, Zcampo, S_centro, [1; 0]);

[dU2, dV2] = calcularCampoReducido( ...
    cam, U, V, Zcampo, S_centro, [0; 1]);

[dU3, dV3] = calcularCampoReducido( ...
    cam, U, V, Zcampo, S_desplazado, [1; 0]);

[dU4, dV4] = calcularCampoReducido( ...
    cam, U, V, Zcampo, S_desplazado, [0; 1]);

magnitudGlobal = max([
    hypot(dU1, dV1), ...
    hypot(dU2, dV2), ...
    hypot(dU3, dV3), ...
    hypot(dU4, dV4)
    ], [], "all");

if magnitudGlobal > 0
    escalaCampo = 65 / magnitudGlobal;
else
    escalaCampo = 1;
end

fig = figure( ...
    Name="ej5_campos_pan_tilt", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 900]);

tl = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

ax = nexttile(tl);

dibujarCampo( ...
    ax, ...
    U, V, ...
    dU1, dV1, ...
    escalaCampo, ...
    "Pan, eje por el centro optico");

ax = nexttile(tl);

dibujarCampo( ...
    ax, ...
    U, V, ...
    dU2, dV2, ...
    escalaCampo, ...
    "Tilt, eje por el centro optico");

ax = nexttile(tl);

dibujarCampo( ...
    ax, ...
    U, V, ...
    dU3, dV3, ...
    escalaCampo, ...
    "Pan, pivote desplazado 0.15 m");

ax = nexttile(tl);

dibujarCampo( ...
    ax, ...
    U, V, ...
    dU4, dV4, ...
    escalaCampo, ...
    "Tilt, pivote desplazado 0.15 m");

title( ...
    tl, ...
    "Jacobiano de imagen para movimientos pan y tilt");

exportgraphics( ...
    fig, ...
    fullfile(folder, "01_ej5_campos_pan_tilt.png"), ...
    Resolution=cfg.exportResolution);

close(fig);

%% =========================================================
% FIGURA 2: VERIFICACION Y EFECTO DE LA PROFUNDIDAD
% ==========================================================

fig = figure( ...
    Name="ej5_verificacion", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 850]);

tl = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

%% Prediccion frente a diferencia finita: centro

ax = nexttile(tl);

datosCentro = [
    puntoDotCentroPred(:), ...
    puntoDotCentroNum(:)
    ];

bar( ...
    ax, ...
    datosCentro);

grid(ax, "on");

set( ...
    ax, ...
    XTick=1:2, ...
    XTickLabel={"u punto", "v punto"});

ylabel(ax, "Velocidad de imagen (pixel/s)");
title(ax, "Ejes por el centro optico");

legend( ...
    ax, ...
    "Jacobiano", ...
    "Diferencia finita", ...
    Location="best");

%% Prediccion frente a diferencia finita: desplazado

ax = nexttile(tl);

datosDesplazado = [
    puntoDotDesplazadoPred(:), ...
    puntoDotDesplazadoNum(:)
    ];

bar( ...
    ax, ...
    datosDesplazado);

grid(ax, "on");

set( ...
    ax, ...
    XTick=1:2, ...
    XTickLabel={"u punto", "v punto"});

ylabel(ax, "Velocidad de imagen (pixel/s)");
title(ax, "Pivote desplazado");

legend( ...
    ax, ...
    "Jacobiano", ...
    "Diferencia finita", ...
    Location="best");

%% Diferencia entre Jacobianos frente a profundidad

ax = nexttile(tl);

plot( ...
    ax, ...
    profundidades, ...
    diferenciaProfundidad, ...
    LineWidth=1.5);

grid(ax, "on");

xlabel(ax, "Profundidad Z (m)");
ylabel(ax, "Norma de J desplazado - J centrado");
title(ax, "Efecto del desplazamiento frente a profundidad");

%% Normas de ambos Jacobianos

ax = nexttile(tl);

plot( ...
    ax, ...
    profundidades, ...
    normaCentroProfundidad, ...
    LineWidth=1.5, ...
    DisplayName="ejes centrados");

hold(ax, "on");

plot( ...
    ax, ...
    profundidades, ...
    normaDesplazadaProfundidad, ...
    LineWidth=1.5, ...
    DisplayName="pivote desplazado");

grid(ax, "on");

xlabel(ax, "Profundidad Z (m)");
ylabel(ax, "Norma de Frobenius");
title(ax, "Dependencia del Jacobiano con Z");

legend(ax, Location="best");

title( ...
    tl, ...
    "Verificacion numerica del Jacobiano pan-tilt");

exportgraphics( ...
    fig, ...
    fullfile(folder, "02_ej5_verificacion.png"), ...
    Resolution=cfg.exportResolution);

close(fig);

%% =========================================================
% TABLA DE RESULTADOS
% ==========================================================

Caso = [
    "Ejes por el centro optico"
    "Pivote desplazado"
    ];

Offset_m = [
    0
    d
    ];

J11 = [
    J_panTilt_centro(1, 1)
    J_panTilt_desplazado(1, 1)
    ];

J12 = [
    J_panTilt_centro(1, 2)
    J_panTilt_desplazado(1, 2)
    ];

J21 = [
    J_panTilt_centro(2, 1)
    J_panTilt_desplazado(2, 1)
    ];

J22 = [
    J_panTilt_centro(2, 2)
    J_panTilt_desplazado(2, 2)
    ];

PrediccionU = [
    puntoDotCentroPred(1)
    puntoDotDesplazadoPred(1)
    ];

PrediccionV = [
    puntoDotCentroPred(2)
    puntoDotDesplazadoPred(2)
    ];

NumericoU = [
    puntoDotCentroNum(1)
    puntoDotDesplazadoNum(1)
    ];

NumericoV = [
    puntoDotCentroNum(2)
    puntoDotDesplazadoNum(2)
    ];

ErrorVerificacion = [
    errorCentro
    errorDesplazado
    ];

resultados = table( ...
    Caso, ...
    Offset_m, ...
    J11, ...
    J12, ...
    J21, ...
    J22, ...
    PrediccionU, ...
    PrediccionV, ...
    NumericoU, ...
    NumericoV, ...
    ErrorVerificacion);

writetable( ...
    resultados, ...
    fullfile(folder, "resultados_ej5.csv"));

%% =========================================================
% DESARROLLO MATEMATICO PARA EL INFORME
% ==========================================================

rutaTexto = fullfile( ...
    folder, ...
    "resultados_ej5.txt");

fid = fopen( ...
    rutaTexto, ...
    "w", ...
    "n", ...
    "UTF-8");

if fid == -1
    error( ...
        "Ejercicio5:Archivo", ...
        "No se pudo crear resultados_ej5.txt.");
end

cerrarTexto = onCleanup( ...
    @() fclose(fid)); %#ok<NASGU>

fprintf(fid, ...
    "EJERCICIO 5 - JACOBIANO DE IMAGEN PAN-TILT\n\n");

fprintf(fid, ...
    "CONVENCION\n");

fprintf(fid, ...
    "q = [q_pan q_tilt]^T\n");

fprintf(fid, ...
    "pan: rotacion alrededor del eje y.\n");

fprintf(fid, ...
    "tilt: rotacion alrededor del eje x.\n");

fprintf(fid, ...
    "nu = [omega_x omega_y omega_z vx vy vz]^T.\n\n");

fprintf(fid, ...
    "PUNTO UTILIZADO\n");

fprintf(fid, ...
    "P = [%.10f %.10f %.10f] m\n", ...
    P(1), P(2), P(3));

fprintf(fid, ...
    "p = [%.10f %.10f] pixeles\n\n", ...
    p(1), p(2));

fprintf(fid, ...
    "JACOBIANO COMPLETO Jp\n\n");

imprimirMatriz(fid, Jp);

fprintf(fid, ...
    "\nCASO 1: EJES POR EL CENTRO OPTICO\n\n");

fprintf(fid, ...
    "nu = S_centro*qdot\n\n");

fprintf(fid, ...
    "S_centro =\n");

imprimirMatriz(fid, S_centro);

fprintf(fid, ...
    "\nJ_pan_tilt = Jp*S_centro\n\n");

imprimirMatriz(fid, J_panTilt_centro);

fprintf(fid, ...
    "\nComo solamente se emplean las columnas rotacionales de Jp,\n");

fprintf(fid, ...
    "el Jacobiano pan-tilt centrado no depende de la profundidad Z.\n\n");

fprintf(fid, ...
    "Para una camara con focal isotropica f y coordenadas de imagen\n");

fprintf(fid, ...
    "centradas u_bar y v_bar, el resultado es:\n\n");

fprintf(fid, ...
    "J_pt_centro =\n");

fprintf(fid, ...
    "[ -(f^2+u_bar^2)/f,       u_bar*v_bar/f ]\n");

fprintf(fid, ...
    "[ -u_bar*v_bar/f,         (f^2+v_bar^2)/f ]\n\n");

fprintf(fid, ...
    "CASO 2: PIVOTE DESPLAZADO\n\n");

fprintf(fid, ...
    "El punto de giro se encuentra a %.6f m detras del centro optico.\n", ...
    d);

fprintf(fid, ...
    "c_CQ = [0 0 -d]^T.\n\n");

fprintf(fid, ...
    "La velocidad lineal del centro de la camara es:\n");

fprintf(fid, ...
    "v_C = -omega x c_CQ.\n\n");

fprintf(fid, ...
    "Para pan:\n");

fprintf(fid, ...
    "v_pan = [%.10f %.10f %.10f]^T\n\n", ...
    vPan(1), vPan(2), vPan(3));

fprintf(fid, ...
    "Para tilt:\n");

fprintf(fid, ...
    "v_tilt = [%.10f %.10f %.10f]^T\n\n", ...
    vTilt(1), vTilt(2), vTilt(3));

fprintf(fid, ...
    "S_desplazado =\n");

imprimirMatriz(fid, S_desplazado);

fprintf(fid, ...
    "\nJ_pan_tilt_desplazado = Jp*S_desplazado\n\n");

imprimirMatriz(fid, J_panTilt_desplazado);

fprintf(fid, ...
    "\nEl Jacobiano puede escribirse como:\n\n");

fprintf(fid, ...
    "J_pt_desplazado(:,1) = Jp(:,2) + d*Jp(:,4)\n");

fprintf(fid, ...
    "J_pt_desplazado(:,2) = Jp(:,1) - d*Jp(:,5)\n\n");

fprintf(fid, ...
    "Por tanto aparecen columnas traslacionales. Estas columnas\n");

fprintf(fid, ...
    "contienen terminos 1/Z, por lo que el Jacobiano pasa a depender\n");

fprintf(fid, ...
    "de la profundidad del punto observado.\n\n");

fprintf(fid, ...
    "VERIFICACION NUMERICA\n\n");

fprintf(fid, ...
    "qdot = [%.10f %.10f]^T rad/s\n\n", ...
    qdotPrueba(1), qdotPrueba(2));

fprintf(fid, ...
    "Caso centrado:\n");

fprintf(fid, ...
    "Prediccion = [%.12f %.12f] pixel/s\n", ...
    puntoDotCentroPred(1), ...
    puntoDotCentroPred(2));

fprintf(fid, ...
    "Numerico = [%.12f %.12f] pixel/s\n", ...
    puntoDotCentroNum(1), ...
    puntoDotCentroNum(2));

fprintf(fid, ...
    "Error = %.12e\n\n", ...
    errorCentro);

fprintf(fid, ...
    "Caso desplazado:\n");

fprintf(fid, ...
    "Prediccion = [%.12f %.12f] pixel/s\n", ...
    puntoDotDesplazadoPred(1), ...
    puntoDotDesplazadoPred(2));

fprintf(fid, ...
    "Numerico = [%.12f %.12f] pixel/s\n", ...
    puntoDotDesplazadoNum(1), ...
    puntoDotDesplazadoNum(2));

fprintf(fid, ...
    "Error = %.12e\n\n", ...
    errorDesplazado);

fprintf(fid, ...
    "CONCLUSION\n");

fprintf(fid, ...
    "Cuando los ejes de pan y tilt atraviesan el centro optico,\n");

fprintf(fid, ...
    "la camara realiza rotaciones puras y el Jacobiano reducido se\n");

fprintf(fid, ...
    "forma seleccionando las columnas de omega_y y omega_x de Jp.\n");

fprintf(fid, ...
    "Cuando el punto de giro esta desplazado, cada rotacion produce\n");

fprintf(fid, ...
    "tambien una traslacion del centro optico. El Jacobiano reducido\n");

fprintf(fid, ...
    "incluye entonces columnas traslacionales y depende de la profundidad.\n");

fprintf("\nEjercicio 5 completado.\n");
fprintf("Resultados guardados en:\n");
fprintf("  %s\n", char(folder));

%% =========================================================
% FUNCIONES LOCALES
% ==========================================================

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
    "Ejercicio5:Puntos", ...
    "Los puntos deben tener formato N x 2.");

end

function [dU, dV] = calcularCampoReducido( ...
    cam, U, V, Z, S, qdot)
%CALCULARCAMPOREDUCIDO Calcula el campo para pan o tilt.

dU = zeros(size(U));
dV = zeros(size(V));

for k = 1:numel(U)

    punto = [
        U(k) V(k)
        ];

    Jp = cam.visjac_p( ...
        punto, ...
        Z);

    Jreducido = Jp * S;

    flujo = Jreducido * qdot;

    dU(k) = flujo(1);
    dV(k) = flujo(2);
end

end

function dibujarCampo( ...
    ax, U, V, dU, dV, escala, tituloGrafica)
%DIBUJARCAMPO Representa un campo de flujo.

quiver( ...
    ax, ...
    U, ...
    V, ...
    dU * escala, ...
    dV * escala, ...
    0, ...
    LineWidth=1.1);

hold(ax, "on");

scatter( ...
    ax, ...
    U(:), ...
    V(:), ...
    15, ...
    "filled");

grid(ax, "on");

set(ax, ...
    "YDir", ...
    "reverse");

xlim(ax, [0 1024]);
ylim(ax, [0 1024]);

axis(ax, "square");

xlabel(ax, "u (pixeles)");
ylabel(ax, "v (pixeles)");
title(ax, tituloGrafica);

end

function imprimirMatriz(fid, M)
%IMPRIMIRMATRIZ Escribe una matriz en el archivo de texto.

for fila = 1:size(M, 1)

    for columna = 1:size(M, 2)

        fprintf(fid, ...
            "% .12f", ...
            M(fila, columna));

        if columna < size(M, 2)
            fprintf(fid, "  ");
        end
    end

    fprintf(fid, "\n");
end

end