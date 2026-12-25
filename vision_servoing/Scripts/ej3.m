%% EJERCICIO 3 - ESPACIO NULO DEL JACOBIANO DE DOS PUNTOS
% Para dos puntos, el Jacobiano visual apilado tiene dimension 4x6.
%
% El ejercicio solicita determinar a que movimientos de camara
% corresponden las dos columnas de su espacio nulo.
%
% Se realiza:
%   1. Construccion del Jacobiano de los dos puntos.
%   2. Calculo de rango y espacio nulo.
%   3. Obtencion de dos movimientos fisicamente interpretables.
%   4. Verificacion numerica de J*xi = 0.
%   5. Generacion de una figura y archivos para el informe.
%
% Resultados:
%   Informe/Ejercicio03_EspacioNulo/
%       01_ej3_movimientos_nulos.png
%       resultados_ej3.csv
%       resultados_ej3.txt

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
fprintf(" EJERCICIO 3 - ESPACIO NULO DEL JACOBIANO\n");
fprintf("============================================================\n");

%% CARPETA DE RESULTADOS

if ~isfolder(cfg.reportDir)
    mkdir(cfg.reportDir);
end

folder = fullfile( ...
    cfg.reportDir, ...
    "Ejercicio03_EspacioNulo");

% Si se ejecuta ej3 directamente, solo se elimina su carpeta.
if isfolder(folder)
    rmdir(folder, "s");
end

mkdir(folder);

%% CAMARA

cam = CentralCamera("default");

%% DEFINICION DE LOS DOS PUNTOS

% Se elige una configuracion simetrica para que los dos movimientos
% nulos puedan interpretarse claramente.

a = 0.75;
Z0 = 2.0;

P1 = [-a 0 Z0];
P2 = [ a 0 Z0];

% Parametros intrinsecos en pixeles.
rho = cam.rho;

if isscalar(rho)
    rho = [rho rho];
end

fpx = cam.f / rho(1);
fpy = cam.f / rho(2);

pp = reshape(cam.pp, 1, 2);

% Proyeccion de los puntos sobre la imagen.
p1 = [
    pp(1) + fpx * P1(1) / P1(3), ...
    pp(2) + fpy * P1(2) / P1(3)
    ];

p2 = [
    pp(1) + fpx * P2(1) / P2(3), ...
    pp(2) + fpy * P2(2) / P2(3)
    ];

fprintf("Punto 1 en imagen: [%.3f %.3f] pixeles\n", p1(1), p1(2));
fprintf("Punto 2 en imagen: [%.3f %.3f] pixeles\n", p2(1), p2(2));

%% JACOBIANOS INDIVIDUALES

J1 = cam.visjac_p( ...
    p1, ...
    Z0);

J2 = cam.visjac_p( ...
    p2, ...
    Z0);

% Jacobiano apilado de dimension 4x6.
J = [
    J1
    J2
    ];

rangoJ = rank(J);
nulidadJ = size(J, 2) - rangoJ;

% Base numerica calculada por MATLAB.
N = null(J);

fprintf("Dimension de J: %d x %d\n", size(J, 1), size(J, 2));
fprintf("Rango de J: %d\n", rangoJ);
fprintf("Dimension del espacio nulo: %d\n", nulidadJ);

%% =========================================================
% MOVIMIENTO NULO 1
% ROTACION ALREDEDOR DE LA RECTA QUE UNE LOS DOS PUNTOS
% ==========================================================

% La recta entre los puntos tiene direccion x.
%
% Para una rotacion alrededor de un eje de direccion omega que
% pasa por q, la parte traslacional de la velocidad es:
%
%   v = -omega x q

omega1 = [1; 0; 0];

q1 = P1(:);

v1 = -cross( ...
    omega1, ...
    q1);

xi1 = [
    omega1
    v1
    ];

% Para la configuracion elegida:
%
% xi1 = [1 0 0 0 Z0 0]^T
%
% Esto representa una rotacion alrededor de la linea que une P1 y P2.

%% =========================================================
% MOVIMIENTO NULO 2
% ROTACION Y TRASLACION ACOPLADAS
% ==========================================================

% Coordenada normalizada horizontal de los puntos.
s = a / Z0;

% Distancia del eje virtual de rotacion.
d = Z0 * (1 + s^2);

omega2 = [0; 1; 0];

q2 = [0; 0; d];

v2 = -cross( ...
    omega2, ...
    q2);

xi2 = [
    omega2
    v2
    ];

% Para esta configuracion:
%
% xi2 = [0 1 0 -d 0 0]^T
%
% Es una rotacion alrededor de un eje paralelo al eje y situado
% sobre el eje optico a una distancia d.
%
% Los puntos cambian de profundidad, pero no cambian su posicion
% en la imagen de manera instantanea.

%% VERIFICACION DE LOS MOVIMIENTOS

residuo1 = norm(J * xi1);
residuo2 = norm(J * xi2);

residuoN1 = norm(J * N(:, 1));
residuoN2 = norm(J * N(:, 2));

% Comparacion entre el subespacio analitico y el calculado por MATLAB.
Qfisico = orth([xi1 xi2]);

errorSubespacio = norm( ...
    (eye(6) - N * N.') * Qfisico, ...
    "fro");

fprintf("\nMovimiento nulo 1:\n");
disp(xi1.');

fprintf("Norma de J*xi1: %.6e\n", residuo1);

fprintf("\nMovimiento nulo 2:\n");
disp(xi2.');

fprintf("Norma de J*xi2: %.6e\n", residuo2);

fprintf( ...
    "Error entre el espacio fisico y null(J): %.6e\n", ...
    errorSubespacio);

%% VELOCIDADES DE IMAGEN

velocidadImagen1 = J * xi1;
velocidadImagen2 = J * xi2;

%% VALORES SINGULARES COMPLETOS

% J tiene cuatro filas y seis columnas.
% J'*J permite visualizar seis valores singulares, incluyendo
% los dos asociados al espacio nulo.

JJ = J.' * J;

JJ = 0.5 * (JJ + JJ.');

autovalores = eig(JJ);

autovalores = max( ...
    real(autovalores), ...
    0);

valoresSingulares = sqrt(autovalores);

valoresSingulares = sort( ...
    valoresSingulares, ...
    "descend");

%% =========================================================
% FIGURA PARA EL INFORME
% ==========================================================

fig = figure( ...
    Name="ej3_movimientos_nulos", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 900]);

distribucion = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

%% Grafica 1: primer movimiento

ax1 = nexttile(distribucion);

dibujarGeometria( ...
    ax1, ...
    P1, ...
    P2, ...
    [0 0 Z0], ...
    [1 0 0], ...
    v1, ...
    "Modo 1: rotacion sobre la linea entre los puntos");

%% Grafica 2: segundo movimiento

ax2 = nexttile(distribucion);

dibujarGeometria( ...
    ax2, ...
    P1, ...
    P2, ...
    q2.', ...
    [0 1 0], ...
    v2, ...
    "Modo 2: rotacion y traslacion acopladas");

%% Grafica 3: valores singulares

ax3 = nexttile(distribucion);

semilogy( ...
    ax3, ...
    1:6, ...
    max(valoresSingulares, 1e-14), ...
    "o-", ...
    LineWidth=1.4, ...
    MarkerSize=7);

grid(ax3, "on");

xlabel(ax3, "Indice");
ylabel(ax3, "Valor singular");
title(ax3, "Dos direcciones nulas");

xticks(ax3, 1:6);

textoRango = sprintf( ...
    'rango(J) = %d, nulidad(J) = %d', ...
    rangoJ, ...
    nulidadJ);

text( ...
    ax3, ...
    3.2, ...
    max(valoresSingulares) * 1e-4, ...
    textoRango);

%% Grafica 4: residuos numericos

ax4 = nexttile(distribucion);

residuos = [
    residuo1
    residuo2
    residuoN1
    residuoN2
    ];

nombresResiduos = categorical({
    'fisico 1'
    'fisico 2'
    'null(J) 1'
    'null(J) 2'
    });

bar( ...
    ax4, ...
    nombresResiduos, ...
    max(residuos, 1e-16));

set(ax4, ...
    "YScale", ...
    "log");

grid(ax4, "on");

ylabel(ax4, "Norma de J xi");
title(ax4, "Verificacion de movimiento nulo");

title( ...
    distribucion, ...
    "Espacio nulo del Jacobiano visual de dos puntos");

exportgraphics( ...
    fig, ...
    fullfile(folder, "01_ej3_movimientos_nulos.png"), ...
    Resolution=cfg.exportResolution);

close(fig);

%% =========================================================
% TABLA DE RESULTADOS
% ==========================================================

Modo = [
    "Movimiento nulo 1"
    "Movimiento nulo 2"
    ];

OmegaX = [
    xi1(1)
    xi2(1)
    ];

OmegaY = [
    xi1(2)
    xi2(2)
    ];

OmegaZ = [
    xi1(3)
    xi2(3)
    ];

Vx = [
    xi1(4)
    xi2(4)
    ];

Vy = [
    xi1(5)
    xi2(5)
    ];

Vz = [
    xi1(6)
    xi2(6)
    ];

Norma_Jxi = [
    residuo1
    residuo2
    ];

Descripcion = [
    "Rotacion alrededor de la recta que une los dos puntos"
    "Rotacion en y combinada con traslacion en x"
    ];

resultados = table( ...
    Modo, ...
    OmegaX, ...
    OmegaY, ...
    OmegaZ, ...
    Vx, ...
    Vy, ...
    Vz, ...
    Norma_Jxi, ...
    Descripcion);

writetable( ...
    resultados, ...
    fullfile(folder, "resultados_ej3.csv"));

%% =========================================================
% DESARROLLO MATEMATICO PARA EL INFORME
% ==========================================================

rutaTexto = fullfile( ...
    folder, ...
    "resultados_ej3.txt");

fid = fopen( ...
    rutaTexto, ...
    "w", ...
    "n", ...
    "UTF-8");

if fid == -1
    error( ...
        "Ejercicio3:Archivo", ...
        "No se pudo crear resultados_ej3.txt.");
end

cerrarTexto = onCleanup( ...
    @() fclose(fid)); %#ok<NASGU>

fprintf(fid, ...
    "EJERCICIO 3 - ESPACIO NULO DEL JACOBIANO DE DOS PUNTOS\n\n");

fprintf(fid, ...
    "CONFIGURACION UTILIZADA\n");

fprintf(fid, ...
    "P1 = [%.6f %.6f %.6f] m\n", ...
    P1(1), P1(2), P1(3));

fprintf(fid, ...
    "P2 = [%.6f %.6f %.6f] m\n", ...
    P2(1), P2(2), P2(3));

fprintf(fid, ...
    "p1 = [%.6f %.6f] pixeles\n", ...
    p1(1), p1(2));

fprintf(fid, ...
    "p2 = [%.6f %.6f] pixeles\n\n", ...
    p2(1), p2(2));

fprintf(fid, ...
    "JACOBIANO APILADO J = [J1; J2]\n\n");

for fila = 1:size(J, 1)

    fprintf(fid, ...
        "% .10f  % .10f  % .10f  % .10f  % .10f  % .10f\n", ...
        J(fila, 1), ...
        J(fila, 2), ...
        J(fila, 3), ...
        J(fila, 4), ...
        J(fila, 5), ...
        J(fila, 6));
end

fprintf(fid, "\n");

fprintf(fid, ...
    "Rango de J: %d\n", ...
    rangoJ);

fprintf(fid, ...
    "Numero de columnas: %d\n", ...
    size(J, 2));

fprintf(fid, ...
    "Dimension del espacio nulo: %d\n\n", ...
    nulidadJ);

fprintf(fid, ...
    "DERIVACION\n\n");

fprintf(fid, ...
    "Los puntos se encuentran en x1 = -s, x2 = s, y1 = y2 = 0.\n");

fprintf(fid, ...
    "Para cada punto, las ecuaciones de velocidad cero son:\n\n");

fprintf(fid, ...
    "0 = -(1+s^2)*omega_y - v_x/Z + x_i*v_z/Z\n");

fprintf(fid, ...
    "0 = omega_x - x_i*omega_z - v_y/Z\n\n");

fprintf(fid, ...
    "Al restar las ecuaciones correspondientes a ambos puntos:\n\n");

fprintf(fid, ...
    "v_z = 0\n");

fprintf(fid, ...
    "omega_z = 0\n\n");

fprintf(fid, ...
    "Las ecuaciones restantes son:\n\n");

fprintf(fid, ...
    "v_y = Z*omega_x\n");

fprintf(fid, ...
    "v_x = -Z*(1+s^2)*omega_y\n\n");

fprintf(fid, ...
    "Quedan dos parametros libres: omega_x y omega_y.\n\n");

fprintf(fid, ...
    "MOVIMIENTO NULO 1\n");

fprintf(fid, ...
    "xi1 = [1 0 0 0 %.10f 0]^T\n", ...
    Z0);

fprintf(fid, ...
    "Interpretacion: rotacion alrededor de la recta que une P1 y P2.\n");

fprintf(fid, ...
    "Norma de J*xi1 = %.12e\n\n", ...
    residuo1);

fprintf(fid, ...
    "MOVIMIENTO NULO 2\n");

fprintf(fid, ...
    "xi2 = [0 1 0 %.10f 0 0]^T\n", ...
    v2(1));

fprintf(fid, ...
    "Interpretacion: rotacion alrededor de un eje paralelo a y,\n");

fprintf(fid, ...
    "combinada con traslacion en x. Los puntos cambian de profundidad,\n");

fprintf(fid, ...
    "pero sus coordenadas de imagen no cambian instantaneamente.\n");

fprintf(fid, ...
    "Norma de J*xi2 = %.12e\n\n", ...
    residuo2);

fprintf(fid, ...
    "Error de comparacion con null(J): %.12e\n", ...
    errorSubespacio);

fprintf(fid, ...
    "\nCONCLUSION\n");

fprintf(fid, ...
    "El Jacobiano 4x6 tiene rango cuatro y un espacio nulo de\n");

fprintf(fid, ...
    "dimension dos. Por tanto existen dos movimientos instantaneos\n");

fprintf(fid, ...
    "independientes de la camara que no producen movimiento de los\n");

fprintf(fid, ...
    "dos puntos en el plano de imagen.\n");

fprintf("\nEjercicio 3 completado.\n");
fprintf("Resultados guardados en:\n");
fprintf("  %s\n", char(folder));

%% =========================================================
% FUNCIONES LOCALES
% ==========================================================

function dibujarGeometria( ...
    ax, P1, P2, puntoEje, direccionEje, velocidadTraslacion, titulo)
%DIBUJARGEOMETRIA Representa la camara, los puntos y el eje de giro.

hold(ax, "on");
grid(ax, "on");

% Centro de la camara.
scatter3( ...
    ax, ...
    0, ...
    0, ...
    0, ...
    70, ...
    "filled", ...
    DisplayName="camara");

% Puntos observados.
scatter3( ...
    ax, ...
    [P1(1) P2(1)], ...
    [P1(2) P2(2)], ...
    [P1(3) P2(3)], ...
    70, ...
    "filled", ...
    DisplayName="puntos");

% Rayos visuales.
plot3( ...
    ax, ...
    [0 P1(1)], ...
    [0 P1(2)], ...
    [0 P1(3)], ...
    "--", ...
    LineWidth=1);

plot3( ...
    ax, ...
    [0 P2(1)], ...
    [0 P2(2)], ...
    [0 P2(3)], ...
    "--", ...
    LineWidth=1);

% Eje instantaneo de rotacion.
longitudEje = 1.5;

inicioEje = puntoEje - longitudEje * direccionEje;
finEje = puntoEje + longitudEje * direccionEje;

plot3( ...
    ax, ...
    [inicioEje(1) finEje(1)], ...
    [inicioEje(2) finEje(2)], ...
    [inicioEje(3) finEje(3)], ...
    LineWidth=2.5, ...
    DisplayName="eje de rotacion");

% Vector de traslacion de la camara.
normaV = norm(velocidadTraslacion);

if normaV > 0

    vGrafica = velocidadTraslacion(:).' / normaV;

    quiver3( ...
        ax, ...
        0, ...
        0, ...
        0, ...
        vGrafica(1), ...
        vGrafica(2), ...
        vGrafica(3), ...
        0.7, ...
        LineWidth=2, ...
        MaxHeadSize=0.8, ...
        DisplayName="direccion de v");
end

xlabel(ax, "X (m)");
ylabel(ax, "Y (m)");
zlabel(ax, "Z (m)");

title(ax, titulo);

axis(ax, "equal");

xlim(ax, [-1.5 1.5]);
ylim(ax, [-1.5 1.5]);
zlim(ax, [0 3]);

view(ax, 35, 22);

legend(ax, ...
    Location="best");

end