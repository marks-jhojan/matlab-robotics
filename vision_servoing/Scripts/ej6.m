%% EJERCICIO 6 - IDENTIDAD DE LA PSEUDOINVERSA MEDIANTE SVD
% Demuestra la identidad utilizada en el analisis de perceptibilidad:
%
%       J^{+T} J^+ = (J J^T)^(-1)
%
% La igualdad requiere que J tenga rango fila completo.
%
% El desarrollo principal es matematico. MATLAB se utiliza para:
%   1. Construir Jacobianos visuales 2x6.
%   2. Obtener su pseudoinversa con pinv y mediante SVD.
%   3. Evaluar ambos lados de la identidad.
%   4. Verificar numericamente que la diferencia es cercana a cero.
%
% Resultados:
%   Informe/Ejercicio06_PseudoinversaSVD/
%       01_ej6_identidad_svd.png
%       resultados_ej6.csv
%       resultados_ej6.txt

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
fprintf(" EJERCICIO 6 - IDENTIDAD DE LA PSEUDOINVERSA\n");
fprintf("============================================================\n");

%% CARPETA DE RESULTADOS

if ~isfolder(cfg.reportDir)
    mkdir(cfg.reportDir);
end

folder = fullfile( ...
    cfg.reportDir, ...
    "Ejercicio06_PseudoinversaSVD");

% Si se ejecuta directamente, solo se elimina su propia carpeta.
if isfolder(folder)
    rmdir(folder, "s");
end

mkdir(folder);

%% CAMARA

cam = CentralCamera("default");

%% CASOS DE PRUEBA

% Cada fila contiene:
%   [u, v, Z]
%
% Todos corresponden a Jacobianos 2x6 de rango fila completo.

nombresCasos = [
    "punto_principal"
    "superior_izquierdo"
    "inferior_derecho"
    "punto_lateral"
    ];

casos = [
    512 512 1.0
    220 280 1.5
    800 720 2.5
    920 450 4.0
    ];

nCasos = size(casos, 1);

rangos = zeros(nCasos, 1);
condiciones = zeros(nCasos, 1);
singularMax = zeros(nCasos, 1);
singularMin = zeros(nCasos, 1);
errorAbsoluto = zeros(nCasos, 1);
errorRelativo = zeros(nCasos, 1);
errorPseudoinversaSVD = zeros(nCasos, 1);

jacobianos = cell(nCasos, 1);
ladosIzquierdos = cell(nCasos, 1);
ladosDerechos = cell(nCasos, 1);
pseudoinversasSVD = cell(nCasos, 1);
valoresSingulares = cell(nCasos, 1);

fprintf("Comprobando la identidad en %d casos.\n\n", nCasos);

%% COMPROBACION EN CADA CASO

for i = 1:nCasos

    u = casos(i, 1);
    v = casos(i, 2);
    Z = casos(i, 3);

    punto = [u v];

    % Jacobiano de imagen 2x6.
    J = cam.visjac_p( ...
        punto, ...
        Z);

    rangoJ = rank(J);

    if rangoJ ~= size(J, 1)
        error( ...
            "Ejercicio6:Rango", ...
            "El Jacobiano del caso %d no tiene rango fila completo.", ...
            i);
    end

    %% Lado izquierdo usando la pseudoinversa de MATLAB

    Jplus = pinv(J);

    ladoIzquierdo = ...
        Jplus.' * Jplus;

    %% Lado derecho

    JJt = J * J.';

    ladoDerecho = inv(JJt);

    %% Pseudoinversa construida explicitamente mediante SVD

    [U, S, V] = svd(J);

    r = rangoJ;

    Ur = U(:, 1:r);
    Sigma = S(1:r, 1:r);
    Vr = V(:, 1:r);

    sigma = diag(Sigma);

    SigmaInv = diag( ...
        1 ./ sigma);

    JplusSVD = ...
        Vr * SigmaInv * Ur.';

    %% Forma comun obtenida con la SVD

    formaSVD = ...
        Ur * diag(1 ./ sigma.^2) * Ur.';

    %% Errores numericos

    diferencia = ...
        ladoIzquierdo - ladoDerecho;

    errorAbs = norm( ...
        diferencia, ...
        "fro");

    errorRel = errorAbs / max( ...
        norm(ladoDerecho, "fro"), ...
        eps);

    errorPinvSVD = norm( ...
        Jplus - JplusSVD, ...
        "fro");

    errorFormaIzquierda = norm( ...
        ladoIzquierdo - formaSVD, ...
        "fro");

    errorFormaDerecha = norm( ...
        ladoDerecho - formaSVD, ...
        "fro");

    %% Guardar resultados

    rangos(i) = rangoJ;
    condiciones(i) = cond(JJt);
    singularMax(i) = max(sigma);
    singularMin(i) = min(sigma);
    errorAbsoluto(i) = errorAbs;
    errorRelativo(i) = errorRel;
    errorPseudoinversaSVD(i) = errorPinvSVD;

    jacobianos{i} = J;
    ladosIzquierdos{i} = ladoIzquierdo;
    ladosDerechos{i} = ladoDerecho;
    pseudoinversasSVD{i} = JplusSVD;
    valoresSingulares{i} = sigma;

    fprintf("Caso %d: %s\n", ...
        i, ...
        char(nombresCasos(i)));

    fprintf("  Punto: [%.2f %.2f] pixeles, Z = %.2f m\n", ...
        u, v, Z);

    fprintf("  Rango de J: %d\n", ...
        rangoJ);

    fprintf("  Valores singulares: [%.8g %.8g]\n", ...
        sigma(1), sigma(2));

    fprintf("  Error absoluto de la identidad: %.12e\n", ...
        errorAbs);

    fprintf("  Error relativo de la identidad: %.12e\n", ...
        errorRel);

    fprintf("  Error pinv frente a SVD: %.12e\n", ...
        errorPinvSVD);

    fprintf("  Error lado izquierdo frente a forma SVD: %.12e\n", ...
        errorFormaIzquierda);

    fprintf("  Error lado derecho frente a forma SVD: %.12e\n\n", ...
        errorFormaDerecha);
end

%% CASO SELECCIONADO PARA MOSTRAR LAS MATRICES

indiceSeleccionado = 3;

Jseleccionado = jacobianos{indiceSeleccionado};
LIseleccionado = ladosIzquierdos{indiceSeleccionado};
LDseleccionado = ladosDerechos{indiceSeleccionado};
sigmaSeleccionada = valoresSingulares{indiceSeleccionado};

fprintf("Caso seleccionado para la figura: %s\n", ...
    char(nombresCasos(indiceSeleccionado)));

fprintf("\nJ seleccionado:\n");
disp(Jseleccionado);

fprintf("J^{+T} J^+:\n");
disp(LIseleccionado);

fprintf("(J J^T)^(-1):\n");
disp(LDseleccionado);

fprintf("Diferencia:\n");
disp(LIseleccionado - LDseleccionado);

%% =========================================================
% FIGURA PARA EL INFORME
% ==========================================================

fig = figure( ...
    Name="ej6_identidad_svd", ...
    Visible=cfg.figureVisible, ...
    Position=[80 80 1500 850]);

tl = tiledlayout( ...
    fig, ...
    2, ...
    2, ...
    TileSpacing="compact", ...
    Padding="compact");

%% Valores singulares

ax1 = nexttile(tl);

bar( ...
    ax1, ...
    1:numel(sigmaSeleccionada), ...
    sigmaSeleccionada);

grid(ax1, "on");

xlabel(ax1, "Indice");
ylabel(ax1, "Valor singular");
title(ax1, "Valores singulares de J");

xticks(ax1, 1:numel(sigmaSeleccionada));

%% Lado izquierdo

ax2 = nexttile(tl);

imagesc( ...
    ax2, ...
    LIseleccionado);

axis(ax2, "image");
colorbar(ax2);

xlabel(ax2, "Columna");
ylabel(ax2, "Fila");
title(ax2, "J^{+T}J^+");

xticks(ax2, 1:2);
yticks(ax2, 1:2);

agregarValoresMatriz( ...
    ax2, ...
    LIseleccionado);

%% Lado derecho

ax3 = nexttile(tl);

imagesc( ...
    ax3, ...
    LDseleccionado);

axis(ax3, "image");
colorbar(ax3);

xlabel(ax3, "Columna");
ylabel(ax3, "Fila");
title(ax3, "(JJ^T)^{-1}");

xticks(ax3, 1:2);
yticks(ax3, 1:2);

agregarValoresMatriz( ...
    ax3, ...
    LDseleccionado);

%% Errores para los casos comprobados

ax4 = nexttile(tl);

semilogy( ...
    ax4, ...
    1:nCasos, ...
    max(errorAbsoluto, 1e-20), ...
    "o-", ...
    LineWidth=1.4, ...
    DisplayName="identidad");

hold(ax4, "on");

semilogy( ...
    ax4, ...
    1:nCasos, ...
    max(errorPseudoinversaSVD, 1e-20), ...
    "s--", ...
    LineWidth=1.4, ...
    DisplayName="pinv frente a SVD");

grid(ax4, "on");

xlabel(ax4, "Caso");
ylabel(ax4, "Norma del error");

title(ax4, "Comprobacion numerica");

xticks(ax4, 1:nCasos);
xticklabels(ax4, nombresCasos);
xtickangle(ax4, 25);

legend(ax4, Location="best");

title( ...
    tl, ...
    "Demostracion numerica de J^{+T}J^+=(JJ^T)^{-1}");

exportgraphics( ...
    fig, ...
    fullfile(folder, "01_ej6_identidad_svd.png"), ...
    Resolution=cfg.exportResolution);

close(fig);

%% =========================================================
% TABLA CSV
% ==========================================================

Caso = nombresCasos;

u_px = casos(:, 1);
v_px = casos(:, 2);
Z_m = casos(:, 3);

Rango = rangos;
Condicion_JJt = condiciones;
SigmaMax = singularMax;
SigmaMin = singularMin;
ErrorAbsoluto = errorAbsoluto;
ErrorRelativo = errorRelativo;
ErrorPinvSVD = errorPseudoinversaSVD;

resultados = table( ...
    Caso, ...
    u_px, ...
    v_px, ...
    Z_m, ...
    Rango, ...
    Condicion_JJt, ...
    SigmaMax, ...
    SigmaMin, ...
    ErrorAbsoluto, ...
    ErrorRelativo, ...
    ErrorPinvSVD);

writetable( ...
    resultados, ...
    fullfile(folder, "resultados_ej6.csv"));

%% =========================================================
% DEMOSTRACION MATEMATICA PARA EL INFORME
% ==========================================================

rutaTexto = fullfile( ...
    folder, ...
    "resultados_ej6.txt");

fid = fopen( ...
    rutaTexto, ...
    "w", ...
    "n", ...
    "UTF-8");

if fid == -1
    error( ...
        "Ejercicio6:Archivo", ...
        "No se pudo crear resultados_ej6.txt.");
end

cerrarTexto = onCleanup( ...
    @() fclose(fid)); %#ok<NASGU>

fprintf(fid, ...
    "EJERCICIO 6 - IDENTIDAD DE LA PSEUDOINVERSA MEDIANTE SVD\n\n");

fprintf(fid, ...
    "ENUNCIADO\n");

fprintf(fid, ...
    "Demostrar la identidad:\n\n");

fprintf(fid, ...
    "    J^{+T} J^+ = (J J^T)^(-1)\n\n");

fprintf(fid, ...
    "utilizando la descomposicion en valores singulares.\n\n");

fprintf(fid, ...
    "CONDICION NECESARIA\n");

fprintf(fid, ...
    "Sea J una matriz de dimension m x n, con m menor o igual que n,\n");

fprintf(fid, ...
    "y con rango fila completo, es decir, rango(J) = m.\n");

fprintf(fid, ...
    "Esta condicion garantiza que todos los valores singulares son\n");

fprintf(fid, ...
    "positivos y que la matriz J J^T es invertible.\n\n");

fprintf(fid, ...
    "DEMOSTRACION MEDIANTE SVD\n\n");

fprintf(fid, ...
    "Se utiliza la SVD compacta:\n\n");

fprintf(fid, ...
    "    J = U Sigma V_r^T\n\n");

fprintf(fid, ...
    "donde:\n");

fprintf(fid, ...
    "    U^T U = I_m\n");

fprintf(fid, ...
    "    V_r^T V_r = I_m\n");

fprintf(fid, ...
    "    Sigma = diag(sigma_1,...,sigma_m)\n");

fprintf(fid, ...
    "    sigma_i > 0\n\n");

fprintf(fid, ...
    "La pseudoinversa de Moore-Penrose es:\n\n");

fprintf(fid, ...
    "    J^+ = V_r Sigma^(-1) U^T\n\n");

fprintf(fid, ...
    "Su transpuesta es:\n\n");

fprintf(fid, ...
    "    J^{+T} = U Sigma^(-1) V_r^T\n\n");

fprintf(fid, ...
    "Multiplicando ambos terminos:\n\n");

fprintf(fid, ...
    "    J^{+T} J^+\n");

fprintf(fid, ...
    "      = U Sigma^(-1) V_r^T V_r Sigma^(-1) U^T\n");

fprintf(fid, ...
    "      = U Sigma^(-1) I_m Sigma^(-1) U^T\n");

fprintf(fid, ...
    "      = U Sigma^(-2) U^T\n\n");

fprintf(fid, ...
    "Por otra parte:\n\n");

fprintf(fid, ...
    "    J J^T\n");

fprintf(fid, ...
    "      = U Sigma V_r^T V_r Sigma U^T\n");

fprintf(fid, ...
    "      = U Sigma^2 U^T\n\n");

fprintf(fid, ...
    "Como U es ortogonal:\n\n");

fprintf(fid, ...
    "    (J J^T)^(-1)\n");

fprintf(fid, ...
    "      = (U Sigma^2 U^T)^(-1)\n");

fprintf(fid, ...
    "      = U Sigma^(-2) U^T\n\n");

fprintf(fid, ...
    "Por tanto:\n\n");

fprintf(fid, ...
    "    J^{+T} J^+ = (J J^T)^(-1)\n\n");

fprintf(fid, ...
    "La igualdad queda demostrada para matrices de rango fila completo.\n");

fprintf(fid, ...
    "Si J pierde rango, J J^T no es invertible y debe emplearse su\n");

fprintf(fid, ...
    "pseudoinversa en lugar de la inversa ordinaria.\n\n");

fprintf(fid, ...
    "COMPROBACION NUMERICA\n\n");

for i = 1:nCasos

    fprintf(fid, ...
        "Caso %d: %s\n", ...
        i, ...
        char(nombresCasos(i)));

    fprintf(fid, ...
        "p = [%.6f %.6f] pixeles, Z = %.6f m\n", ...
        casos(i, 1), ...
        casos(i, 2), ...
        casos(i, 3));

    fprintf(fid, ...
        "rango(J) = %d\n", ...
        rangos(i));

    fprintf(fid, ...
        "cond(JJ^T) = %.12e\n", ...
        condiciones(i));

    fprintf(fid, ...
        "sigma_max = %.12e\n", ...
        singularMax(i));

    fprintf(fid, ...
        "sigma_min = %.12e\n", ...
        singularMin(i));

    fprintf(fid, ...
        "error absoluto = %.12e\n", ...
        errorAbsoluto(i));

    fprintf(fid, ...
        "error relativo = %.12e\n", ...
        errorRelativo(i));

    fprintf(fid, ...
        "error pinv-SVD = %.12e\n\n", ...
        errorPseudoinversaSVD(i));
end

fprintf(fid, ...
    "CASO MOSTRADO EN LA FIGURA\n\n");

fprintf(fid, ...
    "Caso: %s\n\n", ...
    char(nombresCasos(indiceSeleccionado)));

fprintf(fid, ...
    "J =\n");

imprimirMatriz(fid, Jseleccionado);

fprintf(fid, ...
    "\nJ^{+T}J^+ =\n");

imprimirMatriz(fid, LIseleccionado);

fprintf(fid, ...
    "\n(JJ^T)^(-1) =\n");

imprimirMatriz(fid, LDseleccionado);

fprintf(fid, ...
    "\nDiferencia =\n");

imprimirMatriz( ...
    fid, ...
    LIseleccionado - LDseleccionado);

fprintf(fid, ...
    "\nCONCLUSION\n");

fprintf(fid, ...
    "Los dos lados de la identidad producen numericamente la misma\n");

fprintf(fid, ...
    "matriz. Las diferencias observadas son solamente errores de\n");

fprintf(fid, ...
    "redondeo de punto flotante. La SVD muestra que ambos lados se\n");

fprintf(fid, ...
    "reducen a la misma expresion U Sigma^(-2) U^T.\n");

fprintf("\nEjercicio 6 completado.\n");
fprintf("Resultados guardados en:\n");
fprintf("  %s\n", char(folder));

%% =========================================================
% FUNCIONES LOCALES
% ==========================================================

function agregarValoresMatriz(ax, M)
%AGREGARVALORESMATRIZ Escribe cada valor sobre una matriz mostrada.

for fila = 1:size(M, 1)

    for columna = 1:size(M, 2)

        texto = sprintf( ...
            '%.4e', ...
            M(fila, columna));

        text( ...
            ax, ...
            columna, ...
            fila, ...
            texto, ...
            HorizontalAlignment="center", ...
            FontSize=10);
    end
end

end

function imprimirMatriz(fid, M)
%IMPRIMIRMATRIZ Escribe una matriz en un archivo de texto.

for fila = 1:size(M, 1)

    for columna = 1:size(M, 2)

        fprintf(fid, ...
            "% .14e", ...
            M(fila, columna));

        if columna < size(M, 2)
            fprintf(fid, "  ");
        end
    end

    fprintf(fid, "\n");
end

end