function main()
%MAIN Ejecuta los siete ejercicios desarrollados del Capitulo 15.
%
% Estructura esperada:
%   Capitulo15/
%       main.m
%       Scripts/
%           ej1.m
%           ej2.m
%           ej3.m
%           ej4.m
%           ej5.m
%           ej6.m
%           ej7.m
%       Informe/
%
% Cada ejecucion de main elimina todos los resultados anteriores y
% regenera unicamente los archivos seleccionados por cada ejercicio.

clc;
close all force;

ROOT = fileparts(mfilename("fullpath"));

if isempty(ROOT)
    ROOT = pwd;
end

SCRIPTS = fullfile(ROOT, "Scripts");
INFORME = fullfile(ROOT, "Informe");

if ~isfolder(SCRIPTS)
    error( ...
        "Capitulo15:CarpetaScripts", ...
        "No se encontro la carpeta Scripts.");
end

%% LIMPIAR RESULTADOS ANTERIORES

if isfolder(INFORME)
    rmdir(INFORME, "s");
end

mkdir(INFORME);
addpath(SCRIPTS);

%% CONFIGURACION COMPARTIDA

cfg = struct;

cfg.root = ROOT;
cfg.scriptsDir = SCRIPTS;
cfg.reportDir = INFORME;

% Al ejecutar main las figuras se guardan sin mostrarse.
cfg.figureVisible = "off";

cfg.exportResolution = 220;
cfg.randomSeed = 15;
cfg.runAdvanced = true;
cfg.maxIterations = 320;
cfg.saveMat = false;

rng(cfg.randomSeed, "twister");

visibilidadAnterior = get( ...
    groot, ...
    "defaultFigureVisible");

restaurarVisibilidad = onCleanup( ...
    @() set( ...
    groot, ...
    "defaultFigureVisible", ...
    visibilidadAnterior)); %#ok<NASGU>

set( ...
    groot, ...
    "defaultFigureVisible", ...
    cfg.figureVisible);

%% EJERCICIOS DISPONIBLES

archivos = [
    "ej1.m"
    "ej2.m"
    "ej3.m"
    "ej4.m"
    "ej5.m"
    "ej6.m"
    "ej7.m"
    ];

nombres = [
    "Ejercicio 1 - PBVS"
    "Ejercicio 2 - Campos de flujo optico"
    "Ejercicio 3 - Espacio nulo"
    "Ejercicio 4 - IBVS"
    "Ejercicio 5 - Jacobiano pan-tilt"
    "Ejercicio 6 - Identidad de la pseudoinversa"
    "Ejercicio 7 - End-point open-loop"
    ];

n = numel(archivos);

estado = strings(n, 1);
detalle = strings(n, 1);
inicio = NaT(n, 1);
fin = NaT(n, 1);

fprintf("============================================================\n");
fprintf(" CAPITULO 15 - EJECUCION DE EJERCICIOS\n");
fprintf(" Carpeta de resultados: %s\n", char(INFORME));
fprintf("============================================================\n");

%% EJECUCION SECUENCIAL

for indiceEjercicio = 1:n

    archivoActual = fullfile( ...
        SCRIPTS, ...
        archivos(indiceEjercicio));

    fprintf("\n------------------------------------------------------------\n");
    fprintf(" Ejecutando: %s\n", char(nombres(indiceEjercicio)));
    fprintf("------------------------------------------------------------\n");

    inicio(indiceEjercicio) = datetime("now");

    try
        ejecutarScript(archivoActual, cfg);

        estado(indiceEjercicio) = "OK";
        detalle(indiceEjercicio) = ...
            "Ejecutado correctamente";

    catch ME
        estado(indiceEjercicio) = "ERROR";
        detalle(indiceEjercicio) = string(ME.message);

        nombreError = sprintf( ...
            'ERROR_ej%d.txt', ...
            indiceEjercicio);

        escribirTexto( ...
            fullfile(INFORME, nombreError), ...
            getReport( ...
            ME, ...
            "extended", ...
            "hyperlinks", ...
            "off"));

        warning( ...
            "Capitulo15:Ejercicio", ...
            "El ejercicio %d fallo: %s", ...
            indiceEjercicio, ...
            ME.message);
    end

    fin(indiceEjercicio) = datetime("now");
end

%% RESUMEN GENERAL

numeroEjercicio = (1:n)';

resumen = table( ...
    numeroEjercicio, ...
    nombres, ...
    estado, ...
    detalle, ...
    inicio, ...
    fin, ...
    'VariableNames', { ...
    'Ejercicio', ...
    'Nombre', ...
    'Estado', ...
    'Detalle', ...
    'Inicio', ...
    'Fin'});

writetable( ...
    resumen, ...
    fullfile(INFORME, "resumen_ejecucion.csv"));

rutaResumen = fullfile( ...
    INFORME, ...
    "resumen_ejecucion.txt");

fid = fopen( ...
    rutaResumen, ...
    "w", ...
    "n", ...
    "UTF-8");

if fid == -1
    error( ...
        "Capitulo15:Archivo", ...
        "No se pudo crear resumen_ejecucion.txt.");
end

cerrarResumen = onCleanup( ...
    @() fclose(fid)); %#ok<NASGU>

fprintf(fid, ...
    "CAPITULO 15 - RESUMEN DE EJECUCION\n\n");

for i = 1:n

    fprintf(fid, ...
        "Ejercicio %d: %s\n", ...
        i, ...
        char(nombres(i)));

    fprintf(fid, ...
        "Estado: %s\n", ...
        char(estado(i)));

    fprintf(fid, ...
        "Detalle: %s\n\n", ...
        char(detalle(i)));
end

fprintf("\n============================================================\n");
fprintf(" EJECUCION FINALIZADA\n");

for i = 1:n

    fprintf( ...
        " Ejercicio %d: %s\n", ...
        i, ...
        char(estado(i)));
end

fprintf(" Revise la carpeta: %s\n", char(INFORME));
fprintf("============================================================\n");

end

%% FUNCIONES LOCALES

function ejecutarScript(rutaScript, cfg)
%EJECUTARSCRIPT Ejecuta un script dejando cfg disponible.

if ~isfile(rutaScript)
    error( ...
        "Capitulo15:ScriptNoEncontrado", ...
        "No se encontro: %s", ...
        rutaScript);
end

run(rutaScript);

end

function escribirTexto(rutaArchivo, contenido)
%ESCRIBIRTEXTO Guarda texto utilizando codificacion UTF-8.

fid = fopen( ...
    rutaArchivo, ...
    "w", ...
    "n", ...
    "UTF-8");

if fid == -1
    error( ...
        "Capitulo15:Archivo", ...
        "No se pudo crear: %s", ...
        rutaArchivo);
end

cerrarArchivo = onCleanup( ...
    @() fclose(fid)); %#ok<NASGU>

fprintf(fid, "%s", char(contenido));

end
