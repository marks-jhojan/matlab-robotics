function escribir_texto_ej7(ruta, contenido)
%ESCRIBIR_TEXTO_EJ7 Guarda texto UTF-8.

carpeta = fileparts(ruta);
if ~exist(carpeta, 'dir')
    mkdir(carpeta);
end

fid = fopen(ruta, 'w', 'n', 'UTF-8');
if fid == -1
    error('No se pudo crear el archivo: %s', ruta);
end

limpieza = onCleanup(@() fclose(fid));
fprintf(fid, '%s', contenido);
end
