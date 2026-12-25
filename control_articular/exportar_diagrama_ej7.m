function exportar_diagrama_ej7(sistema, rutaImagen)
%EXPORTAR_DIAGRAMA_EJ7 Exporta un modelo o subsistema de Simulink a PNG.

carpeta = fileparts(rutaImagen);
if ~exist(carpeta, 'dir')
    mkdir(carpeta);
end

try
    open_system(sistema);
    set_param(sistema, 'ZoomFactor', 'FitSystem');
catch
end

try
    print(['-s' sistema], '-dpng', '-r200', rutaImagen);
catch ME
    warning('No fue posible exportar %s: %s', sistema, ME.message);
end
end
