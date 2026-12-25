function guardar_figura_ej7(figura, ruta)
%GUARDAR_FIGURA_EJ7 Guarda una figura en PNG con buena resolucion.

carpeta = fileparts(ruta);
if ~exist(carpeta, 'dir')
    mkdir(carpeta);
end

try
    exportgraphics(figura, ruta, 'Resolution', 220);
catch
    set(figura, 'PaperPositionMode', 'auto');
    print(figura, ruta, '-dpng', '-r220');
end
end
