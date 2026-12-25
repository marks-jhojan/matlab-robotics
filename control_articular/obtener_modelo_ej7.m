function [mdl, rutaModelo, carpetaProyecto] = obtener_modelo_ej7()
%OBTENER_MODELO_EJ7 Localiza el modelo Simulink del Ejercicio 7.1.
%
% El modelo .slx debe encontrarse en la misma carpeta que estos scripts.
% Se prioriza el nombre usado durante el desarrollo del proyecto.

carpetaProyecto = fileparts(mfilename('fullpath'));

preferidos = {
    'control_monoarticular_ej71_libro.slx'
    'control_monoarticular_ej71.slx'
    'control_monoarticular.slx'
};

rutaModelo = '';

for k = 1:numel(preferidos)
    candidato = fullfile(carpetaProyecto, preferidos{k});
    if exist(candidato, 'file') == 2
        rutaModelo = candidato;
        break;
    end
end

if isempty(rutaModelo)
    modelos = dir(fullfile(carpetaProyecto, '*.slx'));

    if isempty(modelos)
        error(['No se encontro ningun archivo .slx en:\n%s\n\n', ...
               'Copie el modelo control_monoarticular_ej71_libro.slx ', ...
               'en la misma carpeta que los scripts.'], carpetaProyecto);
    end

    nombres = string({modelos.name});
    indice = find(contains(lower(nombres), "monoarticular"), 1, 'first');

    if isempty(indice)
        indice = 1;
    end

    rutaModelo = fullfile(carpetaProyecto, modelos(indice).name);
end

[~, mdl] = fileparts(rutaModelo);
end
