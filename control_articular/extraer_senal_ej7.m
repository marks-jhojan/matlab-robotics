function [t, y] = extraer_senal_ej7(simOut, nombre)
%EXTRAER_SENAL_EJ7 Extrae una salida de Simulink en formatos habituales.

valor = [];

try
    valor = simOut.get(nombre);
catch
end

if isempty(valor)
    try
        valor = simOut.(nombre);
    catch
    end
end

if isempty(valor)
    existe = evalin('base', sprintf('exist(''%s'', ''var'')', nombre));
    if existe
        valor = evalin('base', nombre);
    end
end

if isempty(valor)
    error('No se encontro la salida "%s". Revise el bloque To Workspace.', nombre);
end

if isa(valor, 'timeseries')
    t = valor.Time;
    y = valor.Data;
    return;
end

if isa(valor, 'Simulink.Timeseries')
    t = valor.Time;
    y = valor.Data;
    return;
end

if isstruct(valor)
    if isfield(valor, 'time') && isfield(valor, 'signals')
        t = valor.time;
        y = valor.signals.values;
        return;
    end

    if isfield(valor, 'Time') && isfield(valor, 'Data')
        t = valor.Time;
        y = valor.Data;
        return;
    end
end

if isnumeric(valor) && size(valor, 2) >= 2
    t = valor(:, 1);
    y = valor(:, 2);
    return;
end

error('El formato de la salida "%s" no pudo interpretarse.', nombre);
end
