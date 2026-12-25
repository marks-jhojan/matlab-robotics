function configurar_trayectoria_ej7(mdl, modo)
%CONFIGURAR_TRAYECTORIA_EJ7 Cambia la salida del subsistema de trayectoria.
%
% modo = 'aceleracion'
%   Ad es un escalon; Vd y qd se obtienen mediante integradores.
%
% modo = 'posicion'
%   qd es un escalon; Vd = 0 y Ad = 0.
%
% modo = 'rampa'
%   qd es una rampa; Vd es constante y Ad = 0.
%
% La funcion conserva el subsistema y sus puertos externos. Solo cambia
% las conexiones internas hacia Ad_out, Vd_out y qd_out.

sub = [mdl '/Trayectoria_Parabolica'];

if ~bdIsLoaded(mdl)
    error('El modelo %s debe estar cargado antes de configurar la trayectoria.', mdl);
end

if getSimulinkBlockHandle(sub) == -1
    error('No existe el subsistema esperado: %s', sub);
end

adOut = [sub '/Ad_out'];
vdOut = [sub '/Vd_out'];
qdOut = [sub '/qd_out'];

verificar_bloque(adOut);
verificar_bloque(vdOut);
verificar_bloque(qdOut);

desconectar_entrada(adOut);
desconectar_entrada(vdOut);
desconectar_entrada(qdOut);

switch lower(strtrim(modo))
    case 'aceleracion'
        verificar_bloque([sub '/Ad']);
        verificar_bloque([sub '/Int_Ad_Vd']);
        verificar_bloque([sub '/Int_Vd_qd']);

        set_param([sub '/Ad'], ...
            'Time', 'tStep', ...
            'Before', '0', ...
            'After', 'Aacc');

        conectar_si_falta(sub, 'Ad/1', 'Int_Ad_Vd/1');
        conectar_si_falta(sub, 'Int_Ad_Vd/1', 'Int_Vd_qd/1');

        conectar_si_falta(sub, 'Ad/1', 'Ad_out/1');
        conectar_si_falta(sub, 'Int_Ad_Vd/1', 'Vd_out/1');
        conectar_si_falta(sub, 'Int_Vd_qd/1', 'qd_out/1');

        set_param(sub, 'AttributesFormatString', 'Escalon en Ad');

    case 'posicion'
        crear_si_no_existe('simulink/Sources/Constant', [sub '/Ad_cero'], ...
            'Value', '0', 'Position', [30 110 65 135]);

        crear_si_no_existe('simulink/Sources/Constant', [sub '/Vd_cero'], ...
            'Value', '0', 'Position', [90 110 125 135]);

        crear_si_no_existe('simulink/Sources/Step', [sub '/qd_escalon'], ...
            'Time', 'qStepTime', ...
            'Before', '0', ...
            'After', 'qRef', ...
            'Position', [155 100 205 140]);

        set_param([sub '/qd_escalon'], ...
            'Time', 'qStepTime', ...
            'Before', '0', ...
            'After', 'qRef');

        conectar_si_falta(sub, 'Ad_cero/1', 'Ad_out/1');
        conectar_si_falta(sub, 'Vd_cero/1', 'Vd_out/1');
        conectar_si_falta(sub, 'qd_escalon/1', 'qd_out/1');

        set_param(sub, 'AttributesFormatString', 'Escalon en qd');

    case 'rampa'
        crear_si_no_existe('simulink/Sources/Constant', [sub '/Ad_cero'], ...
            'Value', '0', 'Position', [30 110 65 135]);

        crear_si_no_existe('simulink/Sources/Constant', [sub '/Vd_rampa'], ...
            'Value', 'vRamp', 'Position', [90 110 125 135]);

        crear_si_no_existe('simulink/Sources/Ramp', [sub '/qd_rampa'], ...
            'Slope', 'vRamp', ...
            'StartTime', 'qStepTime', ...
            'InitialOutput', '0', ...
            'Position', [155 100 205 140]);

        set_param([sub '/qd_rampa'], ...
            'Slope', 'vRamp', ...
            'StartTime', 'qStepTime', ...
            'InitialOutput', '0');

        conectar_si_falta(sub, 'Ad_cero/1', 'Ad_out/1');
        conectar_si_falta(sub, 'Vd_rampa/1', 'Vd_out/1');
        conectar_si_falta(sub, 'qd_rampa/1', 'qd_out/1');

        set_param(sub, 'AttributesFormatString', 'Rampa en qd');

    otherwise
        error('Modo de trayectoria no reconocido: %s', modo);
end
end

function verificar_bloque(ruta)
if getSimulinkBlockHandle(ruta) == -1
    error('No se encontro el bloque esperado: %s', ruta);
end
end

function desconectar_entrada(rutaBloque)
lineas = get_param(rutaBloque, 'LineHandles');
if isfield(lineas, 'Inport')
    handles = lineas.Inport;
    handles = handles(handles ~= -1);
    for k = 1:numel(handles)
        try
            delete_line(handles(k));
        catch
        end
    end
end
end

function conectar_si_falta(sistema, origen, destino)
partes = strsplit(destino, '/');
puerto = str2double(partes{end});
nombreBloque = strjoin(partes(1:end-1), '/');
rutaDestino = [sistema '/' nombreBloque];
lineas = get_param(rutaDestino, 'LineHandles');

if isnan(puerto) || puerto < 1
    puerto = 1;
end

ocupado = false;
if isfield(lineas, 'Inport') && numel(lineas.Inport) >= puerto
    ocupado = lineas.Inport(puerto) ~= -1;
end

if ~ocupado
    add_line(sistema, origen, destino, 'autorouting', 'on');
end
end

function crear_si_no_existe(tipo, ruta, varargin)
if getSimulinkBlockHandle(ruta) == -1
    add_block(tipo, ruta, varargin{:});
end
end
