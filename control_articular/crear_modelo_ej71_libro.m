function crear_modelo_ej71_libro()
%CREAR_MODELO_EJ71_LIBRO
% Construye una version compacta y visualmente cercana a la Figura 7.28.
%
% Nivel principal:
%   Trayectoria -> F1
%   qd -> error -> PID
%   Tp -> F2
%   F1 + PID + F2 -> Motor K' -> resta Tp
%   -> Articulacion 1/(J's+B') -> Integrador -> q
%
% Los parametros reales contaminados J', B' y K' quedan ocultos dentro
% de los subsistemas Motor y Articulacion.

mdl = 'control_monoarticular_ej71_libro';

load_system('simulink');

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end

new_system(mdl);
open_system(mdl);

set_param(mdl, ...
    'StopTime', '10', ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode45', ...
    'MaxStep', '0.01');

%% TITULO
an = Simulink.Annotation(mdl, ...
    'EJERCICIO 7.1 - CONTROL MONOARTICULAR: F1 + PID + F2');
an.Position = [420 5 880 25];

%% GENERADORES DE TRAYECTORIA
add_block('simulink/Ports & Subsystems/Subsystem', ...
    [mdl '/Trayectoria_Parabolica'], ...
    'Position', [35 70 180 145]);
crear_trayectoria_parabolica([mdl '/Trayectoria_Parabolica']);

add_block('simulink/Ports & Subsystems/Subsystem', ...
    [mdl '/Trayectoria_Senoidal'], ...
    'Position', [35 185 180 260]);
crear_trayectoria_senoidal([mdl '/Trayectoria_Senoidal']);

set_param([mdl '/Trayectoria_Parabolica'], ...
    'AttributesFormatString', 'Escalon en Ad');
set_param([mdl '/Trayectoria_Senoidal'], ...
    'AttributesFormatString', 'Alternativa no conectada');

%% F1
add_block('simulink/Sources/Constant', [mdl '/F1_SI_NO'], ...
    'Value', 'actF1', ...
    'Position', [235 35 270 65]);

add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/F1'], ...
    'Position', [245 80 390 160]);
crear_F1([mdl '/F1']);

set_param([mdl '/F1'], ...
    'AttributesFormatString', '(J*Ad + B*Vd)/K');

%% ERROR Y PID
add_block('simulink/Math Operations/Sum', [mdl '/Error'], ...
    'Inputs', '+-', 'IconShape', 'round', ...
    'Position', [245 285 275 315]);

add_block('simulink/Sources/Constant', [mdl '/PID_SI_NO'], ...
    'Value', 'actPID', ...
    'Position', [320 235 355 265]);

add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/PID'], ...
    'Position', [330 280 460 345]);
crear_PID([mdl '/PID']);

set_param([mdl '/PID'], ...
    'AttributesFormatString', 'Kp + Ki/s + Kd*s');

%% F2
add_block('simulink/Sources/Constant', [mdl '/F2_SI_NO'], ...
    'Value', 'actF2', ...
    'Position', [485 35 520 65]);

add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/F2'], ...
    'Position', [495 80 620 145]);
crear_F2([mdl '/F2']);

set_param([mdl '/F2'], ...
    'AttributesFormatString', 'Tp/K');

add_block('simulink/Sources/Constant', [mdl '/Tp'], ...
    'Value', 'Tp', ...
    'Position', [505 185 545 215]);

%% SUMA DE CONTROL
add_block('simulink/Math Operations/Sum', [mdl '/Suma_control'], ...
    'Inputs', '+++', 'IconShape', 'round', ...
    'Position', [665 165 695 230]);

%% MOTOR
add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Motor'], ...
    'Position', [745 170 825 225]);
crear_motor([mdl '/Motor']);

set_param([mdl '/Motor'], ...
    'AttributesFormatString', 'K real con ruido');

%% RESTA DE PERTURBACION
add_block('simulink/Math Operations/Sum', [mdl '/Suma_par'], ...
    'Inputs', '+-', 'IconShape', 'round', ...
    'Position', [865 170 895 225]);

%% ARTICULACION COMPACTA
add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Articulacion'], ...
    'Position', [940 165 1055 230]);
crear_articulacion([mdl '/Articulacion']);

set_param([mdl '/Articulacion'], ...
    'AttributesFormatString', '1/(J real*s + B real)');

%% INTEGRADOR EXTERNO PARA OBTENER q
add_block('simulink/Continuous/Integrator', [mdl '/Integrador_q'], ...
    'InitialCondition', '0', ...
    'Position', [1100 175 1130 215]);

%% VISUALIZACION
add_block('simulink/Signal Routing/Mux', [mdl '/Mux_qd_q'], ...
    'Inputs', '2', ...
    'Position', [1185 90 1190 145]);

add_block('simulink/Sinks/Scope', [mdl '/Scope_qd_q'], ...
    'Position', [1240 95 1290 145]);

add_block('simulink/Sinks/To Workspace', [mdl '/Guardar_qd'], ...
    'VariableName', 'qd_out', ...
    'SaveFormat', 'Structure With Time', ...
    'Position', [1165 255 1245 285]);

add_block('simulink/Sinks/To Workspace', [mdl '/Guardar_q'], ...
    'VariableName', 'q_out', ...
    'SaveFormat', 'Structure With Time', ...
    'Position', [1165 305 1245 335]);

add_block('simulink/Sources/Clock', [mdl '/Clock'], ...
    'Position', [1165 365 1195 395]);

add_block('simulink/Sinks/To Workspace', [mdl '/Guardar_t'], ...
    'VariableName', 't_out', ...
    'SaveFormat', 'Array', ...
    'Position', [1220 360 1290 400]);

%% CONEXIONES: TRAYECTORIA PARABOLICA -> F1
linea(mdl, 'Trayectoria_Parabolica/1', 'F1/2', 'Ad');
linea(mdl, 'Trayectoria_Parabolica/2', 'F1/3', 'Vd');
linea(mdl, 'Trayectoria_Parabolica/3', 'F1/4', 'qd');
linea(mdl, 'F1_SI_NO/1', 'F1/1', 'activar F1');

%% CONEXIONES: ERROR Y PID
linea(mdl, 'Trayectoria_Parabolica/3', 'Error/1', 'qd');
linea(mdl, 'Error/1', 'PID/2', 'e');
linea(mdl, 'PID_SI_NO/1', 'PID/1', 'activar PID');

%% CONEXIONES: F2
linea(mdl, 'Tp/1', 'F2/2', 'Tp');
linea(mdl, 'F2_SI_NO/1', 'F2/1', 'activar F2');

%% SUMA DE LAS TRES ACCIONES
linea(mdl, 'F1/1', 'Suma_control/1', 'uF1');
linea(mdl, 'PID/1', 'Suma_control/2', 'uPID');
linea(mdl, 'F2/1', 'Suma_control/3', 'uF2');

%% MOTOR, PERTURBACION Y ARTICULACION
linea(mdl, 'Suma_control/1', 'Motor/1', 'u');
linea(mdl, 'Motor/1', 'Suma_par/1', 'tau');
linea(mdl, 'Tp/1', 'Suma_par/2', 'Tp');
linea(mdl, 'Suma_par/1', 'Articulacion/1', 'tau_a');
linea(mdl, 'Articulacion/1', 'Integrador_q/1', 'qdot');

%% REALIMENTACION
linea(mdl, 'Integrador_q/1', 'Error/2', 'q');

%% SCOPE Y WORKSPACE
linea(mdl, 'Trayectoria_Parabolica/3', 'Mux_qd_q/1', 'qd');
linea(mdl, 'Integrador_q/1', 'Mux_qd_q/2', 'q');
linea(mdl, 'Mux_qd_q/1', 'Scope_qd_q/1', '');

linea(mdl, 'Trayectoria_Parabolica/3', 'Guardar_qd/1', '');
linea(mdl, 'Integrador_q/1', 'Guardar_q/1', '');
linea(mdl, 'Clock/1', 'Guardar_t/1', '');

%% COLORES SUAVES PARA DIFERENCIAR LOS BLOQUES PRINCIPALES
set_param([mdl '/F1'], 'BackgroundColor', 'lightBlue');
set_param([mdl '/PID'], 'BackgroundColor', 'lightGreen');
set_param([mdl '/F2'], 'BackgroundColor', 'yellow');
set_param([mdl '/Motor'], 'BackgroundColor', 'white');
set_param([mdl '/Articulacion'], 'BackgroundColor', 'white');

%% GUARDAR SIN REORGANIZACION AUTOMATICA
save_system(mdl, [mdl '.slx']);
open_system(mdl);

fprintf('\nModelo compacto creado: %s.slx\n', mdl);
fprintf('No use arrangeSystem: la distribucion fue fijada para parecerse al libro.\n');
fprintf('Configuracion inicial: solo F1 activado, sin perturbacion.\n');

end

%% =====================================================================
function crear_trayectoria_parabolica(path)
Simulink.SubSystem.deleteContents(path);

add_block('simulink/Sources/Step', [path '/Ad'], ...
    'Time', 'tStep', 'Before', '0', 'After', 'Aacc', ...
    'Position', [30 25 65 55]);

add_block('simulink/Continuous/Integrator', [path '/Int_Ad_Vd'], ...
    'InitialCondition', '0', ...
    'Position', [105 25 135 55]);

add_block('simulink/Continuous/Integrator', [path '/Int_Vd_qd'], ...
    'InitialCondition', '0', ...
    'Position', [175 25 205 55]);

add_block('simulink/Ports & Subsystems/Out1', [path '/Ad_out'], ...
    'Port', '1', 'Position', [260 20 290 40]);
add_block('simulink/Ports & Subsystems/Out1', [path '/Vd_out'], ...
    'Port', '2', 'Position', [260 55 290 75]);
add_block('simulink/Ports & Subsystems/Out1', [path '/qd_out'], ...
    'Port', '3', 'Position', [260 90 290 110]);

add_line(path, 'Ad/1', 'Int_Ad_Vd/1');
add_line(path, 'Int_Ad_Vd/1', 'Int_Vd_qd/1');
add_line(path, 'Ad/1', 'Ad_out/1');
add_line(path, 'Int_Ad_Vd/1', 'Vd_out/1');
add_line(path, 'Int_Vd_qd/1', 'qd_out/1');
end

%% =====================================================================
function crear_trayectoria_senoidal(path)
Simulink.SubSystem.deleteContents(path);

add_block('simulink/Sources/Sine Wave', [path '/qd'], ...
    'Amplitude', 'A_sin', 'Frequency', 'w_sin', 'Phase', '0', ...
    'Position', [35 20 90 50]);

add_block('simulink/Sources/Sine Wave', [path '/Vd'], ...
    'Amplitude', 'A_sin*w_sin', 'Frequency', 'w_sin', 'Phase', 'pi/2', ...
    'Position', [35 65 90 95]);

add_block('simulink/Sources/Sine Wave', [path '/Ad'], ...
    'Amplitude', 'A_sin*w_sin^2', 'Frequency', 'w_sin', 'Phase', 'pi', ...
    'Position', [35 110 90 140]);

add_block('simulink/Ports & Subsystems/Out1', [path '/Ad_out'], ...
    'Port', '1', 'Position', [155 110 185 130]);
add_block('simulink/Ports & Subsystems/Out1', [path '/Vd_out'], ...
    'Port', '2', 'Position', [155 65 185 85]);
add_block('simulink/Ports & Subsystems/Out1', [path '/qd_out'], ...
    'Port', '3', 'Position', [155 20 185 40]);

add_line(path, 'Ad/1', 'Ad_out/1');
add_line(path, 'Vd/1', 'Vd_out/1');
add_line(path, 'qd/1', 'qd_out/1');
end

%% =====================================================================
function crear_F1(path)
Simulink.SubSystem.deleteContents(path);

add_block('simulink/Ports & Subsystems/In1', [path '/activar'], ...
    'Port', '1', 'Position', [25 25 55 45]);
add_block('simulink/Ports & Subsystems/In1', [path '/Ad'], ...
    'Port', '2', 'Position', [25 70 55 90]);
add_block('simulink/Ports & Subsystems/In1', [path '/Vd'], ...
    'Port', '3', 'Position', [25 115 55 135]);
add_block('simulink/Ports & Subsystems/In1', [path '/qd'], ...
    'Port', '4', 'Position', [25 160 55 180]);

add_block('simulink/Sinks/Terminator', [path '/qd_no_usado'], ...
    'Position', [90 160 110 180]);
add_line(path, 'qd/1', 'qd_no_usado/1');

add_block('simulink/Math Operations/Gain', [path '/J_Ad'], ...
    'Gain', 'J', 'Position', [95 60 145 100]);
add_block('simulink/Math Operations/Gain', [path '/B_Vd'], ...
    'Gain', 'B', 'Position', [95 105 145 145]);

add_block('simulink/Math Operations/Sum', [path '/Suma'], ...
    'Inputs', '++', ...
    'Position', [180 80 205 130]);

add_block('simulink/Math Operations/Gain', [path '/uno_K'], ...
    'Gain', '1/K', ...
    'Position', [240 85 295 125]);

add_block('simulink/Sources/Constant', [path '/Cero'], ...
    'Value', '0', ...
    'Position', [245 145 280 170]);

add_block('simulink/Signal Routing/Switch', [path '/Switch'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', ...
    'Position', [335 80 380 140]);

add_block('simulink/Ports & Subsystems/Out1', [path '/uF1'], ...
    'Port', '1', 'Position', [425 100 455 120]);

add_line(path, 'Ad/1', 'J_Ad/1');
add_line(path, 'Vd/1', 'B_Vd/1');
add_line(path, 'J_Ad/1', 'Suma/1');
add_line(path, 'B_Vd/1', 'Suma/2');
add_line(path, 'Suma/1', 'uno_K/1');
add_line(path, 'uno_K/1', 'Switch/1');
add_line(path, 'activar/1', 'Switch/2');
add_line(path, 'Cero/1', 'Switch/3');
add_line(path, 'Switch/1', 'uF1/1');
end

%% =====================================================================
function crear_PID(path)
Simulink.SubSystem.deleteContents(path);

add_block('simulink/Ports & Subsystems/In1', [path '/activar'], ...
    'Port', '1', 'Position', [25 35 55 55]);
add_block('simulink/Ports & Subsystems/In1', [path '/e'], ...
    'Port', '2', 'Position', [25 100 55 120]);

add_block('simulink/Math Operations/Gain', [path '/P'], ...
    'Gain', 'Kp', 'Position', [95 45 145 75]);

add_block('simulink/Continuous/Integrator', [path '/Integral'], ...
    'InitialCondition', '0', 'Position', [90 95 120 125]);
add_block('simulink/Math Operations/Gain', [path '/I'], ...
    'Gain', 'Ki', 'Position', [145 90 195 130]);

add_block('simulink/Continuous/Derivative', [path '/Derivada'], ...
    'Position', [90 145 125 175]);
add_block('simulink/Math Operations/Gain', [path '/D'], ...
    'Gain', 'Kd', 'Position', [150 140 200 180]);

add_block('simulink/Math Operations/Sum', [path '/Suma_PID'], ...
    'Inputs', '+++', 'Position', [235 65 260 165]);

add_block('simulink/Sources/Constant', [path '/Cero'], ...
    'Value', '0', 'Position', [240 185 275 210]);

add_block('simulink/Signal Routing/Switch', [path '/Switch'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', ...
    'Position', [315 85 360 150]);

add_block('simulink/Ports & Subsystems/Out1', [path '/uPID'], ...
    'Port', '1', 'Position', [405 105 435 125]);

add_line(path, 'e/1', 'P/1');
add_line(path, 'e/1', 'Integral/1');
add_line(path, 'e/1', 'Derivada/1');
add_line(path, 'Integral/1', 'I/1');
add_line(path, 'Derivada/1', 'D/1');
add_line(path, 'P/1', 'Suma_PID/1');
add_line(path, 'I/1', 'Suma_PID/2');
add_line(path, 'D/1', 'Suma_PID/3');
add_line(path, 'Suma_PID/1', 'Switch/1');
add_line(path, 'activar/1', 'Switch/2');
add_line(path, 'Cero/1', 'Switch/3');
add_line(path, 'Switch/1', 'uPID/1');
end

%% =====================================================================
function crear_F2(path)
Simulink.SubSystem.deleteContents(path);

add_block('simulink/Ports & Subsystems/In1', [path '/activar'], ...
    'Port', '1', 'Position', [25 35 55 55]);
add_block('simulink/Ports & Subsystems/In1', [path '/Tp'], ...
    'Port', '2', 'Position', [25 90 55 110]);

add_block('simulink/Math Operations/Gain', [path '/uno_K'], ...
    'Gain', '1/K', 'Position', [100 80 155 120]);

add_block('simulink/Sources/Constant', [path '/Cero'], ...
    'Value', '0', 'Position', [105 135 140 160]);

add_block('simulink/Signal Routing/Switch', [path '/Switch'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', ...
    'Position', [205 75 250 140]);

add_block('simulink/Ports & Subsystems/Out1', [path '/uF2'], ...
    'Port', '1', 'Position', [295 95 325 115]);

add_line(path, 'Tp/1', 'uno_K/1');
add_line(path, 'uno_K/1', 'Switch/1');
add_line(path, 'activar/1', 'Switch/2');
add_line(path, 'Cero/1', 'Switch/3');
add_line(path, 'Switch/1', 'uF2/1');
end

%% =====================================================================
function crear_motor(path)
% tau = K_real*u
Simulink.SubSystem.deleteContents(path);

add_block('simulink/Ports & Subsystems/In1', [path '/u'], ...
    'Port', '1', 'Position', [25 65 55 85]);

crear_parametro_real_interno(path, 'K_real', 'K', 37, [70 110]);

add_block('simulink/Math Operations/Product', [path '/Producto'], ...
    'Inputs', '**', 'Position', [220 60 255 95]);

add_block('simulink/Ports & Subsystems/Out1', [path '/tau'], ...
    'Port', '1', 'Position', [305 68 335 88]);

add_line(path, 'u/1', 'Producto/1');
add_line(path, 'K_real/1', 'Producto/2');
add_line(path, 'Producto/1', 'tau/1');
end

%% =====================================================================
function crear_articulacion(path)
% Implementa qdot/tau = 1/(J_real*s + B_real)
Simulink.SubSystem.deleteContents(path);

add_block('simulink/Ports & Subsystems/In1', [path '/tau_a'], ...
    'Port', '1', 'Position', [25 75 55 95]);

crear_parametro_real_interno(path, 'J_real', 'J', 11, [70 155]);
crear_parametro_real_interno(path, 'B_real', 'B', 23, [70 235]);

add_block('simulink/Math Operations/Product', [path '/B_qdot'], ...
    'Inputs', '**', 'Position', [210 190 245 225]);

add_block('simulink/Math Operations/Sum', [path '/tau_menos_Bqdot'], ...
    'Inputs', '+-', 'IconShape', 'round', ...
    'Position', [215 70 245 120]);

add_block('simulink/Math Operations/Product', [path '/Dividir_J'], ...
    'Inputs', '*/', 'Position', [300 75 340 115]);

add_block('simulink/Continuous/Integrator', [path '/Integrar_qdd'], ...
    'InitialCondition', '0', 'Position', [390 75 420 115]);

add_block('simulink/Ports & Subsystems/Out1', [path '/qdot'], ...
    'Port', '1', 'Position', [475 85 505 105]);

add_line(path, 'tau_a/1', 'tau_menos_Bqdot/1');
add_line(path, 'B_qdot/1', 'tau_menos_Bqdot/2');
add_line(path, 'tau_menos_Bqdot/1', 'Dividir_J/1');
add_line(path, 'J_real/1', 'Dividir_J/2');
add_line(path, 'Dividir_J/1', 'Integrar_qdd/1');
add_line(path, 'Integrar_qdd/1', 'qdot/1');
add_line(path, 'Integrar_qdd/1', 'B_qdot/1');
add_line(path, 'B_real/1', 'B_qdot/2');
end

%% =====================================================================
function crear_parametro_real_interno(parent, nombre, nominal, semilla, pos)
% parametro_real = nominal*(1+nR*ruido), ruido uniforme en [-1,1]

x = pos(1);
y = pos(2);
path = [parent '/' nombre];

add_block('simulink/Ports & Subsystems/Subsystem', path, ...
    'Position', [x y x+115 y+50]);

Simulink.SubSystem.deleteContents(path);

add_block('simulink/Sources/Uniform Random Number', [path '/Ruido'], ...
    'Minimum', '-1', 'Maximum', '1', ...
    'Seed', num2str(semilla), 'SampleTime', 'TsRuido', ...
    'Position', [20 55 85 85]);

add_block('simulink/Math Operations/Gain', [path '/nR'], ...
    'Gain', 'nR', 'Position', [110 55 155 85]);

add_block('simulink/Sources/Constant', [path '/Uno'], ...
    'Value', '1', 'Position', [110 15 145 40]);

add_block('simulink/Math Operations/Sum', [path '/Suma'], ...
    'Inputs', '++', 'Position', [190 30 215 80]);

add_block('simulink/Math Operations/Gain', [path '/Nominal'], ...
    'Gain', nominal, 'Position', [250 35 305 75]);

add_block('simulink/Ports & Subsystems/Out1', [path '/real'], ...
    'Port', '1', 'Position', [350 45 380 65]);

add_line(path, 'Ruido/1', 'nR/1');
add_line(path, 'nR/1', 'Suma/2');
add_line(path, 'Uno/1', 'Suma/1');
add_line(path, 'Suma/1', 'Nominal/1');
add_line(path, 'Nominal/1', 'real/1');
end

%% =====================================================================
function h = linea(mdl, origen, destino, nombre)
h = add_line(mdl, origen, destino, 'autorouting', 'on');
if nargin >= 4 && ~isempty(nombre)
    try
        set_param(h, 'Name', nombre);
    catch
    end
end
end
