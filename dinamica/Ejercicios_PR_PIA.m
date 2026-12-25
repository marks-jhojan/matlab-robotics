%% MODELADO DINÁMICO DE ROBOTS: ALGORITMO RECURSIVO DE NEWTON-EULER
% Autor: Jhojan Vicente Jiménez Armijos
% Validación de los Ejercicios 5.1, 5.3 y 5.7 (Fundamentos de Robótica - Barrientos)

clear; clc; close all;

while true
    disp('==============================================================');
    disp('      MENÚ DE VALIDACIÓN DE NEWTON-EULER (BARRIENTOS)         ');
    disp('==============================================================');
    disp('1. Ejercicio 5.1 (Robot Cartesiano P-P)');
    disp('2. Ejercicio 5.3 (Robot Polar Tumbado R-P)');
    disp('3. Ejercicio 5.7 (Robot Planar R-R - Tipo SCARA)');
    disp('4. Salir');
    disp('==============================================================');
    
    opcion = input('Seleccione el ejercicio a validar (1-4): ');
    
    if opcion == 4
        disp('Saliendo del validador... ¡Éxitos con la presentación!');
        break;
    end
    
    % Limpieza de variables simbólicas entre ejecuciones para evitar colisiones
    clearvars -except opcion;
    syms g real
    
    %% ========================================================================
    %  BLOQUE 1: CONFIGURACIÓN DE PARÁMETROS SEGÚN EL CASO DE ESTUDIO
    % ========================================================================
    switch opcion
        case 1
            disp(' ');
            disp('>>> Cargando Parámetros: Ejercicio 5.1 (Cartesiano P-P) <<<');
            syms d1 d2 dd1 dd2 ddd1 ddd2 m1 m2 real
            
            GDL = 2;
            sigma = [1; 1]; % 1 = Prismática
            dq = [dd1; dd2]; 
            ddq = [ddd1; ddd2];
            
            z0 = [0; 0; 1];
            dv0 = [0; 0; g]; % Gravedad sobre el eje Z inercial
            
            p = {sym([0; 0; d1]), sym([0; d2; 0])};
            s = {sym([0; 0; 0]), sym([0; 0; 0])};
            
            % Matriz corregida para la rotación ortogonal del eje Z
            R = {[1, 0, 0; 0, 0, -1; 0, 1, 0], sym(eye(3))};
            
            m = [m1, m2];
            I = {sym(zeros(3,3)), sym(zeros(3,3))};
            
        case 2
            disp(' ');
            disp('>>> Cargando Parámetros: Ejercicio 5.3 (Polar Tumbado R-P) <<<');
            syms theta1 d2 dtheta1 dd2 ddtheta1 ddd2 m2 real
            m1 = sym(0); % El texto indica que m1 se asume nula
            
            GDL = 2;
            sigma = [0; 1]; % 0 = Rotacional, 1 = Prismática
            dq = [dtheta1; dd2]; 
            ddq = [ddtheta1; ddd2];
            
            z0 = [0; 0; 1];
            dv0 = [0; g; 0]; % Gravedad perpendicular (Eje Y inercial)
            
            p = {sym([0; 0; 0]), sym([0; 0; d2])};
            s = {sym([0; 0; 0]), sym([0; 0; 0])};
            
            % Matriz corregida para el giro perpendicular del brazo
            R = {[cos(theta1), 0, sin(theta1); sin(theta1), 0, -cos(theta1); 0, 1, 0], sym(eye(3))};
            
            m = [m1, m2];
            I = {sym(zeros(3,3)), sym(zeros(3,3))};
            
        case 3
            disp(' ');
            disp('>>> Cargando Parámetros: Ejercicio 5.7 (Planar SCARA R-R) <<<');
            syms q1 q2 qd1 qd2 qdd1 qdd2 l1 l2 d1x d2x m1 m2 real
            
            GDL = 2;
            sigma = [0; 0]; % Ambas Rotacionales
            dq = [qd1; qd2]; 
            ddq = [qdd1; qdd2];
            
            z0 = [0; 0; 1];
            dv0 = [0; g; 0]; % Gravedad en el plano vertical
            
            p = {sym([l1; 0; 0]), sym([l2; 0; 0])};
            s = {sym([-(l1 - d1x); 0; 0]), sym([-(l2 - d2x); 0; 0])};
            
            R = {[cos(q1), -sin(q1), 0; sin(q1), cos(q1), 0; 0, 0, 1], ...
                 [cos(q2), -sin(q2), 0; sin(q2), cos(q2), 0; 0, 0, 1]};
            
            m = [m1, m2];
            I = {sym(zeros(3,3)), sym(zeros(3,3))};
            
        otherwise
            disp('Opción no válida. Intente de nuevo.');
            continue;
    end
    
    % Pre-cálculo de inversas (transpuestas) de rotación
    R_inv = cell(1, GDL);
    for i = 1:GDL
        R_inv{i} = simplify(sym(R{i}).');
    end

    %% ========================================================================
    %  BLOQUE 2: NÚCLEO MATEMÁTICO DEL ALGORITMO DE NEWTON-EULER
    % ========================================================================
    disp(' ');
    disp('--------------------------------------------------------------');
    disp('             EJECUTANDO RECURSIÓN MATEMÁTICA                  ');
    disp('--------------------------------------------------------------');
    
    w0 = sym([0; 0; 0]); dw0 = sym([0; 0; 0]);
    w = cell(1, GDL); dw = cell(1, GDL); dv = cell(1, GDL); a_c = cell(1, GDL);
    w_ant = w0; dw_ant = dw0; dv_ant = dv0;
    
    disp('=> FASE 1: Cinemática hacia adelante (Base a Efector)');
    for i = 1:GDL
        Ri_ant = R_inv{i};
        if sigma(i) == 0 
            w{i} = Ri_ant * (w_ant + z0 * dq(i));
            dw{i} = Ri_ant * (dw_ant + z0 * ddq(i)) + cross(Ri_ant * w_ant, z0 * dq(i));
            dv{i} = cross(dw{i}, p{i}) + cross(w{i}, cross(w{i}, p{i})) + Ri_ant * dv_ant;
        else 
            w{i} = Ri_ant * w_ant;
            dw{i} = Ri_ant * dw_ant;
            dv{i} = Ri_ant * (z0 * ddq(i) + dv_ant) + cross(dw{i}, p{i}) + ...
                    2 * cross(w{i}, Ri_ant * (z0 * dq(i))) + cross(w{i}, cross(w{i}, p{i}));
        end
        a_c{i} = cross(dw{i}, s{i}) + cross(w{i}, cross(w{i}, s{i})) + dv{i};
        
        w{i} = simplify(w{i}); dw{i} = simplify(dw{i});
        dv{i} = simplify(dv{i}); a_c{i} = simplify(a_c{i});
        
        fprintf('\n[Eslabón %d]\n', i);
        disp('Velocidad Angular (w):'); pretty(w{i});
        disp('Acel. Centro de Masa (ac):'); pretty(a_c{i});
        
        w_ant = w{i}; dw_ant = dw{i}; dv_ant = dv{i};
    end
    
    disp('=> FASE 2: Dinámica hacia atrás (Efector a Base)');
    f = cell(1, GDL + 1); n = cell(1, GDL + 1);
    f{GDL+1} = sym([0; 0; 0]); n{GDL+1} = sym([0; 0; 0]);
    Tau = sym(zeros(GDL, 1));
    
    for i = GDL:-1:1
        if i == GDL
            R_next = sym(eye(3)); 
            term_cruzado = sym([0; 0; 0]);
        else
            R_next = R{i+1}; term_cruzado = cross(R_inv{i+1} * p{i}, f{i+1});
        end
        
        f{i} = simplify(R_next * f{i+1} + m(i) * a_c{i});
        term1_n = R_next * (n{i+1} + term_cruzado);
        term2_n = cross(p{i} + s{i}, m(i) * a_c{i});
        term3_n = I{i} * dw{i} + cross(w{i}, I{i} * w{i});
        n{i} = simplify(term1_n + term2_n + term3_n);
        
        if sigma(i) == 0
            Tau(i) = simplify(n{i}.' * (R_inv{i} * z0));
        else
            Tau(i) = simplify(f{i}.' * (R_inv{i} * z0));
        end
        
        fprintf('\n[Eslabón %d]\n', i);
        disp('Fuerza Resultante (f):'); pretty(f{i});
        disp('Momento Resultante (n):'); pretty(n{i});
    end
    
    %% ========================================================================
    %  RESULTADOS FINALES
    % ========================================================================
    disp('==============================================================');
    fprintf('  MODELO DINÁMICO INVERSO FINAL - EJERCICIO 5.%s \n', num2str(opcion*2-1 + (opcion==3)*2));
    disp('==============================================================');
    
    disp('Esfuerzo Articulación 1 (Tau_1) =');
    pretty(Tau(1));
    
    disp('Esfuerzo Articulación 2 (Tau_2) =');
    pretty(Tau(2));
    
    input('\nPresione [Enter] para volver al menú principal...');
    disp(' ');
end