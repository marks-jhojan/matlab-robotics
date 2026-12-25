%% ALGORITMO DE NEWTON-EULER
clc; clear; close all;

fprintf('==============================================================\n');
fprintf('    ALGORITMO DE NEWTON-EULER - ROBOT POLAR\n');
fprintf('==============================================================\n\n');

%% N-E 1 & 2: CONFIGURACIÓN INICIAL
% Variables simbólicas
syms th1 d2 dth1 dd2 ddth1 ddd2 real   % Posición, velocidad y aceleración
syms m1 m2 L1 g real                   % Masas, distancias y gravedad

% Agrupamos variables para iterar fácilmente
q   = [th1, d2]; 
dq  = [dth1, dd2]; 
ddq = [ddth1, ddd2];
sigma = [0, 1]; % 0 = Rotacional, 1 = Prismática

% Tabla D-H
DH = [th1,  0,  0, -pi/2;
        0, d2,  0,     0];

% Restricciones específicas
s = { [0; 0; L1], [0; 0; 0] };       % Centros de gravedad concentrados
I = { zeros(3,3), zeros(3,3) };      % Inercias nulas
m = [m1, m2];

% Condiciones Iniciales {S_0}
omega_prev  = sym([0; 0; 0]);
domega_prev = sym([0; 0; 0]);
v_prev      = sym([0; 0; 0]);
dv_prev     = sym([0; 0; g]);
z0          = [0; 0; 1];

% Fuerzas extremas nulas
f_next = sym([0; 0; 0]); 
n_next = sym([0; 0; 0]); 

%% PREASIGNACIÓN
n_DOF = 2;
omega = cell(1, n_DOF); domega = cell(1, n_DOF); dv = cell(1, n_DOF); a = cell(1, n_DOF);
f = cell(1, n_DOF); n_torque = cell(1, n_DOF); tau = sym(zeros(n_DOF, 1));
p = cell(1, n_DOF); R_forw = cell(1, n_DOF);

%% ITERACIONES HACIA ADELANTE
for i = 1:n_DOF
    fprintf('>>> ITERACIÓN HACIA ADELANTE: ESLABÓN %d <<<\n', i);
    
    th = DH(i,1); d_i = DH(i,2); a_i = DH(i,3); al = DH(i,4);
    
    % N-E 3: Matrices de rotación ^(i-1)R_i
    R_i_minus1_to_i = [cos(th), -cos(al)*sin(th),  sin(al)*sin(th);
                       sin(th),  cos(al)*cos(th), -sin(al)*cos(th);
                       0,        sin(al),          cos(al)];
    R_forw{i} = R_i_minus1_to_i;
    R_inv = R_i_minus1_to_i.'; 
    
    p{i} = [a_i; d_i*sin(al); d_i*cos(al)];
    
    % N-E 4: Velocidad angular ^i(w)_i = ^iR_(i-1) * ( ^(i-1)(w)_(i-1) + z0 * dot(q)_i )
    if sigma(i) == 0
        omega{i} = R_inv * (omega_prev + z0 * dq(i));
    else
        omega{i} = R_inv * omega_prev;
    end
    omega{i} = simplify(omega{i});
    disp(['^', num2str(i), 'w_', num2str(i), ' =']); disp(omega{i});  % num2str(): Convierte un número (como i) en texto para poder concatenarlo.
    
    % N-E 5: Aceleración angular ^i(dw)_i = ^iR_(i-1) * ( ^(i-1)(dw)_(i-1) + z0 * ddot(q)_i + ^(i-1)w_(i-1) x z0 * dot(q)_i )
    if sigma(i) == 0
        domega{i} = R_inv * (domega_prev + z0 * ddq(i) + cross(omega_prev, z0 * dq(i)));  % cross(A, B): Calcula el producto vectorial (producto cruz) 

    else
        domega{i} = R_inv * domega_prev;
    end
    domega{i} = simplify(domega{i});
    disp(['^', num2str(i), 'dw_', num2str(i), ' =']); disp(domega{i});
    
    % N-E 6: Aceleración lineal del sistema ^i(dv)_i (Aceleración de Coriolis y centrífuga incluidas)
    if sigma(i) == 0
        dv{i} = cross(domega{i}, p{i}) + cross(omega{i}, cross(omega{i}, p{i})) + R_inv * dv_prev;
    else
        dv{i} = R_inv * (z0 * ddq(i) + dv_prev) + cross(domega{i}, p{i}) + ...
                2 * cross(omega{i}, R_inv * (z0 * dq(i))) + cross(omega{i}, cross(omega{i}, p{i}));
    end
    dv{i} = simplify(dv{i});
    disp(['^', num2str(i), 'dv_', num2str(i), ' =']); disp(dv{i});
    
    % N-E 7: Aceleración lineal del CdG ^ia_i = ^i(dw)_i x ^is_i + ^i(w)_i x ( ^i(w)_i x ^is_i ) + ^i(dv)_i
    a{i} = cross(domega{i}, s{i}) + cross(omega{i}, cross(omega{i}, s{i})) + dv{i};
    a{i} = simplify(a{i});
    disp(['^', num2str(i), 'a_', num2str(i), ' =']); disp(a{i});
    disp('----------------------------------------------------');
    
    omega_prev = omega{i}; domega_prev = domega{i}; dv_prev = dv{i};
end

%% ITERACIONES HACIA ATRÁS
for i = n_DOF:-1:1
    fprintf('<<< ITERACIÓN HACIA ATRÁS: ESLABÓN %d >>>\n', i);
    
    if i == n_DOF
        R_next_mat = eye(3); 
    else
        R_next_mat = R_forw{i+1}; 
    end
    
    % N-E 8: Fuerzas ^if_i = ^iR_(i+1) * ^(i+1)f_(i+1) + m_i * ^ia_i
    f{i} = R_next_mat * f_next + m(i) * a{i};
    f{i} = simplify(f{i});
    disp(['^', num2str(i), 'f_', num2str(i), ' =']); disp(f{i});
    
    % N-E 9: Pares ^in_i (Torque ejercido sobre el eslabón)
    term1 = R_next_mat * (n_next + cross(R_next_mat.' * p{i}, f_next));
    term2 = cross(p{i} + s{i}, m(i) * a{i});
    term3 = I{i} * domega{i} + cross(omega{i}, I{i} * omega{i}); % I_i es 0 aquí
    
    n_torque{i} = term1 + term2 + term3;
    n_torque{i} = simplify(n_torque{i});
    disp(['^', num2str(i), 'n_', num2str(i), ' =']); disp(n_torque{i});
    
    % N-E 10: Extracción de Tau / F
    R_inv_i = R_forw{i}.';
    if sigma(i) == 0
        tau(i) = n_torque{i}.' * R_inv_i * z0;
    else
        tau(i) = f{i}.' * R_inv_i * z0;
    end
    % Recolección de términos para visualización compacta
    tau(i) = collect(simplify(tau(i)), [ddth1, ddd2, m1, m2]);
    disp('----------------------------------------------------');
    
    f_next = f{i}; n_next = n_torque{i};
end

%% RESULTADOS FINALES
fprintf('==============================================================\n');
fprintf('    ECUACIONES DEL MODELO DINÁMICO (COINCIDE CON EQ 5.30)\n');
fprintf('==============================================================\n');

T1_simplificado = collect(tau(1), [m2, m1]);
F2_simplificado = collect(tau(2), m2);

fprintf('\nT1 (Par motor en rotación theta_1):\n');
pretty(T1_simplificado)

fprintf('\nF2 (Fuerza en traslación d_2):\n');
pretty(F2_simplificado)


%% RESULTADOS FINALES
fprintf('==============================================================\n');
fprintf('    ECUACIONES DEL MODELO DINÁMICO\n');
fprintf('==============================================================\n');

for i = 1:n_DOF
    if sigma(i) == 0
        fprintf('\nPar motor en articulación %d (Rotacional - Tau_%d):\n', i, i);
    else
        fprintf('\nFuerza en articulación %d (Prismática - Tau_%d):\n', i, i);
    end
    
    ecuacion_final = simplify(tau(i));
    
    %Agrupa usando el vector de aceleraciones 'ddq' 
    ecuacion_final = collect(ecuacion_final, ddq);

    pretty(ecuacion_final)
end