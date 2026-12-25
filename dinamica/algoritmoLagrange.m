% =========================================================================
% ALGORITMO LAGRANGE PARA MODELADO DINAMICO
% =========================================================================
clear; clc;

% Declaracion de variables simbolicas para calculo analitico
syms th1 d2 dth1 dd2 ddth1 ddd2 real
syms m1 m2 L1 g real 

% Vectores de posicion, velocidad y aceleracion articular
q = [th1; d2];
dq = [dth1; dd2];
ddq = [ddth1; ddd2];
n = 2; % Numero de grados de libertad del robot

disp('==================================================');
disp('               ALGORITMO LAGRANGE                 ');
disp('==================================================');

%% L 1. Asignar parametros DH
disp('L 1: Asignacion de parametros Denavit-Hartenberg (DH)');
% Tabla DH del robot: [theta, d, a, alpha]
DH = [th1,  0, 0, -pi/2;  
        0, d2, 0,     0]; x
disp('Parametros DH establecido.');
disp('--------------------------------------------------');

%% L 2. Matrices de Transformacion Homogenea
disp('L 2: Calculo de Matrices de Transformacion 0_A_i');
A = cell(1, n);
T = eye(4); % Matriz base inicial

% Bucle para armar las matrices de paso a paso
for i = 1:n
    th = DH(i,1); d = DH(i,2); a = DH(i,3); alf = DH(i,4);
    Ai = [cos(th), -sin(th)*cos(alf),  sin(th)*sin(alf), a*cos(th);
          sin(th),  cos(th)*cos(alf), -cos(th)*sin(alf), a*sin(th);
          0,        sin(alf),          cos(alf),         d;
          0,        0,                 0,                1];
    T = T * Ai; 
    A{i} = simplify(T); % Simplificamos para no arrastrar terminos largos
end

disp('Matriz 0_A_1 =');
pretty(A{1})
disp('Matriz 0_A_2 =');
pretty(A{2})
disp('--------------------------------------------------');

%% L 3. Matrices U_ij
disp('L 3: Obtencion de matrices U_ij (Primera derivada)');
U = cell(n, n);

% Calculo de la primera derivada (velocidades)
for i = 1:n
    for j = 1:n
        if j <= i
            U{i,j} = simplify(diff(A{i}, q(j)));
        else
            U{i,j} = zeros(4,4); % Es cero si la articulacion no afecta al eslabon
        end
    end
end

disp('Matriz U11 =');
pretty(U{1,1})
disp('Matriz U21 =');
pretty(U{2,1})
disp('Matriz U22 =');
pretty(U{2,2})
disp('--------------------------------------------------');

%% L 4. Matrices U_ijk
disp('L 4: Obtencion de matrices U_ijk (Segunda derivada)');
U_ijk = cell(n, n, n);

% Calculo de la segunda derivada (aceleraciones)
for i = 1:n
    for j = 1:n
        for k = 1:n
            if j <= i && k <= i
                U_ijk{i,j,k} = simplify(diff(U{i,j}, q(k)));
            else
                U_ijk{i,j,k} = zeros(4,4);
            end
        end
    end
end
disp('Derivadas U_ijk ocultas por longitud.');
disp('--------------------------------------------------');

%% L 5. Matrices de pseudoinercias J_i
disp('L 5: Matrices de pseudoinercias J_1 y J_2');
% Inercias simplificadas dadas por el problema
J1 = [0, 0, 0,       0;
      0, 0, 0,       0;
      0, 0, m1*L1^2, m1*L1;
      0, 0, m1*L1,   m1];
J2 = [0, 0, 0, 0;
      0, 0, 0, 0;
      0, 0, 0, 0;
      0, 0, 0, m2];
J = {J1, J2};

disp('Matriz J1 =');
pretty(J1)
disp('Matriz J2 =');
pretty(J2)
disp('--------------------------------------------------');

%% L 6. Matriz de Inercias D
disp('L 6: Obtencion de la Matriz de Inercias D');
D = sym(zeros(n, n));

% Armado de D usando la suma de las trazas matriciales
for i = 1:n
    for j = 1:n
        suma_D = 0;
        for k = max(i,j):n
            suma_D = suma_D + trace(U{k,j} * J{k} * U{k,i}');
        end
        D(i,j) = simplify(suma_D);
    end
end
pretty(D)
disp('--------------------------------------------------');

%% L 7. Terminos h_ikm
disp('L 7: Calculo de los terminos h_ikm (Christoffel)');
h_ikm = sym(zeros(n, n, n));

% Calculo de los terminos de interaccion 
for i = 1:n
    for k = 1:n
        for m = 1:n
            suma_h = 0;
            for j = max([i, k, m]):n
                suma_h = suma_h + trace(U_ijk{j,k,m} * J{j} * U{j,i}');
            end
            h_ikm(i,k,m) = simplify(suma_h);
        end
    end
end
disp('Terminos de interaccion calculados, ocultados por longitud.');
disp('--------------------------------------------------');

%% L 8. Matriz de Coriolis H
disp('L 8: Matriz columna de fuerzas de Coriolis y centrifuga H');
H = sym(zeros(n, 1));

% Ensamblaje del vector H multiplicando por las velocidades
for i = 1:n
    suma_H = 0;
    for k = 1:n
        for m = 1:n
            suma_H = suma_H + h_ikm(i,k,m) * dq(k) * dq(m);
        end
    end
    H(i) = simplify(suma_H);
end
pretty(H)
disp('--------------------------------------------------');

%% L 9. Matriz columna de fuerzas de gravedad C
disp('L 9: Matriz columna de fuerzas de gravedad C (Apoyado en la pared)');

g_vec = [g, 0, 0, 0]; % La gravedad apunta en x0 por la posicion tumbada

% Ubicacion del centro de masa para cada eslabon
r1 = [0; 0; L1; 1];
r2 = [0; 0; 0; 1];
r_m = {r1, r2};
masas = [m1, m2];

C = sym(zeros(n, 1));

% Calculo del peso que soporta cada motor
for i = 1:n
    suma_C = 0;
    for j = i:n
        suma_C = suma_C - masas(j) * (g_vec * U{j,i} * r_m{j});
    end
    C(i) = simplify(suma_C);
end
pretty(C)
disp('--------------------------------------------------');

%% L 10. Ecuacion dinamica del sistema Tau
disp('L 10: Ecuacion Dinamica Final (Tau)');

% Suma total de los esfuerzos dinamicos
Tau = simplify(D * ddq + H + C);

disp('T_1 (Par motor articulacion 1) = ');
pretty(Tau(1))

disp('F_2 (Fuerza motora articulacion 2) = ');
pretty(Tau(2))
disp('==================================================');