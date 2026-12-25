% =========================================================================
% ALGORITMO LAGRANGE PARA MODELADO DINAMICO RRP
% =========================================================================
clear; clc;

% Declaracion de variables simbolicas para calculo analitico
syms th1 th2 d3 dth1 dth2 dd3 ddth1 ddth2 ddd3 real
syms g real

% Vectores de posicion, velocidad y aceleracion articular
q = [th1; th2; d3];
dq = [dth1; dth2; dd3];
ddq = [ddth1; ddth2; ddd3];
n = 3; % Numero de grados de libertad del robot (RRP)

disp('==================================================');
disp(' ALGORITMO LAGRANGE - ROBOT RRP (Datos Fusion 360)');
disp('==================================================');

%% L 0. Parametros fisicos extraidos del CAD

% ESLABON 1 (Pilar vertical)
m1 = 0.00702;
r1 = [0; -0.000351; 0.022138];
Ixx1 = 1136.395e-9; Iyy1 = 1119.419e-9; Izz1 = 35.202e-9;
Ixy1 = 0; Ixz1 = 0; Iyz1 = 0;

% ESLABON 2 (Guia horizontal)
m2 = 0.005203;
r2 = [-0.015000; -0.005000; 0];
Ixx2 = 17.613e-9; Iyy2 = 484.053e-9; Izz2 = 488.120e-9;
Ixy2 = 0; Ixz2 = 0; Iyz2 = 0;

% ESLABON 3 (Deslizador prismatico)
m3 = 0.002237;
r3 = [-0.005000; -0.003961; 0];
Ixx3 = 28.315e-9; Iyy3 = 32.725e-9; Izz3 = 34.762e-9;
Ixy3 = 0; Ixz3 = 0; Iyz3 = 0;

% Tensores de inercia
I1 = [Ixx1, -Ixy1, -Ixz1; -Ixy1, Iyy1, -Iyz1; -Ixz1, -Iyz1, Izz1];
I2 = [Ixx2, -Ixy2, -Ixz2; -Ixy2, Iyy2, -Iyz2; -Ixz2, -Iyz2, Izz2];
I3 = [Ixx3, -Ixy3, -Ixz3; -Ixy3, Iyy3, -Iyz3; -Ixz3, -Iyz3, Izz3];

% Funcion para transformar el tensor estandar en matriz de Pseudoinercia J
crear_J = @(I, m, r) [ 0.5*(-I(1,1)+I(2,2)+I(3,3)), I(1,2), I(1,3), m*r(1);
                       I(1,2), 0.5*(I(1,1)-I(2,2)+I(3,3)), I(2,3), m*r(2);
                       I(1,3), I(2,3), 0.5*(I(1,1)+I(2,2)-I(3,3)), m*r(3);
                       m*r(1), m*r(2), m*r(3), m ];

J1 = crear_J(I1, m1, r1);
J2 = crear_J(I2, m2, r2);
J3 = crear_J(I3, m3, r3);
J = {J1, J2, J3};

%% L 1. Asignar parametros DH
disp('L 1: Asignacion de parametros Denavit-Hartenberg (DH)');
% Altura del pilar en metros (basado en el cuadro delimitador del CAD)
L1_altura = 0.042; 

% Tabla DH: [theta, d, a, alpha]
DH = [th1, L1_altura, 0,  pi/2;  
      th2, 0,         0, -pi/2;
      0,   d3,        0,  0];
disp('Parametros DH establecidos.');
disp('--------------------------------------------------');

%% L 2. Matrices de Transformacion Homogenea
disp('L 2: Calculo de Matrices de Transformacion 0_A_i');
A = cell(1, n);
T = eye(4);
for i = 1:n
    th = DH(i,1); d = DH(i,2); a = DH(i,3); alf = DH(i,4);
    Ai = [cos(th), -sin(th)*cos(alf),  sin(th)*sin(alf), a*cos(th);
          sin(th),  cos(th)*cos(alf), -cos(th)*sin(alf), a*sin(th);
          0,        sin(alf),          cos(alf),         d;
          0,        0,                 0,                1];
    T = T * Ai; 
    A{i} = simplify(T);
end
disp('--------------------------------------------------');

%% L 3. Matrices U_ij
disp('L 3: Obtencion de matrices U_ij');
U = cell(n, n);
for i = 1:n
    for j = 1:n
        if j <= i
            U{i,j} = simplify(diff(A{i}, q(j)));
        else
            U{i,j} = zeros(4,4);
        end
    end
end
disp('--------------------------------------------------');

%% L 4. Matrices U_ijk
disp('L 4: Obtencion de matrices U_ijk');
U_ijk = cell(n, n, n);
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
disp('--------------------------------------------------');

%% L 6. Matriz de Inercias D
disp('L 6: Obtencion de la Matriz de Inercias D');
D = sym(zeros(n, n));
for i = 1:n
    for j = 1:n
        suma_D = 0;
        for k = max(i,j):n
            suma_D = suma_D + trace(U{k,j} * J{k} * U{k,i}');
        end
        D(i,j) = simplify(suma_D);
    end
end
disp('--------------------------------------------------');

%% L 7. Terminos h_ikm
disp('L 7: Calculo de los terminos h_ikm (Christoffel)');
h_ikm = sym(zeros(n, n, n));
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
disp('--------------------------------------------------');

%% L 8. Matriz de Coriolis H
disp('L 8: Matriz de fuerzas de Coriolis y centrifuga H');
H = sym(zeros(n, 1));
for i = 1:n
    suma_H = 0;
    for k = 1:n
        for m = 1:n
            suma_H = suma_H + h_ikm(i,k,m) * dq(k) * dq(m);
        end
    end
    H(i) = simplify(suma_H);
end
disp('--------------------------------------------------');

%% L 9. Matriz de gravedad C
disp('L 9: Matriz columna de fuerzas de gravedad C');
g_vec = [0, 0, -g, 0]; % Gravedad en Z negativo (Robot de pie)
r_m = {[r1; 1], [r2; 1], [r3; 1]};
masas = [m1, m2, m3];
C = sym(zeros(n, 1));

for i = 1:n
    suma_C = 0;
    for j = i:n
        suma_C = suma_C - masas(j) * (g_vec * U{j,i} * r_m{j});
    end
    C(i) = simplify(suma_C);
end
disp('--------------------------------------------------');

%% L 10. Ecuacion dinamica del sistema Tau
disp('L 10: Ecuacion Dinamica Final (Tau)');
Tau = simplify(D * ddq + H + C);

disp('T_1 (Par motor articulacion 1 en N*m) = ');
pretty(Tau(1))
disp('T_2 (Par motor articulacion 2 en N*m) = ');
pretty(Tau(2))
disp('F_3 (Fuerza lineal articulacion 3 en N) = ');
pretty(Tau(3))
disp('==================================================');

%% L 11. Formato Limpio para el Informe
disp('L 11: Ecuaciones simplificadas a 4 cifras significativas');

% Forzamos al motor simbolico a usar maximo 4 cifras
digits(4); 

% Expandimos, aplicamos el redondeo y volvemos a simplificar para agrupar terminos
Tau_limpio = simplify(vpa(expand(Tau))); 

disp('T_1 (Par motor articulacion 1 en N*m) = ');
pretty(Tau_limpio(1))
disp('T_2 (Par motor articulacion 2 en N*m) = ');
pretty(Tau_limpio(2))
disp('F_3 (Fuerza lineal articulacion 3 en N) = ');
pretty(Tau_limpio(3))
disp('==================================================');