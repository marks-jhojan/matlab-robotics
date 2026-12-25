clc; clear; close all;

%% ======== EJERCICIO 1 ========
disp('=== EJERCICIO 1 ===')
% Traslación p(6, -3, 8)
Tp = [1 0 0 6;
      0 1 0 -3;
      0 0 1 8;
      0 0 0 1];

% Vector en el sistema O'UVW
ruvw = [-2; 7; 3; 1];
% Transformación al sistema OXYZ
rxyz = Tp * ruvw

%% ======== EJERCICIO 4 ========
disp('=== EJERCICIO 2 ===')
% Vector r_XYZ
rxyz = [4; 4; 11; 1];
% Transformación T(p)
Tp = [1 0 0 6;
      0 1 0 -3;
      0 0 1 8;
      0 0 0 1];
% Inversa para pasar de XYZ a UVW
Tinv = inv(Tp);
ruvw = Tinv * rxyz

%% ======== EJERCICIO 3 ========
disp('=== EJERCICIO 3 ===')
% Rotación 90° sobre OX y luego traslación (8, -4, 12)
theta = deg2rad(90);
Rx = [1 0 0 0;
      0 cos(theta) -sin(theta) 0;
      0 sin(theta)  cos(theta) 0;
      0 0 0 1];
Tp = [1 0 0 8;
      0 1 0 -4;
      0 0 1 12;
      0 0 0 1];

% Transformación total: primero rota, luego traslada
T = Tp * Rx;

% Vector original
ruvw = [-3; 4; -11; 1];
% Resultado
rxyz = T * ruvw

%% ======== EJERCICIO 4 ========
disp('=== EJERCICIO 4 ===')
% Ahora: primero traslación, luego rotación
T = Rx * Tp;
rxyz = T * ruvw