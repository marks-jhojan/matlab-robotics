%% ================================================================
% Transformaciones homogéneas
% ================================================================
clear; clc;

%% ============================ EJERCICIO 1 ============================
% Enunciado: Rot φ en OX, Trasl 'a' en OX, Trasl 'd' en OZ, Rot ψ en OZ
syms phi psi a d real

Rx_phi = [ 1,        0,         0, 0;
           0, cos(phi), -sin(phi), 0;
           0, sin(phi),  cos(phi), 0;
           0,        0,         0, 1 ];

Tx_a   = [ 1, 0, 0, a;
           0, 1, 0, 0;
           0, 0, 1, 0;
           0, 0, 0, 1 ];

Tz_d   = [ 1, 0, 0, 0;
           0, 1, 0, 0;
           0, 0, 1, d;
           0, 0, 0, 1 ];

Rz_psi = [ cos(psi), -sin(psi), 0, 0;
           sin(psi),  cos(psi), 0, 0;
                   0,          0, 1, 0;
                   0,          0, 0, 1 ];

T1 = Rz_psi * Tz_d * Tx_a * Rx_phi;

disp('=== EJERCICIO 1 ===');
disp('T =');
disp(simplify(T1));

%% ============================ EJERCICIO 2 ============================
angZ =  90; angX = -90;
px = 5; py = 5; pz = 10;

Rz90 = [ cosd(angZ), -sind(angZ), 0, 0;
         sind(angZ),  cosd(angZ), 0, 0;
                   0,          0, 1, 0;
                   0,          0, 0, 1 ];

TxP  = [ 1, 0, 0, px;
         0, 1, 0, py;
         0, 0, 1, pz;
         0, 0, 0,  1 ];

Rxm90 = [ 1,           0,            0, 0;
          0, cosd(angX), -sind(angX), 0;
          0, sind(angX),  cosd(angX), 0;
          0,           0,            0, 1 ];

T2 = Rz90 * TxP * Rxm90;

disp(' ');
disp('=== EJERCICIO 2 ===');
disp('T =');
disp(T2);

%% ============================ EJERCICIO 3 ============================
syms a c d e real
angle = 180;

Tyz = [ 1, 0,  0,      0;
        0, 1,  0,  a - d;
        0, 0,  1,  c + e;
        0, 0,  0,     1 ];
Rx = [ 1,        0,             0, 0;
       0, cosd(angle), -sind(angle), 0;
       0, sind(angle),  cosd(angle), 0;
       0,        0,             0, 1 ];

Rz = [ cosd(angle), -sind(angle),  0,  0;
       sind(angle),  cosd(angle),  0,  0;
                0,           0,  1,  0; 
                0,           0,  0,  1];


T3 = Tyz * Rz * Rx ;
% Sustitución de medidas: a=6, b=3, c=2, d=4, e=3

T3_num = subs(T3, {a,c,d,e}, {6,2,4,3});

disp(' ');
disp('=== EJERCICIO 3 ===');
disp('T (simbólica) =');
disp(T3);
disp('T (con a=6, c=2, d=4, e=3) =');
disp(T3_num);

%% ============================ (OPCIONAL) EJERCICIO 4 ==================
p = [7; 0; 4; 1];

Rz90 = [ 0, -1, 0, 0;
         1,  0, 0, 0;
         0,  0, 1, 0;
         0,  0, 0, 1 ];

Rx90 = [ 1, 0,  0, 0;
         0, 0, -1, 0;
         0, 1,  0, 0;
         0, 0,  0, 1 ];

p_out = Rx90 * (Rz90 * p);

disp(' ');
disp('=== EJERCICIO 4 ===');
disp('rxyz =');
disp(p_out);
