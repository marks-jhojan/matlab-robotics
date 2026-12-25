clear;
clc;
close all;

% -----------------------------------------------------------------
% 1. PARÁMETROS D-H
%    Columnas: [ a_i | alpha_i (grados) | d_i | theta_i_offset (grados) ]
% -----------------------------------------------------------------
dh_params = [
    0,       0,     0.1,    0;     % Junta 1
    0,      -90,     0.3,   0;   % Junta 2 
    0.45,   0,     0,     -90;   % Junta 3
    0,      -90,     0.2,      0;     % Junta 4
    0,      90,    0.3,     0;     % Junta 5
    0.08,    0,    0,       0      % Junta 6
];


disp('--- Cálculo de Cinemática Directa (6 GDL) ---');
prompt = 'Introduce los 6 ángulos (grados), separados por coma (ej: 0, 45, -90, 0, 0, 0): ';
entrada_usuario = input(prompt, 's');

% Calculo
try
    q_grados = str2double(split(entrada_usuario, ','));
    
    if length(q_grados) ~= 6 || any(isnan(q_grados))
        error('Entrada inválida. Se requieren 6 números separados por comas.');
    end

    num_juntas = 6;
    T_base_herramienta = eye(4); 
    
    matrices_transformacion = cell(1, num_juntas + 1);
    posiciones_juntas = zeros(3, num_juntas + 1);
    
    matrices_transformacion{1} = T_base_herramienta;
    posiciones_juntas(:, 1) = T_base_herramienta(1:3, 4);
    
    for i = 1:num_juntas
        a_i = dh_params(i, 1);
        alpha_grados = dh_params(i, 2);
        d_i = dh_params(i, 3);
        theta_offset_grados = dh_params(i, 4);
        
        theta_rad = deg2rad(q_grados(i) + theta_offset_grados);
        alpha_rad = deg2rad(alpha_grados);
        
        T_actual = construir_matriz_dh(theta_rad, d_i, a_i, alpha_rad);
        
        T_base_herramienta = T_base_herramienta * T_actual;
        
        matrices_transformacion{i+1} = T_base_herramienta;
        posiciones_juntas(:, i+1) = T_base_herramienta(1:3, 4);
    end
    
    
    % 4. MOSTRAR RESULTADOS
    fprintf('\n========================================\n');
    fprintf('   RESULTADO FINAL: Matriz T(6 -> 0)\n');
    fprintf('========================================\n');
    disp(T_base_herramienta);
    
    posicion_final = T_base_herramienta(1:3, 4);
    rotacion_final = T_base_herramienta(1:3, 1:3);
    
    fprintf('Posición del Efector Final (X, Y, Z):\n');
    fprintf('  X = %.4f\n', posicion_final(1));
    fprintf('  Y = %.4f\n', posicion_final(2));
    fprintf('  Z = %.4f\n', posicion_final(3));
    
    fprintf('\nMatriz de Rotación del Efector Final (R_0^6):\n');
    disp(rotacion_final);
    
    
    % 5. GRAFICAR EL ROBOT
    titulo_grafico = sprintf('Configuración: q = [%s]', entrada_usuario);
    graficar_robot(matrices_transformacion, posiciones_juntas, titulo_grafico);
    
catch ME
    fprintf(2, 'ERROR: %s\n', ME.message);
end


%   FUNCIONES AUXILIARES
function T = construir_matriz_dh(theta_rad, d, a, alpha_rad)
    % Calcula la matriz de transformación D-H (recibe ángulos en radianes)
    c_th = cos(theta_rad);
    s_th = sin(theta_rad);
    c_al = cos(alpha_rad);
    s_al = sin(alpha_rad);
    
    T = [ c_th, -c_al*s_th,  s_al*s_th, a*c_th;
          s_th,  c_al*c_th, -s_al*c_th, a*s_th;
          0,     s_al,       c_al,      d;
          0,     0,          0,         1 ];
end

function graficar_robot(lista_matrices_T, origenes, titulo)
    % Dibuja el robot y sus tramas DH en 3D
    
    figure; 
    ax = axes('Parent', gcf, 'NextPlot', 'add'); 
    
    % Eslabones
    plot3(ax, origenes(1, :), origenes(2, :), origenes(3, :), 'b-o', ...
          'LineWidth', 2.5, 'MarkerSize', 6, 'MarkerFaceColor', 'r');
    
    % Tramas
    for i = 1:length(lista_matrices_T)
        T_actual = lista_matrices_T{i};
        posicion = T_actual(1:3, 4);
        R_actual = T_actual(1:3, 1:3);
        nombre_eje = ['F' num2str(i-1)];
        
        dibujar_ejes(ax, R_actual, posicion, 0.1, nombre_eje);
    end
    
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title(titulo);
    grid on;
    axis equal; 
    view(30, 20); 
    rotate3d on;
end

function dibujar_ejes(ax, R, origen, escala, nombre)
    % Dibuja una trama de coordenadas (X=rojo, Y=verde, Z=azul)
    
    quiver3(ax, origen(1), origen(2), origen(3), R(1,1), R(2,1), R(3,1), 'r', 'LineWidth', 2, 'AutoScaleFactor', escala);
    quiver3(ax, origen(1), origen(2), origen(3), R(1,2), R(2,2), R(3,2), 'g', 'LineWidth', 2, 'AutoScaleFactor', escala);
    quiver3(ax, origen(1), origen(2), origen(3), R(1,3), R(2,3), R(3,3), 'b', 'LineWidth', 2, 'AutoScaleFactor', escala);
    text(ax, origen(1)+0.02, origen(2)+0.02, origen(3)+0.02, nombre, 'FontSize', 10);
end