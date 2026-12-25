function [T_inv] = H_inv(T)
    % Calcula la inversa de una Matriz de Transformación Homogénea (T)
    % de manera eficiente.

    % Extraer la matriz de rotación R (3x3)
    R = T(1:3, 1:3);

    % Extraer el vector de traslación p (3x1)
    p = T(1:3, 4);

    % Calcular la transpuesta de R
    Rt = R';

    % Calcular la nueva parte de traslación: -R' * p
    p_inv = -Rt * p;

    % Construir la matriz inversa (temporal)
    T_inv_temp = [ Rt,   p_inv;
                   0, 0, 0, 1];
    
    % --- ¡NUEVA LÍNEA! ---
    % Simplificar el resultado antes de devolverlo
    T_inv = simplify(T_inv_temp);
end