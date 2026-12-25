function [T] = DH(theta, d, a, alpha)
    % Calcula la Matriz de Transformación Homogénea
    % usando parámetros DH estándar

    T_temp = [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
              sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
              0,           sin(alpha),            cos(alpha),            d;
              0,           0,                     0,                     1];

    % --- ¡NUEVA LÍNEA! ---
    % Simplificar el resultado antes de devolverlo
    T = simplify(T_temp);
end