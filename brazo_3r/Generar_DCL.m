function Generar_DCL()
    % --- PARÁMETROS DEL MODELO (Tus Datos) ---
    d_ins = 0.02;    % Brazo de potencia (m)
    d_mg  = 0.06;    % Brazo de masa mano+guante (m)
    d_obj = 0.14;    % Brazo de resistencia objeto (m)
    
    % Magnitudes para visualización (Escaladas para que se vean bien)
    F_m   = 86;      % Fuerza Muscular (N)
    W_mg  = 7.85;    % Peso Mano (N)
    W_obj = 19.62;   % Peso Objeto (N)
    R_y   = 58.53;   % Reacción (N)
    
    % Factor de escala para que las flechas no sean gigantes en la gráfica
    scale = 0.0015; 

    % --- CONFIGURACIÓN DE LA FIGURA ---
    figure('Name', 'DCL Muñeca', 'Color', 'w');
    hold on;
    axis equal;
    grid on;
    
    % Limites de la gráfica
    xlim([-0.04, 0.18]);
    ylim([-0.1, 0.2]);
    xlabel('Distancia (m)');
    ylabel('Fuerza (N) [Escala Visual]');
    title('Diagrama de Cuerpo Libre (DCL) - Flexión de Muñeca');

    % 1. DIBUJAR LA BARRA (MANO)
    % Línea gruesa gris
    plot([0, d_obj], [0, 0], 'Color', [0.7 0.7 0.7], 'LineWidth', 10);
    % Eje central negro
    plot([-0.02, 0.16], [0, 0], 'k--'); 

    % 2. DIBUJAR EL PIVOTE (FULCRO)
    plot(0, 0, '^k', 'MarkerSize', 15, 'MarkerFaceColor', 'k');
    text(0, -0.02, 'Fulcro (O)', 'HorizontalAlignment', 'center', 'FontSize', 10);

    % 3. DIBUJAR VECTORES (Usando Quiver para flechas)
    
    % A. Fuerza Muscular (Fm) - Verde, Hacia Arriba
    quiver(d_ins, 0, 0, F_m*scale, 'Color', [0 0.6 0], 'LineWidth', 2, 'MaxHeadSize', 0.5, 'AutoScale', 'off');
    text(d_ins, F_m*scale + 0.01, 'F_m (86N)', 'Color', [0 0.6 0], 'HorizontalAlignment', 'center', 'FontWeight', 'bold');

    % B. Peso Mano (Wmg) - Azul, Hacia Abajo
    quiver(d_mg, 0, 0, -W_mg*scale*3, 'Color', 'b', 'LineWidth', 2, 'MaxHeadSize', 0.5, 'AutoScale', 'off');
    text(d_mg, -W_mg*scale*3 - 0.015, 'W_{mg}', 'Color', 'b', 'HorizontalAlignment', 'center');

    % C. Peso Objeto (Wobj) - Rojo, Hacia Abajo
    quiver(d_obj, 0, 0, -W_obj*scale*2, 'Color', 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5, 'AutoScale', 'off');
    text(d_obj, -W_obj*scale*2 - 0.015, 'W_{obj} (2kg)', 'Color', 'r', 'HorizontalAlignment', 'center', 'FontWeight', 'bold');

    % D. Reacción (Ry) - Negro, Hacia Abajo en el origen
    quiver(0, 0, 0, -R_y*scale, 'k', 'LineWidth', 2, 'MaxHeadSize', 0.5, 'AutoScale', 'off');
    text(-0.015, -R_y*scale/2, 'R_y', 'Color', 'k');

    % 4. DIBUJAR TORQUE MOTOR (Flecha Curva)
    % Creamos un arco paramétrico
    r_arc = 0.035; % Radio del arco
    theta = linspace(pi/4, 3*pi/4, 50); % Ángulo del arco (de 45 a 135 grados)
    x_arc = r_arc * cos(theta);
    y_arc = r_arc * sin(theta);
    
    plot(x_arc, y_arc, 'm', 'LineWidth', 2); % Línea magenta
    
    % Punta de la flecha del torque (manual para control preciso)
    % Usamos un pequeño triángulo en el final del arco
    p1 = [x_arc(end), y_arc(end)];
    % Vector dirección tangente
    v_tan = [-sin(theta(end)), cos(theta(end))]; 
    quiver(p1(1), p1(2), v_tan(1), v_tan(2), 0.015, 'Color', 'm', 'LineWidth', 2, 'MaxHeadSize', 2, 'AutoScale', 'off');
    
    text(-0.03, 0.04, 'T_{motor}', 'Color', 'm', 'FontWeight', 'bold', 'FontSize', 12);

    hold off;
end