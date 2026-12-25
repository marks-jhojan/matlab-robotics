syms theta1 d2 d3 theta4

theta = [theta1,   0,  0, theta4];
d     = [   400,  d2, d3,    200];
a     = [     0,  50,  0,      0];
alpha = [     0, -90,  0,      0];

T_total = eye(4);

fprintf('--- Iniciando cálculo de Cinemática Directa ---\n\n')

for i = 1:length(theta)
   
    th  = theta(i);
    di  = d(i);
    ai  = a(i);
    ali = alpha(i);

    Ti = [cosd(th), -sind(th)*cosd(ali),  sind(th)*sind(ali), ai*cosd(th);
          sind(th),  cosd(th)*cosd(ali), -cosd(th)*sind(ali), ai*sind(th);
                 0,           sind(ali),           cosd(ali),          di;
                 0,                   0,                   0,           1];

    fprintf('Calculando T%d-%d:\n', i-1, i);
    disp(Ti);
    
    T_total = T_total * Ti;
end
fprintf('--------------------------------------\nMATRIZ T_FINAL\n');
disp(T_total);
