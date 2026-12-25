%% CONVOLUCIONES DE RECT Y TRI
% Script para graficar x(t), h(t) y su convolución en 10 ejercicios

clear; close all; clc;

dt = 0.01;                 % paso de tiempo
t  = -10:dt:10;            % eje de tiempo para x(t) y h(t)
t_conv = 2*t(1):dt:2*t(end);   % eje de tiempo para la convolución

%% ===================== EJERCICIO 1 =========================
% x(t) = 3·rect(t/4)
% h(t) = 2·rect((t - 2)/2)

x = 3*rectf(t/4);
h = 2*rectf((t-2)/2);
y = conv(x,h)*dt;

figure(1)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 1: x(t) = 3·rect(t/4)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = 2·rect((t-2)/2)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 2 =========================
% x(t) = 2·tri(t/3)
% h(t) = rect((t + 2)/4)

x = 2*trif(t/3);
h = rectf((t+2)/4);
y = conv(x,h)*dt;

figure(2)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 2: x(t) = 2·tri(t/3)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = rect((t+2)/4)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 3 =========================
% x(t) = 4·rect((t - 1)/2)
% h(t) = tri(t/4)

x = 4*rectf((t-1)/2);
h = trif(t/4);
y = conv(x,h)*dt;

figure(3)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 3: x(t) = 4·rect((t-1)/2)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = tri(t/4)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 4 =========================
% x(t) = rect(t)
% h(t) = rect(t - 1)

x = rectf(t);
h = rectf(t-1);
y = conv(x,h)*dt;

figure(4)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 4: x(t) = rect(t)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = rect(t-1)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 5 =========================
% x(t) = 3·tri((t + 2)/2)
% h(t) = 2·rect((t - 1)/4)

x = 3*trif((t+2)/2);
h = 2*rectf((t-1)/4);
y = conv(x,h)*dt;

figure(5)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 5: x(t) = 3·tri((t+2)/2)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = 2·rect((t-1)/4)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 6 =========================
% x(t) = rect(t/2)
% h(t) = tri((t - 3)/2)

x = rectf(t/2);
h = trif((t-3)/2);
y = conv(x,h)*dt;

figure(6)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 6: x(t) = rect(t/2)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = tri((t-3)/2)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 7 =========================
% x(t) = 2·tri((t - 1)/2)
% h(t) = 3·rect(t/3)

x = 2*trif((t-1)/2);
h = 3*rectf(t/3);
y = conv(x,h)*dt;

figure(7)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 7: x(t) = 2·tri((t-1)/2)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = 3·rect(t/3)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 8 =========================
% x(t) = 5·rect((t + 1)/4)
% h(t) = tri(t/2)

x = 5*rectf((t+1)/4);
h = trif(t/2);
y = conv(x,h)*dt;

figure(8)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 8: x(t) = 5·rect((t+1)/4)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = tri(t/2)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 9 =========================
% x(t) = tri(t/2)
% h(t) = 2·tri((t - 4)/3)

x = trif(t/2);
h = 2*trif((t-4)/3);
y = conv(x,h)*dt;

figure(9)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 9: x(t) = tri(t/2)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = 2·tri((t-4)/3)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ===================== EJERCICIO 10 ========================
% x(t) = 4·rect((t - 2)/2)
% h(t) = rect((t + 1)/2)

x = 4*rectf((t-2)/2);
h = rectf((t+1)/2);
y = conv(x,h)*dt;

figure(10)
subplot(3,1,1);
plot(t,x,'LineWidth',1.5); grid on;
title('Ejercicio 10: x(t) = 4·rect((t-2)/2)');
xlabel('t'); ylabel('x(t)');

subplot(3,1,2);
plot(t,h,'LineWidth',1.5); grid on;
title('h(t) = rect((t+1)/2)');
xlabel('t'); ylabel('h(t)');

subplot(3,1,3);
plot(t_conv,y,'LineWidth',1.5); grid on;
title('y(t) = x(t) * h(t)');
xlabel('t'); ylabel('y(t)');


%% ======= FUNCIONES AUXILIARES: rect y tri CONTINUAS ========
function y = rectf(u)
    % rect(u) = 1 para |u| <= 1/2, 0 en otro caso
    y = double(abs(u) <= 0.5);
end

function y = trif(u)
    % tri(u) = (1 - |u|) para |u| <= 1, 0 en otro caso
    y = (1 - abs(u)) .* (abs(u) <= 1);
end
