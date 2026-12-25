% === EJERCICIO 2.12 ===
clear; clc; close all;

N = 40; n = 0:N;
u = ones(size(n));

h = 0.3*(0.7).^n .* u;

% --- (a) ---
x_a = u;
y_a = conv(x_a, h);
n_a = 0:length(y_a)-1;

figure;
subplot(3,1,1);
stem(n_a, y_a, 'filled');
title('(a) Respuesta para x[n] = u[n]');
xlabel('n'); ylabel('y[n]');

% --- (b) ---
x_b = sin((pi*n)/8).*u;
y_b = conv(x_b, h);
n_b = 0:length(y_b)-1;

subplot(3,1,2);
stem(n_b, y_b, 'filled');
title('(b) Respuesta para x[n] = sin(nπ/8)u[n]');
xlabel('n'); ylabel('y[n]');

% --- (c) ---
x_c = x_a + x_b;
y_c = conv(x_c, h);
n_c = 0:length(y_c)-1;

subplot(3,1,3);
stem(n_c, y_c, 'filled');
title('(c) Respuesta para x[n] = u[n] + sin(nπ/8)u[n]');
xlabel('n'); ylabel('y[n]');

% --- (d) ---
disp('Ecuación de diferencia: y[n] = 0.7y[n-1] + 0.3x[n]');

% --- (e) Recurrencia ---
x = x_a;   
y_recur = zeros(size(x));
for i = 2:length(x)
    y_recur(i) = 0.7*y_recur(i-1) + 0.3*x(i);
end

figure;
stem(n, y_recur, 'filled');
title('(e) Respuesta por recurrencia para x[n] = u[n]');
xlabel('n'); ylabel('y[n]');
grid on;

% Comparación con conv()
figure;
stem(n_a(1:length(y_recur)), y_a(1:length(y_recur)), 'filled');
hold on;
stem(n, y_recur, 'r--');
title('Comparación: conv() vs recurrencia');
xlabel('n'); ylabel('y[n]');
legend('conv()','recurrencia');
grid on;
