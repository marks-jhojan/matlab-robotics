% === EJERCICIO 2.9 ===
clear; clc; close all;

n = 0:20;
u = ones(size(n));

% --- (a) ---
v1 = 2.^n .* u;
x1 = u;
y1 = conv(x1, v1);
n1 = 0:length(y1)-1;

% --- (b) ---
v2 = (0.25).^n .* u;
x2 = u;
y2 = conv(x2, v2);
n2 = 0:length(y2)-1;

% --- (c) ---
v3 = 2.^n .* u;
x3 = (0.5).^n .* u;
y3 = conv(x3, v3);
n3 = 0:length(y3)-1;

% --- Graficas ---
figure;
subplot(3,1,1);
stem(n1, y1, 'filled');
title('(a) y[n] = (2^{n+1}-1)u[n]');
xlabel('n'); ylabel('y[n]');

subplot(3,1,2);
stem(n2, y2, 'filled');
title('(b) y[n] = (4/3)(1-(0.25)^{n+1})u[n]');
xlabel('n'); ylabel('y[n]');

subplot(3,1,3);
stem(n3, y3, 'filled');
title('(c) y[n] = ((0.5)^n(4^{n+1}-1)/3)u[n]');
xlabel('n'); ylabel('y[n]');
