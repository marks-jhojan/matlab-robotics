% --- Script para Problema 2.12 ---
% (a, b, c) usan conv
% (e) usa la recursividad (función 'filter')

clear;
clc;
close all;

% Definir un rango de 'n' suficientemente largo para ver la respuesta
n = 0:60;
N = length(n);

% --- Señal h[n] (Respuesta al impulso) ---
h = 0.3 * (0.7).^n;

% --- Incisos (a), (b), (c) ---
% (a) x[n] = u[n]
x_a = ones(size(n));
y_a_conv = conv(h, x_a);
y_a_conv = y_a_conv(1:N); % Truncar al rango de n

% (b) x[n] = sen(n*pi/8)u[n]
x_b = sin(n * pi / 8);
y_b_conv = conv(h, x_b);
y_b_conv = y_b_conv(1:N); % Truncar al rango de n

% (c) x[n] = u[n] + sen(n*pi/8)u[n]
x_c = x_a + x_b;
y_c_conv = conv(h, x_c);
y_c_conv = y_c_conv(1:N); % Truncar al rango de n

% --- Graficación (a), (b), (c) ---
figure;
subplot(3, 1, 1);
stem(n, y_a_conv, 'filled');
title('2.12 (a): Respuesta a u[n] (usando conv)');
xlabel('n'); ylabel('y_a[n]'); grid on;

subplot(3, 1, 2);
stem(n, y_b_conv, 'filled', 'r');
title('2.12 (b): Respuesta a sen(n\pi/8)u[n] (usando conv)');
xlabel('n'); ylabel('y_b[n]'); grid on;

subplot(3, 1, 3);
stem(n, y_c_conv, 'filled', 'g');
title('2.12 (c): Respuesta a u[n] + sen(n\pi/8)u[n] (usando conv)');
xlabel('n'); ylabel('y_c[n]'); grid on;

% --- Inciso (e) ---
% Usar la ecuación y[n] = 0.7y[n-1] + 0.3x[n]
% y[n] - 0.7y[n-1] = 0.3x[n]
%
% La función 'filter' de MATLAB implementa esta recursividad.
% filter(B, A, x)
% A = coeficientes de 'y' -> [1, -0.7]
% B = coeficientes de 'x' -> [0.3]

A = [1, -0.7];
B = [0.3];
x_e = x_a; % La entrada es x[n] = u[n]

y_e_recur = filter(B, A, x_e);

% --- Comparación (a) vs (e) ---
figure;
hold on;
stem(n, y_a_conv, 'b', 'DisplayName', 'Respuesta (a) [conv]');
plot(n, y_e_recur, 'r-o', 'LineWidth', 1.5, 'DisplayName', 'Respuesta (e) [recur/filter]');
title('2.12 (a) vs (e): Comparación de Métodos');
xlabel('n');
ylabel('y[n]');
legend;
grid on;
hold off;

% --- Explicación de la diferencia ---
% Las gráficas (a) y (e) no son idénticas al principio. ¿Por qué?
%
% 1. 'conv(h, x)' (Método a):
%    Calcula la convolución de x[n] con una *versión truncada* de h[n] 
%    (nuestro vector 'h' de 61 puntos). Esto es una aproximación, ya que
%    el verdadero h[n] es infinito.
%
% 2. 'filter(B, A, x)' (Método e):
%    Calcula la respuesta usando la ecuación diferencial *exacta*.
%    Esta es la respuesta *verdadera* del sistema IIR (Respuesta
%    Infinita al Impulso).
%
% La respuesta de 'filter' es la correcta. La respuesta de 'conv' se
% aproximará más a la de 'filter' si aumentamos N (la longitud de 'h').