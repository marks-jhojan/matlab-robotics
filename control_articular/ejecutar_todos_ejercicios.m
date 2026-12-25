function ejecutar_todos_ejercicios()
%EJECUTAR_TODOS_EJERCICIOS Ejecuta del Ejercicio 7.1 al 7.5.

fprintf('\n==============================================\n');
fprintf(' EJECUCION COMPLETA DE LOS EJERCICIOS 7.1-7.5\n');
fprintf('==============================================\n\n');

ejecutar_ejercicio_71();
ejecutar_ejercicio_72();
ejecutar_ejercicio_73();
ejecutar_ejercicio_74();
ejecutar_ejercicio_75();

[~, ~, raiz] = obtener_modelo_ej7();
fprintf('\nTodos los ejercicios fueron ejecutados.\n');
fprintf('Resultados guardados en:\n%s\n', fullfile(raiz, 'resultados'));
end
