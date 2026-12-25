PAQUETE DE SCRIPTS — EJERCICIOS 7.1 A 7.5
================================================

REQUISITOS
----------
1. MATLAB con Simulink.
2. El modelo debe tener la estructura compacta desarrollada.
3. Copie el archivo:
      control_monoarticular_ej71_libro.slx
   dentro de la misma carpeta que estos scripts.

BLOQUES QUE DEBE CONSERVAR EL MODELO
------------------------------------
Nivel principal:
- Trayectoria_Parabolica
- F1
- PID
- F2
- Motor
- Articulacion
- Integrador_q
- Guardar_qd
- Guardar_q

Dentro de Trayectoria_Parabolica:
- Ad
- Int_Ad_Vd
- Int_Vd_qd
- Ad_out
- Vd_out
- qd_out

EJECUCION COMPLETA
------------------
En MATLAB, abra esta carpeta y ejecute:

    ejecutar_todos_ejercicios

EJECUCION INDIVIDUAL
--------------------
    ejecutar_ejercicio_71
    ejecutar_ejercicio_72
    ejecutar_ejercicio_73
    ejecutar_ejercicio_74
    ejecutar_ejercicio_75

CARPETAS GENERADAS
------------------
resultados/
  Ejercicio_7_1/
  Ejercicio_7_2/
  Ejercicio_7_3/
  Ejercicio_7_4/
  Ejercicio_7_5/

Cada carpeta contiene:
- Graficas PNG.
- Datos MAT.
- Resumen TXT.
- Archivos CSV cuando corresponde.

IMPORTANTE
----------
Los scripts cambian temporalmente el generador de trayectoria para producir:
- Escalon de aceleracion en el Ejercicio 7.2.
- Escalon de posicion en los Ejercicios 7.3, 7.4 y 7.5.

Al terminar, restauran la trayectoria de escalon en aceleracion.
El modelo .slx no se guarda automaticamente, por lo que su apariencia original
no se modifica en el archivo.
