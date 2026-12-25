function resultado = simular_modelo_ej7(mdl, variables, tiempoFinal)
%SIMULAR_MODELO_EJ7 Ejecuta un caso y devuelve qd, q y el error.
%
% resultado.t
% resultado.qd
% resultado.q
% resultado.error
% resultado.simOut

valores = valores_por_defecto();

campos = fieldnames(variables);
for k = 1:numel(campos)
    valores.(campos{k}) = variables.(campos{k});
end

entrada = Simulink.SimulationInput(mdl);

campos = fieldnames(valores);
for k = 1:numel(campos)
    entrada = entrada.setVariable(campos{k}, valores.(campos{k}));
end

entrada = entrada.setModelParameter( ...
    'StopTime', num2str(tiempoFinal, '%.15g'), ...
    'ReturnWorkspaceOutputs', 'on');

simOut = sim(entrada);

[tQd, qd] = extraer_senal_ej7(simOut, 'qd_out');
[tQ, q] = extraer_senal_ej7(simOut, 'q_out');

tQd = tQd(:);
qd = qd(:);
tQ = tQ(:);
q = q(:);

if numel(tQd) ~= numel(tQ) || any(abs(tQd - tQ) > 1e-10)
    qd = interp1(tQd, qd, tQ, 'linear', 'extrap');
    t = tQ;
else
    t = tQ;
end

resultado = struct();
resultado.t = t;
resultado.qd = qd;
resultado.q = q;
resultado.error = qd - q;
resultado.simOut = simOut;
resultado.variables = valores;
end

function valores = valores_por_defecto()
valores = struct();

valores.J = 1;
valores.B = 10;
valores.K = 1;

valores.nR = 1e-15;
valores.TsRuido = 0.01;

valores.Kp = 1;
valores.Ki = 0;
valores.Kd = 0.2;

valores.actF1 = 0;
valores.actPID = 0;
valores.actF2 = 0;

valores.Tp = 0;

valores.tStep = 1;
valores.Aacc = 1;

valores.qStepTime = 1;
valores.qRef = 1;
valores.vRamp = 1;

valores.A_sin = 1;
valores.w_sin = 1;
end
