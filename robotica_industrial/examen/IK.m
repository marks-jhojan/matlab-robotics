function [q_up, q_down] = IK(px, py, pz, L1, L2, L3)
% IK  Cinemática inversa de un robot 3R.
%
%   [q_up, q_down] = IK(px, py, pz, L1, L2, L3)
%
%   q_up   : solución codo arriba  [q1;q2;q3] (rad)
%   q_down : solución codo abajo   [q1;q2;q3] (rad)

    % q1 (base)
    q1 = atan2(py, px);

    % Reducción al plano
    r    = sqrt(px^2 + py^2);
    D_sq = r^2 + (pz - L1)^2;
    D    = sqrt(D_sq);

    % q3 (codo)
    cos_q3 = (D_sq - L2^2 - L3^2) / (2*L2*L3);
    if abs(cos_q3) > 1
        error('Punto (%.2f, %.2f, %.2f) fuera del alcance.', px, py, pz);
    end
    q3_up   = acos(cos_q3);
    q3_down = -q3_up;

    % q2 (hombro)
    beta  = atan2(pz - L1, r);
    alpha = acos((L2^2 + D_sq - L3^2) / (2*L2*D));

    q2_up   = beta - alpha;
    q2_down = beta + alpha;

    q_up   = [q1; q2_down; q3_down];
    q_down = [q1; q2_up;   q3_up  ];
end
