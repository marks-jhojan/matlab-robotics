function JointPositions = FK(q, L1, L2, L3)
% FK  Cinemática directa de un robot 3R.
%
% JointPositions = FK(q, L1, L2, L3)
%   q : [q1 q2 q3] en radianes
%   Li: longitudes de los eslabones
%
%   JointPositions (4x3):
%       fila 1 -> P0 (base)
%       fila 2 -> P1 (fin L1)
%       fila 3 -> P2 (codo)
%       fila 4 -> P3 (efector)

    q = q(:);
    q1 = q(1);
    q2 = q(2);
    q3 = q(3);

    % P0
    P0 = [0 0 0];

    % P1 (fin de L1, vertical)
    P1 = [0 0 L1];

    % P2 (codo)
    r_L2 = L2 * cos(q2);
    P2_x = r_L2 * cos(q1);
    P2_y = r_L2 * sin(q1);
    P2_z = L1 + L2 * sin(q2);
    P2 = [P2_x P2_y P2_z];

    % P3 (efector)
    r_L3 = L3 * cos(q2 + q3);
    h_L3 = L3 * sin(q2 + q3);
    P3_x = (r_L2 + r_L3) * cos(q1);
    P3_y = (r_L2 + r_L3) * sin(q1);
    P3_z = P2_z + h_L3;
    P3 = [P3_x P3_y P3_z];

    JointPositions = [P0; P1; P2; P3];
end
