function [T] = forward_kinematics(DH)
% FORWARD_KINEMATICS Computes forward kinematics using Denavit-Hartenberg parameters
%
% Inputs:
%   DH - n×4 matrix of DH parameters [a, alpha, d, theta]
%        where n is the number of joints/transformations
%
% Outputs:
%   T - 4×4×(n+1) array of homogeneous transformation matrices
%       T(:,:,i) = transformation from base to joint i
%       T(:,:,end) = transformation from base to end-effector
%
% DH Convention (Modified):
%   a     - link length (distance along x_i)
%   alpha - link twist (rotation about x_i)
%   d     - link offset (distance along z_{i-1})
%   theta - joint angle (rotation about z_{i-1})

n = size(DH, 1);
T = sym('x', [4, 4, n+1]);

for i = 1:n
    alpha = DH(i, 2);
    a = DH(i, 1);
    d = DH(i, 3);
    theta = DH(i, 4);

    % Build individual transformation matrices
    T_alpha = [1 0 0 0;
               0 cos(alpha) -sin(alpha) 0;
               0 sin(alpha) cos(alpha) 0;
               0 0 0 1];

    T_a = [1 0 0 a;
           0 1 0 0;
           0 0 1 0;
           0 0 0 1];

    T_d = [1 0 0 0;
           0 1 0 0;
           0 0 1 d;
           0 0 0 1];

    T_theta = [cos(theta) -sin(theta) 0 0;
               sin(theta) cos(theta) 0 0;
               0 0 1 0;
               0 0 0 1];

    % Combine transformations: T_i = T_theta * T_d * T_a * T_alpha
    T(:,:,i) = simplify(T_theta * T_d * T_a * T_alpha);
end

% Compute cumulative transformation to end-effector
T0E = eye(4);
for i = 1:n
    T0E = simplify(T0E * T(:,:,i));
end
T(:,:,end) = T0E;

end
