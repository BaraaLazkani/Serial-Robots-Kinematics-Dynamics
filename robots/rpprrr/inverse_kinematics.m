function [solutions] = inverse_kinematics(x_e, y_e, z_e, psi, theta, phi)
% INVERSE_KINEMATICS Analytical inverse kinematics for RPPRRR robot
%
% RPPRRR Configuration: 1R + 2P + 3R
%   - Joint 1: Revolute (base rotation)
%   - Joints 2-3: Prismatic (radial and vertical positioning)
%   - Joints 4-6: Revolute (wrist orientation - spherical wrist)
%
% Inputs:
%   x_e, y_e, z_e - Desired end-effector position
%   psi, theta, phi - Desired orientation as Euler angles Z-X-Z (radians)
%
% Outputs:
%   solutions - 2×6 matrix [theta1, d2, d3, theta4, theta5, theta6]
%               Two solutions due to theta5 sign ambiguity
%
% Algorithm:
%   1. Decouple wrist position from orientation
%   2. Solve for position joints (theta1, d2, d3) geometrically
%   3. Solve for orientation joints (theta4, theta5, theta6) analytically

syms theta1 dis2 dis3 theta4 theta5 theta6

% Robot link lengths
L1 = 100;
L6 = 250;

% Build desired end-effector transformation matrix
T0E = zeros(4, 4);
addpath('../../core/orientation');
T0E(1:3, 1:3) = euler_to_rotation(psi, theta, phi);
T0E(4, 4) = 1;
T0E(1, 4) = x_e;
T0E(2, 4) = y_e;
T0E(3, 4) = z_e;

% DH parameters
DH = [0,  0,     L1,   theta1;
      0, -pi/2, dis2,  0;
      0,  0,    dis3,  0;
      0,  pi/2, 0,     theta4;
      0, -pi/2, 0,     theta5;
      0,  0,    0,     theta6;
      0,  0,    L6,    0];

% Compute forward kinematics symbolically
addpath('../../core/kinematics');
[T] = forward_kinematics(DH);
n = size(T, 3);

% Transformation from wrist to end-effector
T_w3_E = T(:,:,n-1);
T0_w3 = T0E * inv(T_w3_E);

% Solve for prismatic joint d2 (vertical positioning)
d2 = -L1 + T0_w3(3, 4);

% Solve for revolute joint theta1 (base rotation)
th11 = atan2(-T0_w3(1,4), T0_w3(2,4));

% Solve for prismatic joint d3 (radial positioning)
if abs(th11) < 1e-10  % th11 ≈ 0
    d3 = T0_w3(2,4) / cos(th11);
else
    d3 = -T0_w3(1,4) / sin(th11);
end

% Compute transformation to wrist point
T0_w0 = simplify(T(:,:,1) * T(:,:,2) * T(:,:,3));

% Substitute position joint values
variables = {theta1, dis2, dis3};
values = {th11, d2, d3};
T0_w0_n = subs(T0_w0, variables, values);

% Compute wrist orientation transformation
T_w0_w3 = inv(T0_w0_n) * T0_w3;

% Solve for wrist orientation angles (2 solutions due to theta5)
% Solution 1
th51 = acos(T_w0_w3(3,3));
th41 = atan2(-T_w0_w3(2,3)/sin(th51), -T_w0_w3(1,3)/sin(th51));
th61 = atan2(-T_w0_w3(3,2)/sin(th51), T_w0_w3(3,1)/sin(th51));

% Solution 2
th52 = -th51;
th42 = atan2(-T_w0_w3(2,3)/sin(th52), -T_w0_w3(1,3)/sin(th52));
th62 = atan2(-T_w0_w3(3,2)/sin(th52), T_w0_w3(3,1)/sin(th52));

% Compile solutions
solutions = [th11, d2, d3, th41, th51, th61;
             th11, d2, d3, th42, th52, th62];

solutions = double(solutions);

end
