function [R] = euler_to_rotation(psi, theta, phi)
% EULER_TO_ROTATION Converts Euler angles to rotation matrix (Z-X-Z convention)
%
% Inputs:
%   psi   - First rotation about Z-axis (radians)
%   theta - Second rotation about X-axis (radians)
%   phi   - Third rotation about Z-axis (radians)
%
% Outputs:
%   R - 3×3 rotation matrix
%
% Convention: R = Rz(psi) * Rx(theta) * Rz(phi)

R_phi = [cos(phi) -sin(phi) 0;
         sin(phi) cos(phi) 0;
         0 0 1];

R_theta = [1 0 0;
           0 cos(theta) -sin(theta);
           0 sin(theta) cos(theta)];

R_psi = [cos(psi) -sin(psi) 0;
         sin(psi) cos(psi) 0;
         0 0 1];

R = R_psi * R_theta * R_phi;

end
