function [euler_valid, rpy_valid, roll, pitch, yaw, phi, theta, psi] = extract_orientation(T)
% EXTRACT_ORIENTATION Extracts orientation angles from homogeneous transformation matrix
%
% Inputs:
%   T - 4×4 homogeneous transformation matrix
%
% Outputs:
%   euler_valid - 'true' if Euler angles can be extracted, 'false' if gimbal lock
%   rpy_valid   - 'true' if RPY angles can be extracted, 'false' if gimbal lock
%   roll, pitch, yaw - Roll-Pitch-Yaw angles (radians), NaN if gimbal lock
%   phi, theta, psi  - Euler angles (Z-X-Z convention, radians), NaN if gimbal lock
%
% Note: Returns 'false' strings and NaN values when gimbal lock occurs

% Initialize outputs
roll = NaN;
pitch = NaN;
yaw = NaN;
phi = NaN;
theta = NaN;
psi = NaN;

% Extract Euler angles (Z-X-Z convention)
if abs(T(3,3) - 1) < 1e-10  % Gimbal lock check
    euler_valid = 'false';
else
    euler_valid = 'true';
    theta = acos(T(3,3));
    psi = atan2(T(1,3)/sin(theta), -T(2,3)/sin(theta));
    phi = atan2(T(3,1)/sin(theta), T(3,2)/sin(theta));
end

% Extract Roll-Pitch-Yaw angles
if abs(abs(T(3,1)) - 1) < 1e-10  % Gimbal lock check
    rpy_valid = 'false';
else
    rpy_valid = 'true';
    roll = asin(-T(3,1));
    pitch = atan2(T(2,1)/cos(roll), T(1,1)/cos(roll));
    yaw = atan2(T(3,2)/cos(roll), T(3,3)/cos(roll));
end

end
