function [R] = rpy_to_rotation(roll, pitch, yaw)
% RPY_TO_ROTATION Converts Roll-Pitch-Yaw angles to rotation matrix
%
% Inputs:
%   roll  - Rotation about X-axis (radians)
%   pitch - Rotation about Y-axis (radians)
%   yaw   - Rotation about Z-axis (radians)
%
% Outputs:
%   R - 3×3 rotation matrix
%
% Convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)

R_roll = [1 0 0;
          0 cos(roll) -sin(roll);
          0 sin(roll) cos(roll)];

R_pitch = [cos(pitch) 0 sin(pitch);
           0 1 0;
           -sin(pitch) 0 cos(pitch)];

R_yaw = [cos(yaw) -sin(yaw) 0;
         sin(yaw) cos(yaw) 0;
         0 0 1];

R = R_yaw * R_pitch * R_roll;

end
