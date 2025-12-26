function [V, J] = forward_velocity(joint_angles, joint_velocities, jacobian_func)
% FORWARD_VELOCITY Computes end-effector velocity from joint velocities
%
% Inputs:
%   joint_angles     - Current joint angles (radians)
%   joint_velocities - Joint velocities (radians/s or m/s)
%   jacobian_func    - Function handle to compute Jacobian
%
% Outputs:
%   V - 6×1 end-effector velocity vector [vx; vy; vz; wx; wy; wz]
%   J - 6×n Jacobian matrix
%
% Note: This is a template. Implement robot-specific version.

% TODO: Implement forward velocity kinematics
% V = J * joint_velocities
% where J is computed using the jacobian_func

error('forward_velocity: Not yet implemented. Use robot-specific implementation.');

end
