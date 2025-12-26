function [joint_velocities] = inverse_velocity_pseudoinverse(desired_velocity, jacobian)
% INVERSE_VELOCITY_PSEUDOINVERSE Computes joint velocities using Moore-Penrose pseudoinverse
%
% This method uses the pseudoinverse of the Jacobian matrix to solve for
% joint velocities. Works for redundant and non-square manipulators.
%
% Inputs:
%   desired_velocity - 6×1 desired end-effector velocity [vx; vy; vz; wx; wy; wz]
%   jacobian        - 6×n Jacobian matrix
%
% Outputs:
%   joint_velocities - n×1 joint velocity vector
%
% Formula: joint_velocities = J^+ * desired_velocity
%          where J^+ = (J' * J)^-1 * J' (Moore-Penrose pseudoinverse)

% Compute pseudoinverse using MATLAB's built-in function
J_pinv = pinv(jacobian);

% Solve for joint velocities
joint_velocities = J_pinv * desired_velocity;

end
