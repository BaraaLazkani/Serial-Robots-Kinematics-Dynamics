function [joint_torques] = static_force_analysis(jacobian, forces, moments)
% STATIC_FORCE_ANALYSIS Generic static force to torque mapping
%
% Maps end-effector forces and moments to required joint torques
% using the Jacobian transpose method for any serial manipulator.
%
% Inputs:
%   jacobian - 6×n Jacobian matrix (from robot-specific compute_jacobian)
%   forces   - 3×1 vector of end-effector forces [Fx; Fy; Fz] (N)
%   moments  - 3×1 vector of end-effector moments [Mx; My; Mz] (N·m)
%
% Outputs:
%   joint_torques - n×1 vector of required joint torques (N·m)
%
% Theory:
%   For static equilibrium of a serial manipulator:
%     τ = J^T * F
%   where:
%     τ = joint torques/forces
%     J = Jacobian matrix (relates joint velocities to end-effector velocity)
%     F = end-effector wrench (forces and moments)
%
% Physical Interpretation:
%   - The Jacobian transpose maps end-effector forces to joint torques
%   - This is the dual relationship to velocity mapping (J maps joint
%     velocities to end-effector velocities)
%   - Valid only for static or quasi-static conditions (no dynamics)
%
% Example Usage:
%   J = compute_jacobian(th1, th2, th3, th4, th5, th6);
%   F = [10; 0; -50];  % 10N in x, -50N in z (gravity)
%   M = [0; 0; 0];     % No applied moments
%   tau = static_force_analysis(J, F, M);

% Validate inputs
if size(forces, 1) ~= 3 || size(moments, 1) ~= 3
    error('Forces and moments must be 3×1 vectors');
end

if size(jacobian, 1) ~= 6
    error('Jacobian must have 6 rows (3 linear + 3 angular velocities)');
end

% Combine forces and moments into wrench vector
wrench = [forces; moments];

% Compute joint torques using Jacobian transpose
joint_torques = double(jacobian' * wrench);

% Note on signs:
% - Positive torque values indicate actuator must apply torque in positive
%   joint direction to balance the applied end-effector wrench
% - For prismatic joints, output is force (N) instead of torque (N·m)

end
