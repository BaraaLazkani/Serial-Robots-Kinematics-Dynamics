function [joint_torques] = compute_static_torques(Fx, Fy, Fz, Mx, My, Mz, th1, th2, th3, th4, th5, th6)
% COMPUTE_STATIC_TORQUES Computes required joint torques for static equilibrium
%
% Uses the Jacobian transpose method to map end-effector forces/moments
% to joint torques required for static balance.
%
% Inputs:
%   Fx, Fy, Fz - Forces at end-effector (N)
%   Mx, My, Mz - Moments at end-effector (N·m)
%   th1-th6    - Current joint angles (radians)
%
% Outputs:
%   joint_torques - 6×1 vector of required joint torques (N·m)
%
% Theory:
%   At static equilibrium: τ = J^T * F
%   where:
%     τ = joint torques
%     J = Jacobian matrix
%     F = [Fx; Fy; Fz; Mx; My; Mz] = end-effector wrench
%
% Note: This assumes quasi-static conditions (no acceleration)

% Compute Jacobian at current configuration
J = compute_jacobian(th1, th2, th3, th4, th5, th6);

% End-effector wrench (force and moment vector)
wrench = [Fx; Fy; Fz; Mx; My; Mz];

% Compute required joint torques using transpose
joint_torques = double(J' * wrench);

end
