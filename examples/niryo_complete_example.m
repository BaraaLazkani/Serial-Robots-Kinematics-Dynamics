% NIRYO_COMPLETE_EXAMPLE Complete workflow demonstration for Niryo robot
%
% This example demonstrates:
%   1. Forward kinematics - joint angles to end-effector pose
%   2. Inverse kinematics - end-effector pose to joint angles
%   3. Jacobian computation and singularity checking
%   4. Inverse velocity kinematics
%
% Expected workflow for robot control:
%   Joint angles -> FK -> End-effector pose (for visualization)
%   Desired pose -> IK -> Joint angles (for motion planning)
%   Desired velocity -> IVM -> Joint velocities (for velocity control)

clc
clear

disp('=== Niryo Robot Kinematics Example ===');
disp(' ');

%% Part 1: Forward Kinematics
disp('--- Part 1: Forward Kinematics ---');

% Define initial joint configuration (radians)
th1 = 0;
th2 = deg2rad(20);
th3 = deg2rad(30);
th4 = 0;
th5 = deg2rad(45);
th6 = 0;

disp('Initial joint angles (degrees):');
fprintf('theta1 = %.2f, theta2 = %.2f, theta3 = %.2f\n', ...
    rad2deg(th1), rad2deg(th2), rad2deg(th3));
fprintf('theta4 = %.2f, theta5 = %.2f, theta6 = %.2f\n', ...
    rad2deg(th4), rad2deg(th5), rad2deg(th6));

% NOTE: To compute FK, you would use the forward_kinematics function
% with Niryo's DH parameters. For brevity, we'll use a target pose directly.

% Target end-effector pose for inverse kinematics
x_target = 300;    % mm
y_target = 100;    % mm
z_target = 250;    % mm
psi_target = 0;    % Euler angle (radians)
theta_target = pi/4;
phi_target = 0;

disp(' ');
disp('Target end-effector pose:');
fprintf('Position: x=%.1f, y=%.1f, z=%.1f mm\n', x_target, y_target, z_target);
fprintf('Orientation (Euler): psi=%.3f, theta=%.3f, phi=%.3f rad\n', ...
    psi_target, theta_target, phi_target);

%% Part 2: Inverse Kinematics
disp(' ');
disp('--- Part 2: Inverse Kinematics ---');
disp('Computing joint angles for target pose...');

% Add paths to find functions
addpath('../robots/niryo');
addpath('../core/kinematics');
addpath('../core/orientation');

% Compute inverse kinematics
solutions = inverse_kinematics(x_target, y_target, z_target, ...
                               psi_target, theta_target, phi_target);

disp('Inverse kinematics solutions:');
disp('     theta1    theta2    theta3    theta4    theta5    theta6   valid');
disp(rad2deg(solutions(:, 1:6)));  % Display in degrees
disp('Valid solutions (1=valid, 0=outside joint limits):');
disp(solutions(:, 7)');

% Select first valid solution
valid_idx = find(solutions(:, 7) == 1, 1);
if ~isempty(valid_idx)
    selected_solution = solutions(valid_idx, 1:6);
    fprintf('\nSelected solution #%d (degrees):\n', valid_idx);
    fprintf('theta1=%.2f, theta2=%.2f, theta3=%.2f, theta4=%.2f, theta5=%.2f, theta6=%.2f\n', ...
        rad2deg(selected_solution));
else
    disp('Warning: No valid solution found within joint limits!');
    selected_solution = solutions(1, 1:6);  % Use first solution anyway
end

%% Part 3: Jacobian and Singularity Check
disp(' ');
disp('--- Part 3: Jacobian Computation ---');
disp('Computing Jacobian at selected configuration...');

J = compute_jacobian(selected_solution(1), selected_solution(2), ...
                     selected_solution(3), selected_solution(4), ...
                     selected_solution(5), selected_solution(6));

fprintf('Jacobian determinant: %.6f\n', det(double(J)));
if abs(det(double(J))) < 1e-3
    disp('Warning: Robot is near a singularity!');
end

%% Part 4: Inverse Velocity Kinematics
disp(' ');
disp('--- Part 4: Inverse Velocity Kinematics ---');

% Define desired end-effector velocity
desired_vel = [10; 0; 5; 0; 0; 0.1];  % [vx; vy; vz; wx; wy; wz]

disp('Desired end-effector velocity:');
fprintf('Linear: vx=%.1f, vy=%.1f, vz=%.1f mm/s\n', ...
    desired_vel(1), desired_vel(2), desired_vel(3));
fprintf('Angular: wx=%.3f, wy=%.3f, wz=%.3f rad/s\n', ...
    desired_vel(4), desired_vel(5), desired_vel(6));

% Add velocity path
addpath('../core/velocity');

% Compute required joint velocities
joint_vel = inverse_velocity_paul(desired_vel, ...
                                  selected_solution(1), selected_solution(2), ...
                                  selected_solution(3), selected_solution(4), ...
                                  selected_solution(5), selected_solution(6));

disp('Required joint velocities (rad/s):');
fprintf('theta1_dot=%.4f, theta2_dot=%.4f, theta3_dot=%.4f\n', ...
    double(joint_vel(1)), double(joint_vel(2)), double(joint_vel(3)));
fprintf('theta4_dot=%.4f, theta5_dot=%.4f, theta6_dot=%.4f\n', ...
    double(joint_vel(4)), double(joint_vel(5)), double(joint_vel(6)));

disp(' ');
disp('=== Example Complete ===');
