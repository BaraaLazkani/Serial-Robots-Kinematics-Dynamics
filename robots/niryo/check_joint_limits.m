function [solutions_with_validity] = check_joint_limits(solutions)
% CHECK_JOINT_LIMITS Validates inverse kinematics solutions against Niryo joint limits
%
% Inputs:
%   solutions - n×7 matrix where each row is a potential joint configuration
%               [theta1, theta2, theta3, theta4, theta5, theta6, validity_flag]
%
% Outputs:
%   solutions_with_validity - Same matrix with last column updated:
%                             1 = valid (within joint limits)
%                             0 = invalid (outside joint limits)
%
% Niryo Robot Joint Limits (from manufacturer specifications):
%   Joint 1: -175° to +175°
%   Joint 2: -90°  to +36.7°
%   Joint 3: -80°  to +90°
%   Joint 4: -175° to +175°
%   Joint 5: -100° to +110°
%   Joint 6: -147.5° to +147.5°

% Joint limits in radians
limits = struct();
limits.j1_max = deg2rad(175);
limits.j1_min = deg2rad(-175);
limits.j2_max = deg2rad(36.7);
limits.j2_min = deg2rad(-90);
limits.j3_max = deg2rad(90);
limits.j3_min = deg2rad(-80);
limits.j4_max = deg2rad(175);
limits.j4_min = deg2rad(-175);
limits.j5_max = deg2rad(110);
limits.j5_min = deg2rad(-100);
limits.j6_max = deg2rad(147.5);
limits.j6_min = deg2rad(-147.5);

% Check each solution
for i = 1:size(solutions, 1)
    % Check all joints are within limits
    c1 = solutions(i,1) <= limits.j1_max && solutions(i,1) >= limits.j1_min;
    c2 = solutions(i,2) <= limits.j2_max && solutions(i,2) >= limits.j2_min;
    c3 = solutions(i,3) <= limits.j3_max && solutions(i,3) >= limits.j3_min;
    c4 = solutions(i,4) <= limits.j4_max && solutions(i,4) >= limits.j4_min;
    c5 = solutions(i,5) <= limits.j5_max && solutions(i,5) >= limits.j5_min;
    c6 = solutions(i,6) <= limits.j6_max && solutions(i,6) >= limits.j6_min;

    % Set validity flag
    if (c1 && c2 && c3 && c4 && c5 && c6)
        solutions(i, end) = 1;  % Valid
    else
        solutions(i, end) = 0;  % Invalid
    end
end

solutions_with_validity = solutions;

end
