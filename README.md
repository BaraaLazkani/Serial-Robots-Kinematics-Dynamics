# MATLAB Serial Robot Kinematics Toolbox

A comprehensive MATLAB toolbox for serial manipulator kinematics and dynamics analysis. Provides forward/inverse kinematics, velocity analysis, and Jacobian computation for various robot configurations.

## Features

- **Forward Kinematics**: DH parameter-based transformation computation
- **Inverse Kinematics**: Analytical solutions for multiple robot configurations
- **Jacobian Analysis**: Velocity mapping and singularity detection
- **Velocity Kinematics**: Forward and inverse velocity computation
- **Static Force Analysis**: Jacobian transpose method for torque computation
- **Orientation Utilities**: Euler angles, Roll-Pitch-Yaw conversions
- **Multiple Robot Support**: Niryo, SCARA, RPPRRR, Mitsubishi, and custom configurations

## Supported Robots

### Niryo Robot (6-DOF: 6R)
Complete implementation including:
- Analytical inverse kinematics with 8 solutions
- Joint limit validation
- Jacobian computation
- Wrist decoupling for velocity control
- Static force/torque analysis

### SCARA Robot (4-DOF: RRPR)
- 2 revolute joints (horizontal plane)
- 1 prismatic joint (vertical)
- 1 revolute joint (orientation)
- Analytical inverse kinematics

### RPPRRR Robot (6-DOF: 1R + 2P + 3R)
- 1 revolute joint (base rotation)
- 2 prismatic joints (positioning)
- 3 revolute joints (spherical wrist)
- Analytical inverse kinematics with wrist decoupling

### Mitsubishi Robot
Example implementation for 6-DOF industrial robot

## Project Structure

```
.
├── core/
│   ├── kinematics/          # Core kinematics algorithms
│   │   └── forward_kinematics.m
│   ├── velocity/            # Velocity analysis
│   │   ├── forward_velocity.m
│   │   ├── inverse_velocity_paul.m
│   │   └── inverse_velocity_pseudoinverse.m
│   ├── orientation/         # Orientation utilities
│   │   ├── euler_to_rotation.m
│   │   ├── rpy_to_rotation.m
│   │   └── extract_orientation.m
│   └── dynamics/            # Static and dynamic analysis
│       └── static_force_analysis.m
│
├── robots/
│   ├── niryo/              # Niryo robot (6R)
│   │   ├── inverse_kinematics.m
│   │   ├── compute_jacobian.m
│   │   ├── check_joint_limits.m
│   │   └── compute_static_torques.m
│   ├── scara/              # SCARA robot (RRPR)
│   │   └── inverse_kinematics.m
│   ├── rpprrr/             # RPPRRR robot (1R+2P+3R)
│   │   ├── forward_kinematics.m
│   │   └── inverse_kinematics.m
│   └── mitsubishi/         # Mitsubishi examples
│       └── forward_kinematics_example.m
│
├── examples/               # Usage examples
│   └── niryo_complete_example.m
│
├── CLAUDE.md              # AI assistant guidance
└── README.md              # This file
```

## Getting Started

### Prerequisites

- MATLAB (tested with R2020b and later)
- Symbolic Math Toolbox

### Quick Start

1. Clone or download this repository
2. Open MATLAB and navigate to the project directory
3. Run an example:

```matlab
cd examples
niryo_complete_example
```

## Usage Examples

### Forward Kinematics

```matlab
% Define DH parameters [a, alpha, d, theta]
DH = [0, pi/2, 100, theta1;
      200, 0, 0, theta2;
      150, 0, 0, theta3];

% Compute transformations
[T] = forward_kinematics(DH);
T_end_effector = T(:,:,end);
```

### Inverse Kinematics (Niryo)

```matlab
% Add required paths
addpath('robots/niryo');
addpath('core/kinematics');
addpath('core/orientation');

% Desired end-effector pose
x = 300; y = 100; z = 250;  % Position (mm)
psi = 0; theta = pi/4; phi = 0;  % Orientation (radians)

% Solve inverse kinematics
solutions = inverse_kinematics(x, y, z, psi, theta, phi);

% Find valid solutions
valid_solutions = solutions(solutions(:,7) == 1, :);
```

### Jacobian Computation

```matlab
% Compute Jacobian at current configuration
J = compute_jacobian(th1, th2, th3, th4, th5, th6);

% Check for singularities
if abs(det(J)) < 1e-3
    disp('Near singularity!');
end
```

### Velocity Control

```matlab
% Desired end-effector velocity
desired_vel = [10; 0; 5; 0; 0; 0.1];  % [vx; vy; vz; wx; wy; wz]

% Compute required joint velocities
joint_vel = inverse_velocity_paul(desired_vel, th1, th2, th3, th4, th5, th6);
```

### Static Force Analysis

```matlab
% End-effector forces and moments
Fx = 10; Fy = 0; Fz = -50;  % Forces (N)
Mx = 0; My = 5; Mz = 0;      % Moments (N·m)

% Compute required joint torques for static equilibrium
torques = compute_static_torques(Fx, Fy, Fz, Mx, My, Mz, th1, th2, th3, th4, th5, th6);
```

## DH Parameter Convention

This toolbox uses the **modified Denavit-Hartenberg** convention:

| Parameter | Description |
|-----------|-------------|
| `a`       | Link length (distance along x_i) |
| `alpha`   | Link twist (rotation about x_i) |
| `d`       | Link offset (distance along z_{i-1}) |
| `theta`   | Joint angle (rotation about z_{i-1}) |

## Key Algorithms

### Inverse Kinematics
- Uses **wrist decoupling** for 6-DOF robots
- Separates position (first 3 joints) from orientation (last 3 joints)
- Returns multiple solutions accounting for different joint configurations

### Velocity Kinematics
- **Paul's Method**: Decouples arm and wrist velocities using 3×3 Jacobians
- **Pseudoinverse Method**: Moore-Penrose pseudoinverse for redundant/non-square systems

### Jacobian Computation
- Geometric approach: J_i = [z_{i-1} × (O_E - O_{i-1}); z_{i-1}]
- Automatic singularity detection

## Robot Specifications

### Niryo Robot
- **DOF**: 6 (all revolute)
- **Link lengths** (mm): L1=183, L2=210, L3=30, L4=221.5, L5=23.7, L6=5.5
- **Joint limits**: See `robots/niryo/check_joint_limits.m`

### SCARA Robot
- **DOF**: 4 (3R + 1P)
- **Workspace**: Cylindrical
- **Applications**: Assembly, pick-and-place

## Contributing

Feel free to submit issues, fork the repository, and create pull requests for any improvements.

## License

This project is licensed under a custom Academic and Research Use License.

**Key Terms:**
- ✅ Free for academic, educational, and research purposes
- ✅ Must cite this repository in publications
- ❌ Commercial use prohibited without permission
- ✅ Modifications allowed (must retain attribution)

**Citation:**
```
Lazkani, B. (2024). MATLAB Serial Robot Kinematics Toolbox.
GitHub repository: https://github.com/BaraaLazkani/matlab-robot-kinematics
```

For commercial licensing, contact: lazkani.baraa.official@gmail.com

See [LICENSE](LICENSE) for full terms.

## References

- Denavit, J., & Hartenberg, R. S. (1955). "A kinematic notation for lower-pair mechanisms"
- Paul, R. P. (1981). "Robot Manipulators: Mathematics, Programming, and Control"
- Craig, J. J. (2005). "Introduction to Robotics: Mechanics and Control"
