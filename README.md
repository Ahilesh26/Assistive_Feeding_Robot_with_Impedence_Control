Assistive Feeding Robot Simulation
A 4-week academic project implementing a research-grade assistive feeding robot simulation using ROS2 Jazzy, MoveIt2, and Gazebo. This system demonstrates advanced robotics concepts including inverse kinematics, impedance control, real-time visualization, and comprehensive data logging for safety-critical human-robot interaction.

🎯 Project Overview
This project simulates an assistive feeding robot designed to safely help disabled individuals with feeding tasks. The robot uses:

Cartesian-space control with MoveIt2 inverse kinematics
Impedance control for safe physical interaction
Safety monitoring with force limits and workspace boundaries
Comprehensive data logging for research analysis
Real-time visualization with RViz and PlotJuggler
📋 Table of Contents
System Requirements
Installation
Project Structure
Quick Start
Running the Simulation
Data Analysis
Configuration
Troubleshooting
💻 System Requirements
Operating System
Ubuntu 24.04 LTS (required)
ROS2 & Dependencies
ROS2 Jazzy Jalisco
Gazebo Harmonic
MoveIt2
Python 3.12+
Hardware Recommendations
8GB RAM minimum (16GB recommended)
Multi-core processor (4+ cores recommended)
Dedicated GPU (optional but improves Gazebo performance)
🚀 Installation
Step 1: Install ROS2 Jazzy
If you don't have ROS2 Jazzy installed:

bash
# Add ROS2 repository
sudo apt update
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt install curl -y
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | sudo apt-key add -
sudo sh -c 'echo "deb http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2-latest.list'

# Install ROS2 Jazzy
sudo apt update
sudo apt install ros-jazzy-desktop
Step 2: Install Gazebo Harmonic
bash
# Add Gazebo repository
sudo add-apt-repository ppa:openrobotics/gazebo-harmonic
sudo apt update

# Install Gazebo Harmonic
sudo apt install -y gz-harmonic
Step 3: Install MoveIt2 and Robot Packages
bash
# Install MoveIt2
sudo apt install -y ros-jazzy-moveit \
                    ros-jazzy-moveit-resources \
                    ros-jazzy-moveit-visual-tools \
                    ros-jazzy-moveit-servo

# Install UR robot packages
sudo apt install -y ros-jazzy-ur-simulation-gz \
                    ros-jazzy-ur-robot-driver \
                    ros-jazzy-ur-moveit-config

# Install ROS2-Gazebo bridge
sudo apt install -y ros-jazzy-ros-gz-sim \
                    ros-jazzy-ros-gz-bridge

# Install additional tools
sudo apt install -y ros-jazzy-joint-state-publisher-gui \
                    ros-jazzy-xacro \
                    ros-jazzy-plotjuggler-ros
Step 4: Install Python Dependencies
bash
sudo apt install -y python3-pip python3-yaml
pip3 install numpy matplotlib pandas scipy
Step 5: Clone and Build the Project
bash
# Create workspace
mkdir -p ~/feeding_robot_ws/src
cd ~/feeding_robot_ws/src

# Clone the repository
git clone <your-repository-url> feeding_trajectory

# Build the workspace
cd ~/feeding_robot_ws
colcon build --packages-select feeding_trajectory

# Source the workspace
source install/setup.bash
Step 6: Set Up Log Directory
bash
# The log directory will be created automatically on first run
# Or create it manually:
mkdir -p ~/feeding_robot_ws/logs
📁 Project Structure
feeding_trajectory/
├── config/
│   └── robot_config.yaml          # Robot waypoints, impedance, and safety parameters
├── controllers/
│   ├── __init__.py
│   └── moveit_ik_controller.py    # MoveIt2 inverse kinematics interface
├── utils/
│   ├── __init__.py
│   ├── config_loader.py           # YAML configuration loader
│   ├── data_type.py              # Data structures for logging
│   └── kinematics_utils.py       # IK and trajectory utilities
├── visualization/
│   ├── __init__.py
│   └── generate_plots.py         # Post-processing data visualization
├── basic_feeding_motion.py        # Joint-angle control (Phase 1)
├── cartesian_feeding_motion.py    # IK-based Cartesian control (Phase 2)
└── monitored_feeding_motion.py    # Full system with data logging (Phase 3)
⚡ Quick Start
Complete System Test
Run this quick test to verify everything works:

bash
# Terminal 1: Launch Gazebo
source /opt/ros/jazzy/setup.bash
ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e

# Terminal 2 (wait for Gazebo to load): Launch MoveIt + RViz
source /opt/ros/jazzy/setup.bash
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e use_sim_time:=true

# Terminal 3 (wait for RViz to show "You can start planning now!"): Run feeding motion
source ~/feeding_robot_ws/install/setup.bash
ros2 run feeding_trajectory monitored_feeding
The robot should:

Move through a complete feeding sequence
Display real-time data in the terminal
Save logs to ~/feeding_robot_ws/logs/run_YYYYMMDD_HHMMSS/
🎮 Running the Simulation
Method 1: Monitored Feeding (Recommended)
This runs the complete system with Cartesian control, safety monitoring, and data logging.

Terminal 1: Launch Gazebo

bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e
Terminal 2: Launch MoveIt + RViz

bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e use_sim_time:=true
Terminal 3: Run the Feeding Motion

bash
source ~/feeding_robot_ws/install/setup.bash
ros2 run feeding_trajectory monitored_feeding
Method 2: Real-Time Visualization with PlotJuggler
Terminal 4 (Optional): Launch PlotJuggler

bash
ros2 run plotjuggler plotjuggler
In PlotJuggler:

Click "Streaming" → "ROS2 Topic Subscriber"
Select topics:
/feeding_data/joint_states
/feeding_data/end_effector_pose
/feeding_data/forces
/feeding_data/tracking_error
Drag topics to create plots
📊 Data Analysis
Log File Structure
After each run, logs are saved to:

~/feeding_robot_ws/logs/run_YYYYMMDD_HHMMSS/
├── joint_states.csv      # Joint positions, velocities
├── ee_poses.csv          # End-effector positions, orientations
├── forces.csv            # Force/torque measurements
├── tracking_errors.csv   # Position tracking errors
└── metadata.json         # Run configuration and stats
Generate Analysis Plots
bash
# Navigate to visualization directory
cd ~/feeding_robot_ws/src/feeding_trajectory/feeding_trajectory/visualization

# Generate plots from latest run
python3 generate_plots.py

# Or specify a specific run
python3 generate_plots.py --log-dir ~/feeding_robot_ws/logs/run_20241112_153045
This generates a comprehensive analysis including:

Joint trajectories over time
End-effector path in 3D space
Force/torque profiles
Position tracking errors
Safety violations (if any)
⚙️ Configuration
Main Configuration File: config/robot_config.yaml
Waypoint Configuration
Modify feeding waypoints in Cartesian space:

yaml
waypoints:
  home:
    position: [0.40, 0.0, 0.60]    # [x, y, z] in meters
    orientation: [3.14, 0.0, 0.0]  # [roll, pitch, yaw] in radians
  
  approach_plate:
    position: [0.45, -0.30, 0.55]
    orientation: [3.14, 0.0, 0.0]
  # ... add more waypoints
Safety Parameters
yaml
safety:
  workspace_limits:
    x_min: 0.15
    x_max: 0.75
    y_min: -0.60
    y_max: 0.20
    z_min: 0.20
    z_max: 1.25
  
  human_zone:
    center: [0.60, 0.0, 1.10]
    radius: 0.22
    max_velocity: 0.012
    max_force: 1.5
  
  max_force: 10.0  # Maximum allowed force (Newtons)
Impedance Control
yaml
impedance_control:
  stiffness:
    translation: [100.0, 100.0, 100.0]  # N/m
    rotation: [10.0, 10.0, 10.0]         # Nm/rad
  
  damping:
    translation: [15.0, 15.0, 15.0]      # Ns/m
    rotation: [1.5, 1.5, 1.5]            # Nms/rad
🔧 Troubleshooting
Issue: Gazebo doesn't open or robot not visible
Solution:

bash
# Kill all running instances
killall -9 gazebo gz rviz2

# Check if UR packages installed
ros2 pkg list | grep ur_simulation

# Reinstall if missing
sudo apt install ros-jazzy-ur-simulation-gz
Issue: MoveIt planning fails
Symptoms: RViz shows "ABORTED: No motion plan found"

Solution:

bash
# Check joint limits in terminal
ros2 topic echo /joint_states

# Verify waypoints are within workspace limits
# Edit config/robot_config.yaml and adjust coordinates
Issue: Straight lines in plots (no data variation)
Cause: Insufficient data collection or robot not moving

Solution:

bash
# Check log file has enough data points
wc -l ~/feeding_robot_ws/logs/run_*/joint_states.csv

# Should have hundreds of lines (200+)
# If less than 100 lines, the robot may not have moved
# Verify the robot actually moves in Gazebo during execution
Issue: "No module named 'feeding_trajectory'"
Solution:

bash
# Rebuild and source workspace
cd ~/feeding_robot_ws
colcon build --packages-select feeding_trajectory
source install/setup.bash
Issue: PlotJuggler not receiving data
Solution:

bash
# Check if topics are being published
ros2 topic list | grep feeding_data

# Verify topic types
ros2 topic info /feeding_data/joint_states

# Restart PlotJuggler and reconnect to topics
📝 Development Phases
Phase 1: Basic Joint Control ✅
Direct joint-angle trajectories
Simple motion sequences
Command: ros2 run feeding_trajectory feeding_motion
Phase 2: Inverse Kinematics ✅
Cartesian waypoint control
MoveIt2 motion planning
Command: ros2 run feeding_trajectory cartesian_feeding
Phase 3: Monitoring & Logging ✅
Real-time data collection
CSV logging for analysis
Command: ros2 run feeding_trajectory monitored_feeding
Phase 4: Future Enhancements (Planned)
Environmental objects (table, plate, person model)
Advanced impedance control implementation
Multi-modal visualization improvements
Trajectory coordinate system refinement
📚 Key Concepts
Inverse Kinematics
The system uses MoveIt2's IK solver to convert Cartesian waypoints (x, y, z positions) into joint angles, enabling intuitive trajectory specification.

Impedance Control
Virtual spring-damper system that allows compliant interaction:

Stiffness: Resistance to position deviation
Damping: Resistance to velocity
Critical for safety during human contact
Safety Monitoring
Workspace limits: Restrict robot motion to safe zones
Human safety zones: Reduced velocity/force near person
Force limits: Maximum 10N contact force
Real-time violation detection
🤝 Contributing
This is an academic project. For questions or contributions:

Document any changes in this README
Test thoroughly with the complete simulation pipeline
Update configuration examples if parameters change
📄 License
Academic project for Assistive Robotics Class.

🙏 Acknowledgments
ROS2 Jazzy and MoveIt2 communities
Universal Robots for UR5e simulation models
Gazebo simulation framework
📧 Contact
For questions about this implementation, please refer to the course materials or contact the project author.

Last Updated: November 12, 2024
ROS2 Version: Jazzy Jalisco
Gazebo Version: Harmonic
Project Status: Phase 3 Complete - Data Logging & Monitoring Active


