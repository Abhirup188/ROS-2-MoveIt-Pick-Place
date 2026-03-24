Autonomous Pick & Place Manipulator with ROS 2 & MoveIt 2

A robust C++ manipulation pipeline built for industrial pick-and-place tasks using **ROS 2 Jazzy** and the **MoveIt 2** MoveGroup Interface.

This project demonstrates advanced motion planning techniques, including dynamic collision object management, hybrid planning strategies (Cartesian + OMPL), and kinematic singularity avoidance.

Demo Video: https://drive.google.com/file/d/13HsgKvekNkncLlRixoQ83yyo9rSrv8Q2/view?usp=drivesdk

Key Features
* Automated Manipulation Lifecycle:Autonomous execution of the full sequence: Home $\to$ Pick $\to$ Place $\to$ Safe Retreat $\to$ Home.
* Hybrid Motion Planning:
    * Cartesian Paths: Used for linear "Lifting" and "Approaching" phases to ensure safety.
    * OMPL (RRTConnect): Used for complex point-to-point movements (Home to Pre-Grasp) to navigate around obstacles.
* Dynamic Planning Scene: Spawns custom collision objects and manages dynamic attachment/detachment to the robot's gripper link (`hand_link`) for accurate physics simulation.
* Kinematic Safety: Optimized drop-off coordinates (`x=0.5, y=0.3`) and gripper orientation (`yaw=0.5`) to strictly avoid workspace singularities and self-collision during retraction.

Tech Stack
* Framework:ROS 2 Jazzy (Compatible with Humble)
* Language:C++ 17
* Motion Planning:MoveIt 2 (MoveGroupInterface)
* Solver:OMPL (Geometric)
* Simulation:RViz

## 📦 Installation
1.  Clone the repository:
    ```bash
    mkdir -p ~/ros2_ws/src
    cd ~/ros2_ws/src
    git clone [https://github.com/Abhirup188/ROS-2-MoveIt-Pick-Place.git](https://github.com/Abhirup188/ROS-2-MoveIt-Pick-Place.git)
    ```

2.  Install dependencies:
    ```bash
    cd ~/ros2_ws
    rosdep install -i --from-path src --rosdistro jazzy -y
    ```

3.  Build the workspace:
    ```bash
    colcon build
    source install/setup.bash
    ```

Usage
Launch the full simulation (Robot + MoveIt + Commander Node):

```bash
ros2 launch pick_place_bringup pick_place_robot.launch.xml
