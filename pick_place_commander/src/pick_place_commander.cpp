#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <example_interfaces/msg/bool.hpp>
#include <example_interfaces/msg/float64_multi_array.hpp>
#include <pick_place_robot_interfaces/msg/pose_command.hpp>
#include <thread>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using namespace std::placeholders;
using Bool = example_interfaces::msg::Bool;
using FloatArray = example_interfaces::msg::Float64MultiArray;
using PoseCmd = pick_place_robot_interfaces::msg::PoseCommand;

class Commander{
    public:
        Commander(std::shared_ptr<rclcpp::Node> node){
            node_ = node;
            rclcpp::sleep_for(2s);
            spawn_collision_object();
            arm_ = std::make_shared<MoveGroupInterface>(node_,"arm");
            arm_->setMaxVelocityScalingFactor(1.0);
            arm_->setMaxAccelerationScalingFactor(1.0);
            gripper_ = std::make_shared<MoveGroupInterface>(node_,"gripper");
            open_gripper_sub_ = node_->create_subscription<Bool>("open_gripper",10,std::bind(&Commander::openGripperCallback,this,_1));
            joint_cmd_sub_ = node_->create_subscription<FloatArray>("joint_command",10,std::bind(&Commander::jointCommandCallback,this,_1));
            pose_cmd_sub_ = node_->create_subscription<PoseCmd>("pose_command",10,std::bind(&Commander::poseCommandCallback,this,_1));
            attach_sub_ = node_->create_subscription<Bool>("attach_command", 10, std::bind(&Commander::attachCallback, this, _1));
        }

        void openGripper(){
            gripper_->setStartStateToCurrentState();
            gripper_->setNamedTarget("gripper_open");
            planAndExecute(gripper_);
        }

        void closeGripper(){
            gripper_->setStartStateToCurrentState();
            gripper_->setNamedTarget("gripper_half_close");
            planAndExecute(gripper_);
        }

        void attachBox(){
            gripper_->attachObject("pick_box","hand_link");
            RCLCPP_INFO(node_->get_logger(), "Object ATTACHED!");
        }

        void detachBox(){
            gripper_->detachObject("pick_box");
            RCLCPP_INFO(node_->get_logger(), "Object DETACHED!");
        }

        void goToJointTarget(const std::vector<double> &joints){
            arm_->setStartStateToCurrentState();
            arm_->setJointValueTarget(joints);
            planAndExecute(arm_);
        }

        void goToPoseTarget(double x,double y,double z,double roll,double pitch,double yaw,bool cartesian_path=false){
            tf2::Quaternion q;
            q.setRPY(roll,pitch,yaw);
            q = q.normalize();

            geometry_msgs::msg::PoseStamped target_pose;
            target_pose.header.frame_id = "base_link";
            target_pose.pose.position.x = x;
            target_pose.pose.position.y = y;
            target_pose.pose.position.z = z;
            target_pose.pose.orientation.x = q.getX();
            target_pose.pose.orientation.y = q.getY();
            target_pose.pose.orientation.z = q.getZ();
            target_pose.pose.orientation.w = q.getW();

            arm_->setStartStateToCurrentState();
            if(!cartesian_path){
                arm_->setPoseTarget(target_pose);
                planAndExecute(arm_);
            }
            else{
                std::vector<geometry_msgs::msg::Pose> waypoints;
                waypoints.push_back(target_pose.pose);
                moveit_msgs::msg::RobotTrajectory trajectory;

                double fraction = arm_->computeCartesianPath(waypoints,0.01,trajectory);

                if(fraction>=0.9){
                    arm_->execute(trajectory);
                }else{
                    RCLCPP_WARN(node_->get_logger(),"Cartesian path incomplete (%.2f%%)", fraction * 100.0);
                }
            }
        }

        void run_demo_sequence(){

            RCLCPP_INFO(node_->get_logger(), "STARTING AUTOMATED DEMO!");
            
            RCLCPP_INFO(node_->get_logger(), "1. Going Home");
            goToPoseTarget(0.5, 0.0, 0.4, 0.0, 3.14, 0.0);
            openGripper();

            RCLCPP_INFO(node_->get_logger(), "2. Pre-Grasp");
            goToPoseTarget(0.75, 0.0, 0.25, 0.0, 3.14, 0.0);

            RCLCPP_INFO(node_->get_logger(), "3. Grasping");
            goToPoseTarget(0.75, 0.0, 0.135, 0.0, 3.14, 0.0, true); 
            attachBox();
            closeGripper();
            rclcpp::sleep_for(1s);

            RCLCPP_INFO(node_->get_logger(), "4. Lifting");
            goToPoseTarget(0.75, 0.0, 0.25, 0.0, 3.14, 0.0, true); 

            RCLCPP_INFO(node_->get_logger(), "5. Moving to Place");
            goToPoseTarget(0.5, 0.3, 0.25, 0.0, 3.14, 0.5, false); 
            
            rclcpp::sleep_for(2s);

            RCLCPP_INFO(node_->get_logger(), "6. Placing");
            detachBox();
            openGripper();
            
            RCLCPP_INFO(node_->get_logger(), ">> Waiting for fingers to clear the box...");
            rclcpp::sleep_for(2s); 
            RCLCPP_INFO(node_->get_logger(), "7. Safety Lift");
            goToPoseTarget(0.5, 0.3, 0.4, 0.0, 3.14, 0.5, false);

            RCLCPP_INFO(node_->get_logger(), "8. Back to Home");
            arm_->setStartStateToCurrentState();
            arm_->setNamedTarget("arm_home");
            planAndExecute(arm_);

            RCLCPP_INFO(node_->get_logger(), "DEMO FINISHED!");
        }

    private:
    
        void spawn_collision_object() 
        {
            moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

            moveit_msgs::msg::CollisionObject collision_object;
            collision_object.header.frame_id = "base_link"; 
            collision_object.id = "pick_box"; 

            shape_msgs::msg::SolidPrimitive primitive;
            primitive.type = primitive.BOX;
            primitive.dimensions.resize(3);
            primitive.dimensions[primitive.BOX_X] = 0.05; 
            primitive.dimensions[primitive.BOX_Y] = 0.05;
            primitive.dimensions[primitive.BOX_Z] = 0.05;

            geometry_msgs::msg::Pose box_pose;
            box_pose.orientation.w = 1.0;
            box_pose.position.x = 0.75;  
            box_pose.position.y = 0.0;
            box_pose.position.z = 0.025; 

            collision_object.primitives.push_back(primitive);
            collision_object.primitive_poses.push_back(box_pose);
            collision_object.operation = collision_object.ADD;

            std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
            collision_objects.push_back(collision_object);
            
            planning_scene_interface.applyCollisionObjects(collision_objects);

            RCLCPP_INFO(node_->get_logger(), "Collision Object 'pick_box' Spawned!");
        }

        void openGripperCallback(const Bool msg){
            if(msg.data){
                openGripper();
            }else{
                closeGripper();
            }
        }

        void attachCallback(const Bool msg){
            if(msg.data) attachBox();
            else detachBox();
        }

        void jointCommandCallback(const FloatArray &msg){
            auto joints = msg.data;
            if(joints.size()==6){
                goToJointTarget(joints);
            }
        }

        void poseCommandCallback(const PoseCmd &msg){
            goToPoseTarget(msg.x,msg.y,msg.z,msg.roll,msg.pitch,msg.yaw,msg.cartesian_path);
        }

        void planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface){
            MoveGroupInterface::Plan plan;
            bool success = (interface->plan(plan)==moveit::core::MoveItErrorCode::SUCCESS);
            if(success){
                interface->execute(plan);
            }
        }

        std::shared_ptr<rclcpp::Node> node_;
        std::shared_ptr<MoveGroupInterface> arm_;
        std::shared_ptr<MoveGroupInterface> gripper_;
        rclcpp::Subscription<Bool>::SharedPtr open_gripper_sub_;
        rclcpp::Subscription<FloatArray>::SharedPtr joint_cmd_sub_;
        rclcpp::Subscription<PoseCmd>::SharedPtr pose_cmd_sub_;
        rclcpp::Subscription<Bool>::SharedPtr attach_sub_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<rclcpp::Node>("commander");
    auto commander = std::make_shared<Commander>(node);
    std::thread demo_thread([commander]() {
        rclcpp::sleep_for(3s); // Wait for RViz to load;
        commander->run_demo_sequence();
    });
    demo_thread.detach();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
