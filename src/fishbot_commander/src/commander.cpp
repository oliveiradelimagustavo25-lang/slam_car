#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include "tf2/LinearMath/Quaternion.hpp" 

#include "fishbot_interface/srv/pose_covariance.hpp"

#include "nav2_msgs/action/navigate_through_poses.hpp"

using PoseConvariance = fishbot_interface::srv::PoseCovariance;

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

using NavigateThroughPoses =nav2_msgs::action::NavigateThroughPoses;
using GoalHandleNavigateThroughPoses =rclcpp_action::ClientGoalHandle<NavigateThroughPoses>;


class BasicNavigator : public rclcpp::Node
{
    private:
    std::vector<double> default_init_pose_;
    std::vector<double> default_goto_pose_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_pub_;
    rclcpp::Service<PoseConvariance>::SharedPtr init_pose_srv_;
    rclcpp::Service<PoseConvariance>::SharedPtr goto_pose_srv_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr goto_action_client_;
    rclcpp_action::Client<NavigateThroughPoses>::SharedPtr goto_through_action_client_;
    bool goal_response_;
    bool feedback_;

    public:

    BasicNavigator(const std::string& name):Node(name)
    {
        RCLCPP_INFO(this->get_logger(),"nav小车控制节点启动");
        this->declare_parameter<std::vector<double>>("default_init_pose",{0.0, 0.0, 0.0});
        this->get_parameter("default_init_pose",default_init_pose_);
        this->declare_parameter<std::vector<double>>("default_goto_pose",{1.0, 1.0, 0.0});
        this->get_parameter("default_goto_pose",default_goto_pose_);
        this->declare_parameter<bool>("goal_response",false);
        this->get_parameter("goal_response",goal_response_);
        this->declare_parameter<bool>("feedback",false);
        this->get_parameter("feedback",feedback_);
        init_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose",10);  
        init_pose_srv_ = this->create_service<PoseConvariance>("cmd_init_pose",std::bind(&BasicNavigator::InitPoseService,this,std::placeholders::_1,std::placeholders::_2));
        goto_pose_srv_ = this->create_service<PoseConvariance>("cmd_goto_pose",std::bind(&BasicNavigator::GotoPoseService,this,std::placeholders::_1,std::placeholders::_2));
        goto_action_client_ = rclcpp_action::create_client<NavigateToPose>(this,"navigate_to_pose");
    }

    void InitPoseService(const PoseConvariance::Request::SharedPtr request,PoseConvariance::Response::SharedPtr response)
    {
        if (request->pose.size() != 3)
        {
            InitPose(default_init_pose_);
            response->result = true;
            RCLCPP_INFO(this->get_logger(),"初始化位置成功,使用默认值");
        }
        else if (  (-40.0<request->pose[0]&&request->pose[0]<40.0)&&
                   (-40.0<request->pose[1]&&request->pose[1]<40.0))
        {
            InitPose(request->pose);
            response->result = true;
            RCLCPP_INFO(this->get_logger(),"初始化位置成功，使用自定义值");
        }
        else
        {
            response->result = false;
            RCLCPP_INFO(this->get_logger(),"初始化位置失败，超出位置");
        }
    }

    void InitPose(const std::vector<double> init_pose)
    {
        auto init_pose_ = geometry_msgs::msg::PoseWithCovarianceStamped();
        auto quaternion_ = tf2::Quaternion();
        
        quaternion_.setRPY(0.0,0.0,init_pose[2]);
        init_pose_.header.frame_id = "map";
        init_pose_.header.stamp = this->get_clock()->now();
        init_pose_.pose.pose.position.x = init_pose[0];
        init_pose_.pose.pose.position.y = init_pose[1];
        init_pose_.pose.pose.position.z = 0.0;
        init_pose_.pose.pose.orientation.x = quaternion_.x();
        init_pose_.pose.pose.orientation.y = quaternion_.y();
        init_pose_.pose.pose.orientation.z = quaternion_.z();
        init_pose_.pose.pose.orientation.w = quaternion_.w();
        init_pose_.pose.covariance[0]  = 0.25;    
        init_pose_.pose.covariance[7]  = 0.25;    
        init_pose_.pose.covariance[35] = 0.0685;
        init_pose_pub_->publish(init_pose_);
        std::cout<<"初始化点位为： "<<init_pose[0]<<" "<<init_pose[1]<<" 角度： "<<init_pose[2]<<std::endl;
    }

    void GotoPoseService(const PoseConvariance::Request::SharedPtr request,PoseConvariance::Response::SharedPtr response)
    {
        RCLCPP_INFO(this->get_logger(), "进入 GotoPoseService");
        std::vector<double> poses = request->pose;

        while(poses.size()%3)
        {
            poses.pop_back();
        }

        int num = poses.size()/3;

        for(size_t i=0;i<poses.size();i++)
        {
            if(!(-40.0<=poses[i]&&poses[i]<=40.0))
            {
                RCLCPP_INFO(this->get_logger(),"设置目标失败，超出位置");
                return ;
            }
        }

        if (num == 0)
        {
            RCLCPP_INFO(this->get_logger(),"设置目标成功,使用默认值");
            Send_goal(default_goto_pose_);
            response->result = true;
        }
        else if (num == 1 )
        {
            RCLCPP_INFO(this->get_logger(),"设置目标成功，使用自定义值");
            Send_goal(poses);
            response->result = true;
        }
        else
        {
            RCLCPP_INFO(this->get_logger(),"设置目标成功，使用自定义值");
            Send_goals(poses);
            response->result = true;
        }
    }


    void Send_goal(const std::vector<double> goto_pose)
    {
        if (!goto_action_client_->wait_for_action_server(std::chrono::seconds(5)))
        {
            RCLCPP_ERROR(this->get_logger(),"超时等待服务端启动");
            return;
        }
        NavigateToPose::Goal goal;
        auto quaternion_ = tf2::Quaternion();
        
        quaternion_.setRPY(0.0,0.0,goto_pose[2]);
    
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = this->get_clock()->now();
        goal.pose.pose.position.x = goto_pose[0];
        goal.pose.pose.position.y = goto_pose[1]; 
        goal.pose.pose.position.z = 0.0;
        goal.pose.pose.orientation.x = quaternion_.x();
        goal.pose.pose.orientation.y = quaternion_.y(); 
        goal.pose.pose.orientation.z = quaternion_.z(); 
        goal.pose.pose.orientation.w = quaternion_.w();
        RCLCPP_INFO(this->get_logger(),"Sending goal: x=%.2f, y=%.2f",
        goal.pose.pose.position.x,
        goal.pose.pose.position.y);
        rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;

        if (goal_response_)
        {
            options.goal_response_callback =std::bind(&BasicNavigator::Goal_response_callback,this,std::placeholders::_1);
        }

        if (feedback_)
        {
            options.feedback_callback =std::bind(&BasicNavigator::Feedback_callback,this,std::placeholders::_1,std::placeholders::_2);
        }

        options.result_callback =std::bind(&BasicNavigator::Result_callback,this,std::placeholders::_1);

        goto_action_client_->async_send_goal(goal,options);
    }


    void Send_goals(const std::vector<double> poses)
    {
        if (!goto_through_action_client_->wait_for_action_server(std::chrono::seconds(5)))
        {
            RCLCPP_ERROR(this->get_logger(),"超时等待服务端启动");
            return;
        }

        NavigateThroughPoses::Goal goal;

        for (size_t i = 0; i < poses.size(); i += 3)
        {
            geometry_msgs::msg::PoseStamped pose;

            tf2::Quaternion quaternion;

            quaternion.setRPY( 0.0, 0.0, poses[i + 2]);

            pose.header.frame_id = "map";
            pose.header.stamp = this->get_clock()->now();

            pose.pose.position.x = poses[i];
            pose.pose.position.y = poses[i + 1];
            pose.pose.position.z = 0.0;

            pose.pose.orientation.x = quaternion.x();
            pose.pose.orientation.y = quaternion.y();
            pose.pose.orientation.z = quaternion.z();
            pose.pose.orientation.w = quaternion.w();

            goal.poses.push_back(pose);
        }

        RCLCPP_INFO(this->get_logger(),"发送 %ld 个导航目标",goal.poses.size());

        rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions options;

        if (goal_response_)
        {
            options.goal_response_callback = std::bind(&BasicNavigator::Goal_response_through_callback,this,std::placeholders::_1);
        }

        if (feedback_)
        {
            options.feedback_callback =std::bind(&BasicNavigator::Feedback_through_callback,this,std::placeholders::_1,std::placeholders::_2);
        }
 
        options.result_callback = std::bind(&BasicNavigator::Result_through_callback,this,std::placeholders::_1);

        goto_through_action_client_->async_send_goal( goal, options);
    }


    void Goal_response_callback( GoalHandleNavigateToPose::SharedPtr goal_handle)
    {
        if (!goal_handle)
        {
            RCLCPP_ERROR(this->get_logger(),"目标传递失败");
            return;
        }
            RCLCPP_INFO(this->get_logger(),"目标传递成功");
    }


    void Feedback_callback(GoalHandleNavigateToPose::SharedPtr,const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
        RCLCPP_INFO(this->get_logger(),"剩余距离: %.2f m",feedback->distance_remaining);
    }


    void Result_callback(const GoalHandleNavigateToPose::WrappedResult & result)
    {
        switch (result.code)
        {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(),"到点成功");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(),"到点失败");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(),"到点中断");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(),"未知错误");
                break;
        }
    }


    void Goal_response_through_callback( GoalHandleNavigateThroughPoses::SharedPtr goal_handle)
    {
        if (!goal_handle)
        {
            RCLCPP_ERROR(this->get_logger(),"目标传递失败");
            return;
        }
            RCLCPP_INFO(this->get_logger(),"目标传递成功");
    }


    void Feedback_through_callback(GoalHandleNavigateThroughPoses::SharedPtr,const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback)
    {
        RCLCPP_INFO(this->get_logger(),"剩余距离: %.2f m",feedback->distance_remaining);
    }


    void Result_through_callback(const GoalHandleNavigateThroughPoses::WrappedResult & result)
    {
        switch (result.code)
        {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(),"到点成功");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(),"到点失败");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(),"到点中断");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(),"未知错误");
                break;
        }
    }

    
};

int main(int argc,char **argv)
{

    rclcpp::init(argc, argv);
    auto node = std::make_shared<BasicNavigator>("nav2_cmd");
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
