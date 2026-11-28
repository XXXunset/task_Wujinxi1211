#include <template.h>

#include <clocale>
#include <cstdlib>
#include <iostream>

using std::cout;
using std::endl;

// 全局变量定义
int mission_num = 0;
float if_debug = 0;
float err_max = 0.2;

//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> 第二关：绕圈参数 <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
// 下面这些坐标都是"相对起飞点"的，mission_pos_cruise() 里面会再加上起飞时的位置
float circle_x = 0.0;        // 圆心的 x [m]
float circle_y = 0.0;        // 圆心的 y [m]
float circle_r = 2.0;        // 半径 [m]
int   circle_num = 12;       // 一圈分几段，也就是几个航点
int   circle_dir = 1;        // 1 逆时针，-1 顺时针
float circle_yaw = 0.0;      // 绕圈时保持的机头朝向 [rad]
float circle_err = 0.25;     // 航点到点判定误差 [m]
float circle_timeout = 8.0;  // 一个航点最多等多久 [s]

int circle_index = 0;        // 现在飞到第几个航点了
ros::Time circle_wp_start;   // 这个航点是什么时候开始飞的

void print_param()
{
  std::cout << "=== 控制参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  if(if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;

  std::cout << "=== 绕圈参数 ===" << std::endl;
  std::cout << "circle_x: " << circle_x << " [m]" << std::endl;
  std::cout << "circle_y: " << circle_y << " [m]" << std::endl;
  std::cout << "circle_r: " << circle_r << " [m]" << std::endl;
  std::cout << "circle_num: " << circle_num << std::endl;
  std::cout << "circle_dir: " << circle_dir << std::endl;
  std::cout << "circle_yaw: " << circle_yaw * 180.0 / M_PI << " [deg]" << std::endl;
  std::cout << "circle_err: " << circle_err << " [m]" << std::endl;
  std::cout << "circle_timeout: " << circle_timeout << " [s]" << std::endl;
}


int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "template");
  ros::NodeHandle nh;

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // 参数读取

  nh.param<float>("err_max", err_max, 0);
  nh.param<float>("if_debug", if_debug, 0);

///////////////////////
  nh.param<float>("circle_x", circle_x, 0.0);
  nh.param<float>("circle_y", circle_y, 0.0);
  nh.param<float>("circle_r", circle_r, 2.0);
  nh.param<int>("circle_num", circle_num, 12);
  nh.param<int>("circle_dir", circle_dir, 1);
  nh.param<float>("circle_yaw", circle_yaw, 0.0);
  nh.param<float>("circle_err", circle_err, 0.25);
  nh.param<float>("circle_timeout", circle_timeout, 8.0);

///////////////////////
  if (circle_num < 3) circle_num = 3;
  circle_dir = (circle_dir >= 0) ? 1 : -1;
  if (circle_r < 0) circle_r = -circle_r;

  print_param();

  
  int choice = 0;
  std::cout << "1 to go on , else to quit" << std::endl;
  std::cin >> choice;
  if (choice != 1) return 0;
  ros::spinOnce();
  rate.sleep();
  
  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }
  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();

  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if(if_debug == 1)
      {
        if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
        {
          ROS_INFO("Offboard enabled");
        }
      }
      else
      {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    }
    else
    {
      if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
      {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success)
        {
          ROS_INFO("Vehicle armed");
        }
        last_request = ros::Time::now();
      }
    }
    // 当无人机到达起飞点高度后，悬停3秒后进入任务模式，提高视觉效果
    if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
    {
      if (ros::Time::now() - last_request > ros::Duration(1.0))
      {
        mission_num = 1;
 	      last_request = ros::Time::now();
        break;
      }
    }

    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max); 
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }
  

  while (ros::ok())
  {
    ROS_WARN("mission_num = %d", mission_num);
    
    switch (mission_num)
    {
      // mission1: 起飞
      case 1:
        if (mission_pos_cruise(0, 0, ALTITUDE, 0, err_max))
        {
          if(lib_time_record_func(1.0, ros::Time::now()))
          {
            mission_num = 2;
            last_request = ros::Time::now();
          } 
        }
	    else if(ros::Time::now() - last_request >= ros::Duration(3.0))
        {
          mission_num = 2;
          last_request = ros::Time::now();
          lib_time_init_flag = true;
        }
        break;

      // mission2: 飞到圆周起点（θ = 0 的位置，即圆心 +x 方向 r 米处）
      case 2:
      {
        float theta   = 0.0;
        float start_x = circle_x + circle_r * cos(theta);  //(cx + r,
        float start_y = circle_y + circle_r * sin(theta);
        if (mission_pos_cruise(start_x, start_y, ALTITUDE, circle_yaw, circle_err))
        {
          ROS_INFO("到达圆周起点 (%.2f, %.2f)，开始绕圈", start_x, start_y);
          circle_index   = 0;
          circle_wp_start = ros::Time::now();
          mission_num    = 3;
          last_request   = ros::Time::now();
        }
        break;
      }

      // mission3: 按离散航点绕行一圈
      //   θ_k = θ0 + s * 2π * k / N ，k = 1..N，最后一点 θ_N = θ0 + s*2π 回到起点
      case 3:
      {
        float theta    = circle_dir * 2.0 * M_PI * (circle_index + 1) / circle_num;
        float target_x = circle_x + circle_r * cos(theta);
        float target_y = circle_y + circle_r * sin(theta);

        bool arrived = mission_pos_cruise(target_x, target_y, ALTITUDE, circle_yaw, circle_err);
        bool timeout = (ros::Time::now() - circle_wp_start > ros::Duration(circle_timeout));

        if (arrived || timeout)
        {
          ROS_INFO("绕圈航点 %d/%d 完成：θ=%.1f deg，目标(%.2f, %.2f)，实际(%.2f, %.2f)%s",
                   circle_index + 1, circle_num, theta * 180.0 / M_PI,
                   target_x, target_y,
                   local_pos.pose.pose.position.x - init_position_x_take_off,
                   local_pos.pose.pose.position.y - init_position_y_take_off,
                   (arrived ? "" : " [超时跳过]"));
          if (!arrived)
          {
            ROS_WARN("航点 %d 在 %.1f s 内未到达，按超时跳过", circle_index + 1, circle_timeout);
          }
          circle_index++;
          circle_wp_start = ros::Time::now();

          if (circle_index >= circle_num)         //数满 N 段 = 绕完一圈
          {
            ROS_INFO("绕圈完成，共 %d 段，进入悬停", circle_num);
            mission_num = 4;
            last_request = ros::Time::now();
          }
        }
        break;
      }

      //悬停
      case 4:
        if(hover(3.0))
        {
          mission_num = 5;
          last_request = ros::Time::now();
        }
        break;

      //降落
        case 5:
        if(precision_land())
        {
          mission_num = -1; // 任务结束
          last_request = ros::Time::now();
        }
        break;
    }
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
    
    if(mission_num == -1) 
    {
      exit(0);
    }
  }
  return 0;
}
