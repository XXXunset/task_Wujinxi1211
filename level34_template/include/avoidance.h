#pragma once

#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>

//全局变量
//--------------------------------------------雷达（三维点云）--------------------------------------------------
#define BIN_NUM      360                                       //水平方向 1[度] 一个 bin
#define NO_OBSTACLE  100.0f                                    //该方向无有效点时的哨兵距离 [m]

float bin_range[BIN_NUM];                                       //每个 bin 内最近障碍物的水平距离 [m]
int   bin_valid = 0;                                            //本帧有数据的 bin 个数（调试用）

int range_min;                                                  //参与搜索的最小 bin [度]
int range_max;                                                  //参与搜索的最大 bin [度]

float z_band             = 0.30f;                               //"0 度平面"上下取点的高度带 [m]
float min_obstacle_range = 0.15f;                               //小于该距离的点丢弃（自车/地面噪点） [m]
float max_obstacle_range = 8.00f;                               //大于该距离的点丢弃 [m]

//--------------------------------------------算法相关--------------------------------------------------
float R_outside,R_inside;                                       //安全半径 [避障算法相关参数]
float p_R;                                                      //大圈比例参数
float p_r;                                                      //小圈比例参数
float distance_c = NO_OBSTACLE, angle_c = 0;                    //最近障碍物距离[m] 角度[度]（初值=无障碍，避免首帧 0/0）
float distance_cx,distance_cy;                                  //最近障碍物距离XY
float vel_collision[2];                                         //躲避障碍部分速度
float vel_collision_ENU[2];                                     //躲避障碍部分世界速度
float vel_collision_max;                                        //躲避障碍部分速度限幅
float p_xy;                                                     //追踪部分位置环P
float vel_track[2];                                             //追踪部分速度
float vel_track_max;                                            //追踪部分速度限幅

//--------------------------------------------输出--------------------------------------------------
std_msgs::Bool flag_collision_avoidance;                       //是否进入避障模式标志位
float vel_sp_ENU[2];                                            //ENU下的总速度
float vel_sp_max;                                               //总速度限幅

//--------------------------------------------局部极小：卡住之后往旁边绕（第四关）--------------------------------------------------
// 势场法有个毛病：障碍物正好挡在目标方向上的时候，引力和斥力方向相反、大小差不多，
// 加起来几乎是 0，飞机就停在原地不动了。
// 我的做法：发现"速度很小、但离目标还挺远"就认为卡住了，给一个沿障碍物侧面的速度，
// 先绕出去，等障碍物离得够远再恢复正常的势场跟踪。
float escape_v    = 0.30f;    //往旁边绕的速度 [m/s]
float escape_wait = 0.60f;    //速度一直很小超过这么久，就算卡住 [s]
int   escape_on   = 1;        //1 打开绕行，0 关掉（用来对比"卡住"）
int   escape_side = 1;        //正对着障碍物时先往哪边绕：1=左，-1=右

float escape_vmin  = 0.05f;   //速度小于这个值算"走不动" [m/s]
float escape_keep  = 1.50f;   //至少绕这么久，免得刚一动就退出 [s]
float track_scale  = 0.30f;   //绕行时只保留 30% 的引力，不然会被拉回障碍物
float exit_ratio   = 1.25f;   //障碍物距离超过 R_outside*1.25 才算绕开 [倍]

bool  escaping        = false;                                  //是否正在逃离
int   escape_dir      = 1;                                      //本次逃离选定的方向
ros::Time escape_start_time;                                    //本次逃离开始时刻
ros::Time stuck_start_time;                                     //开始“走不动”的时刻
bool  stuck_flag      = false;

//把一个机体系向量按机头朝向旋转到世界系（ENU）
//   机体系：x 指向机头，y 指向机体左侧，逆时针为正
//   世界系：x 向东，y 向北
//   [x_w]   [ cos(yaw)  -sin(yaw) ] [x_b]
//   [y_w] = [ sin(yaw)   cos(yaw) ] [y_b]
void rotation_yaw(float yaw_angle, float input[2], float output[2])
{
    float c = cos(yaw_angle);
    float s = sin(yaw_angle);
    output[0] = c * input[0] - s * input[1];
    output[1] = s * input[0] + c * input[1];
}

//在 360 个 bin 里找最近的障碍物：distance_c 为水平距离[m]，angle_c 为机体系角度[度]，0 度 = 机头方向
void cal_min_distance()
{
    distance_c = NO_OBSTACLE;
    angle_c    = 0;
    bin_valid  = 0;

    for (int i = range_min; i <= range_max; i++)
    {
        if (i < 0 || i >= BIN_NUM) continue;            //参数写错了就跳过
        if (bin_range[i] >= NO_OBSTACLE) continue;      //这个方向本帧没有点
        bin_valid++;
        if (bin_range[i] < distance_c)
        {
            distance_c = bin_range[i];
            angle_c    = i;
        }
    }
}

//把二维速度按“最大分量”等比例缩小到上限以内（与追踪速度的限幅方式保持一致）
void limit_vel(float v[2], float v_max)
{
    float v_large = (fabs(v[0]) >= fabs(v[1])) ? fabs(v[0]) : fabs(v[1]);
    if (v_large > v_max && v_large > 1e-6f)
    {
        v[0] = v[0] * v_max / v_large;
        v[1] = v[1] * v_max / v_large;
    }
}


//避障函数
void collision_avoidance(float target_x,float target_y)
{
    //2. 根据最小距离判断：是否启用避障策略
    if (distance_c >= R_outside )
    {
        flag_collision_avoidance.data = false;
    }
    else
    {
        flag_collision_avoidance.data = true;
    }

    //3. 计算追踪速度
    vel_track[0] = p_xy * (target_x - local_pos.pose.pose.position.x);
    vel_track[1] = p_xy * (target_y - local_pos.pose.pose.position.y);

    //速度限幅
    limit_vel(vel_track, vel_track_max);

    vel_collision[0]= 0;
    vel_collision[1]= 0;

    //4. 避障策略
    if(flag_collision_avoidance.data == true)
    {
        distance_cx = distance_c * cos(angle_c/180*3.1415926);
        distance_cy = distance_c * sin(angle_c/180*3.1415926);

        float F_c = 0;

        //小幅度抑制移动速度：R_in < ρ <= R_out，斥力随距离线性增大
        //    F = p_R * (R_out - ρ)
        if (distance_c > R_inside)
        {
            F_c = p_R * (R_outside - distance_c);
        }
        //大幅度抑制移动速度：ρ <= R_in，内圈斜率更陡，保证“优先躲”
        //    F = p_R * (R_out - R_in) + p_r * (R_in - ρ)
        //  两段在 ρ = R_in 处连续：代入上式即得 p_R*(R_out-R_in)
        else
        {
            F_c = p_R * (R_outside - R_inside) + p_r * (R_inside - distance_c);
        }
        if (F_c < 0) F_c = 0;

        //距离为 0 时"障碍物在哪个方向"没有意义，跳过除法，避免 0/0 = nan
        if (distance_c > 0.01f)
        {
            //斥力方向：由障碍物指向无人机，即 -(障碍物方向)
            vel_collision[0] = vel_collision[0] - F_c * distance_cx / distance_c;
            vel_collision[1] = vel_collision[1] - F_c * distance_cy / distance_c;
        }
        //避障速度限幅到设定最大值（需要等比例修改）
        limit_vel(vel_collision, vel_collision_max);
    }

    //坐标系转换：vel_collision 是在机体系里算的（0 度 = 机头方向），
    //转到世界系后才能和追踪速度直接相加
    float zero_in[2] = {vel_collision[0], vel_collision[1]};
    rotation_yaw(yaw, zero_in, vel_collision_ENU);

    vel_sp_ENU[0] = vel_track[0] + vel_collision_ENU[0];
    vel_sp_ENU[1] = vel_track[1] + vel_collision_ENU[1];

    //-------------- 第四关：卡住了就往旁边绕 --------------
    if (escape_on)
    {
        float goal_dx = target_x - local_pos.pose.pose.position.x;
        float goal_dy = target_y - local_pos.pose.pose.position.y;
        float goal_dist = sqrt(goal_dx * goal_dx + goal_dy * goal_dy);

        if (escaping)
        {
            //正在绕：沿障碍物的侧面方向给一个速度，方向一触发就定下来，
            //不每帧重选，否则会左右来回摆；同时把引力按 track_scale 缩小，
            //不然"引力往回拉 + 侧面推"合起来还是会往柱子上撞。
            float beta = (angle_c + 90.0f * escape_dir) / 180.0 * 3.1415926;
            float v_escape_body[2] = {escape_v * cos(beta), escape_v * sin(beta)};
            float v_escape_enu[2] = {0, 0};
            rotation_yaw(yaw, v_escape_body, v_escape_enu);

            vel_sp_ENU[0] = track_scale * vel_track[0] + vel_collision_ENU[0] + v_escape_enu[0];
            vel_sp_ENU[1] = track_scale * vel_track[1] + vel_collision_ENU[1] + v_escape_enu[1];

            //障碍物要离得比外圈再远一点才退出，不然刚出去就被引力拉回来抄近路，容易擦到柱子
            bool no_obstacle  = (distance_c >= R_outside * exit_ratio);
            bool long_enough  = (ros::Time::now() - escape_start_time > ros::Duration(escape_keep));
            bool near_goal    = (goal_dist < 0.6);
            if (near_goal || (no_obstacle && long_enough))
            {
                ROS_WARN("绕开了，恢复跟踪：障碍 %.2f m，目标还剩 %.2f m", distance_c, goal_dist);
                escaping = false;
                stuck_flag = false;
            }
        }
        else
        {
            //速度很小但目标还很远，说明被堵住了
            float v_mag = sqrt(vel_sp_ENU[0] * vel_sp_ENU[0] + vel_sp_ENU[1] * vel_sp_ENU[1]);
            bool blocked = flag_collision_avoidance.data && (goal_dist > 0.6) && (v_mag < escape_vmin);
            if (blocked)
            {
                if (!stuck_flag)
                {
                    stuck_flag = true;
                    stuck_start_time = ros::Time::now();
                }
                else if (ros::Time::now() - stuck_start_time > ros::Duration(escape_wait))
                {
                    //目标在障碍物哪边就往哪边绕；正对着的时候用 escape_side 定的方向
                    float bearing_goal  = atan2(goal_dy, goal_dx) * 180.0 / 3.1415926 - yaw * 180.0 / 3.1415926;
                    float cross = sin((bearing_goal - angle_c) / 180.0 * 3.1415926);
                    if (fabs(cross) < 0.15)
                    {
                        escape_dir = (escape_side >= 0) ? 1 : -1;
                    }
                    else
                    {
                        escape_dir = (cross > 0) ? 1 : -1;
                    }
                    escaping = true;
                    escape_start_time = ros::Time::now();
                    ROS_WARN("卡住了，开始往%s绕：障碍 %.2f m，速度 %.3f m/s",
                             (escape_dir > 0 ? "左" : "右"), distance_c, v_mag);
                }
            }
            else
            {
                stuck_flag = false;
            }
        }
    }

    //速度限幅
    limit_vel(vel_sp_ENU, vel_sp_max);
}

//接收处理三维点云（世界系 ENU）：
//   只保留与机体同高（"0 度平面"）这个水平切片里的点
void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    //第一步：先把 360 个 bin 全部清空，表示"这些方向都没看到障碍物"
    for (int i = 0; i < BIN_NUM; i++)
    {
        bin_range[i] = NO_OBSTACLE;
    }

    //把 ROS 的点云消息转成 pcl 点云，方便一个点一个点地读
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    //这一帧点云是空的，直接认为"没有障碍物"
    if (cloud.points.empty())
    {
        cal_min_distance();
        return;
    }

    //机体当前位置（世界系 ENU）
    float px = local_pos.pose.pose.position.x;
    float py = local_pos.pose.pose.position.y;
    float pz = local_pos.pose.pose.position.z;

    //机体位置本身是 nan/inf 时，这一帧不处理
    if (!isfinite(px) || !isfinite(py) || !isfinite(pz))
    {
        cal_min_distance();
        return;
    }

    int count = static_cast<int>(cloud.points.size());

    for (int i = 0; i < count; i++)
    {
        float x = cloud.points[i].x;
        float y = cloud.points[i].y;
        float z = cloud.points[i].z;

        //无效点（nan / inf）跳过，否则后面的除法会算出 nan
        if (!isfinite(x) || !isfinite(y) || !isfinite(z)) continue;

        //只取"0 度平面"附近的点：和机体当前高度相差不超过 z_band
        if (fabs(z - pz) > z_band) continue;

        float dx = x - px;
        float dy = y - py;
        float r  = sqrt(dx * dx + dy * dy);     //水平距离 [m]

        //太近的点是自机噪声，太远的点不参与避障；
        //这个检查同时保证了 r > 0，后面算方向不会出现 0/0
        if (r < min_obstacle_range || r > max_obstacle_range) continue;

        //世界系方位角 - 机体偏航角 = 机体系角度（0 度 = 机头方向，逆时针为正）
        float bearing_world = atan2(dy, dx) * 180.0 / M_PI;     //世界系方位角 [度]
        float yaw_degree    = yaw * 180.0 / M_PI;               //机体偏航角 [度]
        float bearing       = bearing_world - yaw_degree;       //机体系角度 [度]

        //角度算出来不是正常数字就跳过，别拿去做下标
        if (!isfinite(bearing)) continue;

        //换算到 [0, 360) 度
        while (bearing < 0)    bearing += 360;
        while (bearing >= 360) bearing -= 360;

        int bin = static_cast<int>(bearing);

        //防止下标越界（正常算不会发生，保险起见）
        if (bin < 0)        bin = 0;
        if (bin >= BIN_NUM) bin = BIN_NUM - 1;

        //同一个方向上取最近的那个点
        if (r < bin_range[bin])
        {
            bin_range[bin] = r;
        }
    }

    cal_min_distance();
}
