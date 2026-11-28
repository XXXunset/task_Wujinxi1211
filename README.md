# airhust 2026 梯队任务（第二 ~ 四关）

方向：避障

## 目录

- `level2_template/`：第二关，template 个人副本，新增绕圈任务
  - `src/template.cpp`：case 2 飞到圆周起点，case 3 按离散航点绕行一圈
  - `config/template.yaml`：绕圈参数（圆心、半径、段数、方向、容差、超时）
- `level34_template/`：第三、四关的公共控制头文件
  - `include/avoidance.h`：人工势场法补全（旋转、两段斥力、斥力方向、限幅、坐标转换），以及第四关的卡住检测与侧向绕行
- `level34_mission/`：第三、四关的任务节点
  - `src/avoidance.cpp`：主流程、参数读取
  - `config/avoidance.yaml`：避障参数
  - `launch/avoidance.launch`

## 运行

第二关：

```bash
cd level2_template && catkin_make && source devel/setup.zsh
roslaunch template template.launch
```

第三、四关（需要放进一个 catkin 工作空间的 src 下，且依赖 template 包）：

```bash
catkin_make && source devel/setup.zsh
roslaunch mission avoidance
```

仿真环境：Ubuntu 20.04 + ROS Noetic + PX4 SITL + Gazebo 11。
