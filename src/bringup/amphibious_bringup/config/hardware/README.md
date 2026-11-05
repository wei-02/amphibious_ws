# 实物配置边界

此目录与 config/sim 分离。MID360_config.json 是原驱动配置的副本，里面的主机 IP、雷达 IP 必须按实物修改后再启用驱动。

hardware.launch 默认不启动任何硬件驱动；按需启用 enable_lidar、enable_camera、enable_mavros。
实物 FAST-LIO 的雷达/IMU 外参、相机内参、相机/IMU 时差、机体安装外参还需测量或标定，不能使用仿真的零外参替代。
实物话题默认是 /livox/lidar、/livox/imu、/camera/...、/mavros/...，与仿真的 /iris_0 前缀不同。后续通过各自配置或 remap 统一算法接口，不修改算法核心代码。

本次没有连接、启动或控制任何真实飞行器。
