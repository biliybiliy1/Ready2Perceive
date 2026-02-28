#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <serial/serial.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <iomanip>
#include <sstream>
#include <cstring>
#include <vector>
#include <iostream>
#include <ros/package.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32MultiArray.h>
#include <fstream>  

#define MID360_IMU2LIDAR_X 0
#define MID360_IMU2LIDAR_Y 0
#define MID360_IMU2LIDAR_DIS 0.025757
#define MID360_IMU2LIDAR_ANG atan2f(0.02329, 0.011)
#define MID360_IMU2LIDAR_Z 0  // 单位：米（例如 IMU 比雷达高 5 cm）
#define LIDAR2ROBOT_Z  0.50f  // 单位：米，例如雷达比机器人底盘高5cm

using namespace std;

float lidar2robot_x;
float lidar2robot_y;
float lidar2robot_dis;
float lidar2robot_ang;
float lidar2robot_ang_xx;
std::string odometry_topic;
std::string cluster_topic;
bool odometry_en;
bool cluster_en;
float delta_dis_threshold = 0.2;
float delta_angle_threshold = 0.2;

float euler_last = 0.0 , euler_total = 0.0;
float euler_x, euler_z;
int k = 0;
float x_imu2lidar, y_imu2lidar, z_imu2lidar;
float x_lidar2robot, y_lidar2robot, z_lidar2robot;
float x_imu2lidar_vel, y_imu2lidar_vel,z_imu2lidar_vel;
float x_lidar2robot_vel, y_lidar2robot_vel, z_lidar2robot_vel;


bool is_first = true;
float last_x = 0.0, last_y = 0.0, last_z = 0.0, last_angle = 0.0;

// 新增（以度为单位保存上一次角度）
double last_angle_deg = 0.0;
double euler_last_deg = 0.0;

float first_x = 0, first_y = 0, first_z = 0, first_yaw = 0;

float send_x, send_y;

// LiDAR -> Robot 外参（单位：米、度）
float lidar2robot_tx = 0.218f;   // LiDAR 在 Robot 坐标下的 X
float lidar2robot_ty = 0.239f;   // LiDAR 在 Robot 坐标下的 Y
float lidar2robot_yaw_deg = -180.0f;  // X_L 相对于 X_R 的角度

inline void lidarToRobot(
    float x_l, float y_l,
    float& x_r, float& y_r,
    float tx, float ty,
    float yaw_deg
) {
    float yaw = yaw_deg * M_PI / 180.0f;
    float c = cosf(yaw);
    float s = sinf(yaw);

    x_r = c * x_l - s * y_l + tx;
    y_r = s * x_l + c * y_l + ty;
}


int main(int argc, char** argv)
{
    ros::init(argc, argv, "tf_to_serial");
    ros::NodeHandle nh;

    // 串口设置
    serial::Serial ser;
    try {
        ser.setPort("/dev/ttyUSB0");   // 串口名
        ser.setBaudrate(115200);       // 波特率     
        serial::Timeout to = serial::Timeout::simpleTimeout(1000);
        ser.setTimeout(to);
        ser.open();
    } catch (serial::IOException& e) {
        ROS_ERROR_STREAM("Unable to open port: " << e.what());
        return -1;
    }

    if (ser.isOpen()) {
        ROS_INFO("Serial port initialized.");
    } else {
        ROS_ERROR("Failed to open serial port.");
        return -1;
    }

    // TF监听器
    tf2_ros::Buffer tfBuffer;
    tf2_ros::TransformListener tfListener(tfBuffer);

    ros::Rate rate(150.0);  // 20Hz

    int count = 0;
    float avg_x = 0, avg_y = 0, avg_z = 0, avg_yaw = 0;
    float sum_x = 0, sum_y = 0, sum_z = 0, sum_yaw = 0;

    while (ros::ok()) {
        try {

            // 获取 camera_init → body 的TFghj
            geometry_msgs::TransformStamped transformStamped;
            transformStamped = tfBuffer.lookupTransform("odomhf_init", "body_hf", ros::Time(0));

            if (count < 20)
            {
                sum_x += transformStamped.transform.translation.x;
                sum_y += transformStamped.transform.translation.y;
                sum_z += transformStamped.transform.translation.z;

                tf2::Quaternion q(
                transformStamped.transform.rotation.x,
                transformStamped.transform.rotation.y,
                transformStamped.transform.rotation.z,
                transformStamped.transform.rotation.w
                );

                double roll, pitch, yaw;
                tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
                sum_yaw += yaw;

                count++;
                continue;
            }

            avg_x = sum_x / 20;
            avg_y = sum_y / 20;
            avg_z = sum_z / 20;
            avg_yaw = sum_yaw / 20;
            
            double x = transformStamped.transform.translation.x - avg_x;
            double y = transformStamped.transform.translation.y - avg_y;
            double z = transformStamped.transform.translation.z - avg_z;
            

            // 四元数转欧拉角
            tf2::Quaternion q(
                transformStamped.transform.rotation.x,
                transformStamped.transform.rotation.y,
                transformStamped.transform.rotation.z,
                transformStamped.transform.rotation.w
            );
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

            yaw = yaw - avg_yaw;

            if (is_first)
            {
                first_x = x;
                first_y = y;
                first_z = z;
                first_yaw = yaw;
            }

            double roll_deg  = roll  * 180.0 / M_PI;
            double pitch_deg = pitch * 180.0 / M_PI;
            double yaw_deg   = yaw   * 180.0 / M_PI;
            
            double euler_z_rad = yaw;                     // 弧度（用于 cos/sin）
            double euler_z_deg = yaw * 180.0 / M_PI;      // 度（用于显示/累积/比较）

            // ------------- IMU -> LiDAR -------------
            // MID360_IMU2LIDAR_ANG 是用 atan2f 定义的（radian）
            // keep use radians in cosf/sinf
            x_imu2lidar = x + MID360_IMU2LIDAR_X - MID360_IMU2LIDAR_DIS * cosf(MID360_IMU2LIDAR_ANG + (float)euler_z_rad);
            y_imu2lidar = y + MID360_IMU2LIDAR_Y - MID360_IMU2LIDAR_DIS * sinf(MID360_IMU2LIDAR_ANG + (float)euler_z_rad);
            z_imu2lidar = z + MID360_IMU2LIDAR_Z; // only add once here

            // ------------- LiDAR -> Robot -------------
            // const float lidar_ang_rad = lidar2robot_ang * (M_PI / 180.0f); // convert once
            // if (fabs(lidar2robot_ang_xx) < 1e-3) {
            //     x_lidar2robot = x_imu2lidar + lidar2robot_x - lidar2robot_dis * cosf(lidar_ang_rad + (float)euler_z_rad);
            //     y_lidar2robot = y_imu2lidar + lidar2robot_y - lidar2robot_dis * sinf(lidar_ang_rad + (float)euler_z_rad);
            // } else if (fabs(fabs(lidar2robot_ang_xx) - 180.0f) < 1e-3) {
            //     x_lidar2robot = -x_imu2lidar + lidar2robot_x - lidar2robot_dis * cosf(lidar_ang_rad + (float)euler_z_rad);
            //     y_lidar2robot = -y_imu2lidar + lidar2robot_y - lidar2robot_dis * sinf(lidar_ang_rad + (float)euler_z_rad);
            // } else {
            //     ROS_WARN_THROTTLE(1.0, "Invalid lidar2robot_ang_xx: %f", lidar2robot_ang_xx);
            //     // keep previous pos or continue; here we set zeros:
            //     x_lidar2robot = 0; y_lidar2robot = 0;
            // }
            lidarToRobot(
                x_imu2lidar,
                y_imu2lidar,
                x_lidar2robot,
                y_lidar2robot,
                lidar2robot_tx,
                lidar2robot_ty,
                lidar2robot_yaw_deg
            );

            // ------------- Z 偏移（不要重复加） -------------
            z_lidar2robot = z_imu2lidar + LIDAR2ROBOT_Z; // 如果确实有第二段偏移则加，否则删除这行

            // ------------- 跳变检测（注意单位） -------------
            if (!is_first) {
                double dx = x_lidar2robot - last_x;
                double dy = y_lidar2robot - last_y;
                double dz = z_lidar2robot - last_z;
                double ddist = sqrt(dx*dx + dy*dy + dz*dz);
                if (ddist > delta_dis_threshold) {
                    ROS_WARN("Odometry jump detected: dx=%.4f dy=%.4f dz=%.4f ddist=%.4f (thr=%.4f)",
                            dx, dy, dz, ddist, delta_dis_threshold);
                    // 推荐：不要直接 return；根据需求 decide skip this frame or continue
                }
                double dangle_deg = euler_z_deg - last_angle_deg;
                if (fabs(dangle_deg) > delta_angle_threshold) {
                    ROS_WARN("Odometry angle jump detected: dangle=%.4f deg (thr=%.4f)", dangle_deg, delta_angle_threshold);
                }
            }
            // 更新上次值（统一以度/米保存）
            last_x = x_lidar2robot;
            last_y = y_lidar2robot;
            last_z = z_lidar2robot;
            last_angle_deg = euler_z_deg;
            is_first = false;

            // ------------- 连续角度处理（全部用度） -------------
            double delta_deg = euler_z_deg - euler_last_deg;
            if (delta_deg > 180.0) k--;
            else if (delta_deg < -180.0) k++;
            euler_total = euler_z_deg + 360.0 * k;
            euler_last_deg = euler_z_deg;

            // 打印调试
            ROS_INFO("x=%.3f y=%.3f z=%.3f yaw=%.3f", x, y, z, yaw_deg);
            
            // ROS_INFO("x_lidar2robot=%.3f y_lidar2robot=%.3f z_lidar2robot=%.3f yaw=%.3f", send_x, send_y, z_lidar2robot, euler_z_deg);

            // 构造发送帧
            std::vector<uint8_t> frame;
            frame.reserve(3 + 4 * sizeof(float) + 2);

            // 包头
            frame.push_back(0xFF);
            frame.push_back(0xFE);

            frame.push_back(0x01);


            // 数据区
            auto append_float = [&](float value) {
                uint8_t bytes[sizeof(float)];
                std::memcpy(bytes, &value, sizeof(float));
                for (size_t i = 0; i < sizeof(float); ++i) {
                    frame.push_back(bytes[i]);
                }
            };
            // send_x = -y_lidar2robot;
            // send_y = x_lidar2robot;

            // 世界坐标系下的 Robot 位姿
            float world_x   = x_lidar2robot;
            float world_y   = y_lidar2robot;
            float world_z   = z_lidar2robot;
            float world_yaw = euler_z_deg;   // 世界系 yaw（deg）

            // append_float(static_cast<float>(send_x));
            // append_float(static_cast<float>(send_y));
            // append_float(static_cast<float>(z_lidar2robot));
            // append_float(static_cast<float>(euler_z_deg));

            append_float(static_cast<float>(world_x));
            append_float(static_cast<float>(world_y));
            append_float(static_cast<float>(world_z));
            append_float(static_cast<float>(euler_z_deg));
            // 包尾
            frame.push_back(0xAA);
            frame.push_back(0xDD);

            // 打印前验证头部
            ROS_DEBUG("Frame[0]=0x%02X, Frame[1]=0x%02X, Frame[2]=0x%02X",
                      frame[0], frame[1], frame[2]);

            // 串口发送
            ser.flushOutput();
            ser.write(frame);

            // 调试输出
            std::ostringstream oss;
            oss << "Sent frame (" << frame.size() << " bytes): ";
            for (uint8_t b : frame) {
                oss << std::uppercase << std::setfill('0') << std::setw(2)
                    << std::hex << static_cast<int>(b) << " ";
            }
            ROS_INFO_STREAM(oss.str());

        } catch (tf2::TransformException &ex) {
            ROS_WARN("%s", ex.what());
        }

        rate.sleep();
    }

    ser.close();
    return 0;
}
