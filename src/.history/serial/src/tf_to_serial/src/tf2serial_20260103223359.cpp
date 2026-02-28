#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <serial/serial.h>

#include <cmath>
#include <vector>
#include <cstring>
#include <sstream>
#include <iomanip>

// ================= 外参参数 =================
// LiDAR 在 Robot 坐标系下的位置与朝向
static constexpr float LIDAR_TX = 0.218f;      // m
static constexpr float LIDAR_TY = 0.239f;      // m
static constexpr float LIDAR_YAW_DEG = -180.0f;

// ================= 工具函数 =================
inline void lidarToRobotLocal(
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

inline void robotToWorld(
    float x_r, float y_r,
    float& x_w, float& y_w,
    float yaw_w_deg,
    float tx_w, float ty_w
) {
    float yaw = yaw_w_deg * M_PI / 180.0f;
    float c = cosf(yaw);
    float s = sinf(yaw);

    x_w = c * x_r - s * y_r + tx_w;
    y_w = s * x_r + c * y_r + ty_w;
}

// ================= 主程序 =================
int main(int argc, char** argv)
{
    ros::init(argc, argv, "tf_to_serial_clean");
    ros::NodeHandle nh;

    // ---------- 串口 ----------
    serial::Serial ser;
    ser.setPort("/dev/ttyUSB0");
    ser.setBaudrate(115200);
    ser.setTimeout(serial::Timeout::simpleTimeout(1000));
    ser.open();

    if (!ser.isOpen()) {
        ROS_ERROR("Failed to open serial port.");
        return -1;
    }
    ROS_INFO("Serial port opened.");

    // ---------- TF ----------
    tf2_ros::Buffer tfBuffer;
    tf2_ros::TransformListener tfListener(tfBuffer);

    ros::Rate rate(150.0);

    while (ros::ok()) {
        try {
            // ===== 1. 查询 World → Body =====
            geometry_msgs::TransformStamped tf =
                tfBuffer.lookupTransform("odomhf_init", "body_hf", ros::Time(0));

            double body_wx = tf.transform.translation.x;
            double body_wy = tf.transform.translation.y;
            double body_wz = tf.transform.translation.z;

            tf2::Quaternion q(
                tf.transform.rotation.x,
                tf.transform.rotation.y,
                tf.transform.rotation.z,
                tf.transform.rotation.w
            );

            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            double yaw_deg = yaw * 180.0 / M_PI;

            // ===== 2. LiDAR 原点在 Robot frame =====
            float lidar_rx, lidar_ry;
            lidarToRobotLocal(
                0.0f, 0.0f,
                lidar_rx, lidar_ry,
                LIDAR_TX, LIDAR_TY, LIDAR_YAW_DEG
            );

            // ===== 3. Robot → World =====
            float lidar_wx, lidar_wy;
            robotToWorld(
                lidar_rx, lidar_ry,
                lidar_wx, lidar_wy,
                yaw_deg,
                body_wx, body_wy
            );

            // ===== 4. 串口发送（World 坐标）=====
            std::vector<uint8_t> frame;
            frame.reserve(3 + 4 * sizeof(float) + 2);

            frame.push_back(0xFF);
            frame.push_back(0xFE);
            frame.push_back(0x01);

            auto append_float = [&](float v) {
                uint8_t b[4];
                std::memcpy(b, &v, 4);
                for (int i = 0; i < 4; ++i) frame.push_back(b[i]);
            };

            append_float(lidar_wx);
            append_float(lidar_wy);
            append_float(static_cast<float>(body_wz));
            append_float(static_cast<float>(yaw_deg));

            frame.push_back(0xAA);
            frame.push_back(0xDD);

            ser.write(frame);

            ROS_INFO("World pose: x=%.3f y=%.3f z=%.3f yaw=%.2f",
                     lidar_wx, lidar_wy, body_wz, yaw_deg);

        } catch (tf2::TransformException& ex) {
            ROS_WARN("%s", ex.what());
        }

        rate.sleep();
        ros::spinOnce();
    }

    ser.close();
    return 0;
}
