#pragma once
#include <string>
#include <vector>
#include <opencv2/core.hpp>

struct ImuSample {
    double t;            // seconds
    cv::Vec3f acc;       // m/s^2
    cv::Vec3f gyro;      // rad/s
};

// Load EuRoC cam0 images & timestamps
void LoadEurocImages(const std::string &cam_csv,
                     const std::string &cam_folder,
                     std::vector<std::string> &image_paths,
                     std::vector<double> &timestamps);

// Load EuRoC IMU
void LoadEurocImu(const std::string &imu_csv,
                  std::vector<ImuSample> &imu);
