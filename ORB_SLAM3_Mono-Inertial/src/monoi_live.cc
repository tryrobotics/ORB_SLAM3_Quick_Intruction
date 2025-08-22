#include <System.h>
#include <opencv2/opencv.hpp>
#include <thread>
#include <mutex>
#include <deque>
#include <atomic>
#include <iostream>

// Replace these two functions with your camera and IMU drivers.
static bool get_next_gray_frame(cv::Mat &gray, double &t_sec) {
    static cv::VideoCapture cap(0); // fix exposure, resolution outside
    if (!cap.isOpened()) return false;
    cv::Mat frame; if (!cap.read(frame)) return false;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    t_sec = 1e-3 * cv::getTickCount() / cv::getTickFrequency(); // rough timestamp
    return true;
}

struct ImuSample { double t; cv::Vec3f acc, gyro; };

// In real life, read from your IMU (e.g., serial, SPI, SDK callback)
static bool poll_imu(ImuSample &s) {
    // TODO: replace. Here we just say no data.
    return false;
}

int main(int argc, char **argv) {
    if (argc < 3) {
        std::cerr << "Usage: live path_to_vocabulary path_to_settings\n";
        return 1;
    }

    ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::IMU_MONOCULAR, true);

    std::deque<ImuSample> imu_buf;
    std::mutex m;
    std::atomic<bool> running{true};

    // IMU thread
    std::thread t_imu([&]{
        ImuSample s; while (running.load()) {
            if (poll_imu(s)) { std::lock_guard<std::mutex> lk(m); imu_buf.push_back(s);} 
            else std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    // Camera loop
    while (running.load()) {
        cv::Mat gray; double t_img;
        if (!get_next_gray_frame(gray, t_img)) break;

        // drain IMU up to t_img
        std::vector<ORB_SLAM3::IMU::Point> vImu;
        {
            std::lock_guard<std::mutex> lk(m);
            while (!imu_buf.empty() && imu_buf.front().t <= t_img) {
                auto s = imu_buf.front(); imu_buf.pop_front();
                vImu.emplace_back(cv::Point3f(s.acc[0], s.acc[1], s.acc[2]),
                                  cv::Point3f(s.gyro[0], s.gyro[1], s.gyro[2]), s.t);
            }
        }
        SLAM.TrackMonocular(gray, t_img, vImu);

        if (cv::waitKey(1) == 27) running.store(false);
    }

    running.store(false);
    t_imu.join();
    SLAM.Shutdown();
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
    SLAM.SaveTrajectoryEuRoC("CameraTrajectory.txt");
    return 0;
}
