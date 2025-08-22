#include <System.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <thread>
#include <iostream>
#include "io_euroc.h"

using namespace std;

int main(int argc, char **argv) {
    if (argc < 5) {
        cerr << "Usage: euroc path_to_vocabulary path_to_settings cam0/data.csv imu/data.csv [cam0_folder]\n";
        return 1;
    }
    string vocab = argv[1];
    string settings = argv[2];
    string cam_csv = argv[3];
    string imu_csv = argv[4];
    string cam_folder = (argc>=6)? argv[5] : string();

    vector<string> img_paths; vector<double> img_ts;
    vector<ImuSample> imu;
    LoadEurocImages(cam_csv, cam_folder.empty()? string(): cam_folder, img_paths, img_ts);
    LoadEurocImu(imu_csv, imu);

    if (img_paths.size() != img_ts.size() || img_paths.empty()) {
        cerr << "Bad image list." << endl; return 2;
    }

    ORB_SLAM3::System SLAM(vocab, settings, ORB_SLAM3::System::IMU_MONOCULAR, true);

    // Iterate images, feed IMU up to each image time, then the image
    size_t imu_idx = 0;
    const double t0 = img_ts.front();
    auto wall_start = chrono::steady_clock::now();

    for (size_t i = 0; i < img_paths.size(); ++i) {
        double t_img = img_ts[i];
        cv::Mat im = cv::imread(img_paths[i], cv::IMREAD_UNCHANGED);
        if (im.empty()) { cerr << "Missing image: " << img_paths[i] << "\n"; continue; }
        if (im.channels()==3) cv::cvtColor(im, im, cv::COLOR_BGR2GRAY);
	
        // Gather IMU between last image and this image
        vector<ORB_SLAM3::IMU::Point> vImuMeas;
        while (imu_idx < imu.size() && imu[imu_idx].t <= t_img) {
            const auto &s = imu[imu_idx++];
            vImuMeas.emplace_back(cv::Point3f(s.acc[0], s.acc[1], s.acc[2]),
                                  cv::Point3f(s.gyro[0], s.gyro[1], s.gyro[2]), s.t);
        }
        std::cout << "Δt_img = " << (img_ts[i] - img_ts[i-1]) << " sec\n";
	std::cout << "Image " << i << " at " << t_img 
          << " has " << vImuMeas.size() << " IMU samples\n";

        SLAM.TrackMonocular(im, t_img, vImuMeas);

        // Optional: simulate real‑time playback at dataset rate
        double dataset_elapsed = t_img - t0;
        double wall_elapsed = chrono::duration<double>(chrono::steady_clock::now()-wall_start).count();
        if (dataset_elapsed > wall_elapsed) this_thread::sleep_for(chrono::duration<double>(dataset_elapsed - wall_elapsed));
    }

    SLAM.Shutdown();
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
    SLAM.SaveTrajectoryEuRoC("CameraTrajectory.txt");
    return 0;
}
