#include <System.h>
#include <opencv2/opencv.hpp>
#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <algorithm>

// Function to load image paths + timestamps
static void LoadImages(const std::string &dataset_dir,
                       const std::string &times_file,
                       std::vector<std::string> &vstrImages,
                       std::vector<double> &vTimeStamps)
{
    std::ifstream f(times_file);
    if(!f.is_open())
        throw std::runtime_error("Cannot open timestamps file: " + times_file);

    std::string line;
    std::getline(f, line); // skip header

    while (std::getline(f, line)) {
        if(line.empty() || line[0]=='#') continue;

        std::stringstream ss(line);
        std::string tns;
        std::getline(ss, tns, ',');   // timestamp [ns]

        double t = std::stod(tns) * 1e-9; // ns → seconds
        vTimeStamps.push_back(t);

        // filename is exactly the timestamp
        vstrImages.push_back(dataset_dir + "/data/" + tns + ".png");
    }
}


int main(int argc, char** argv)
{
    if(argc < 5) {
        std::cerr << "Usage: " << argv[0]
                  << " path_to_vocabulary path_to_settings cam0_folder cam0/data.csv"
                  << std::endl;
        return 1;
    }

    std::string voc = argv[1];
    std::string settings = argv[2];
    std::string cam0_dir = argv[3];
    std::string times_csv = argv[4];

    ORB_SLAM3::System SLAM(voc, settings, ORB_SLAM3::System::MONOCULAR, true);

    std::vector<std::string> vstrImages;
    std::vector<double> vTimestamps;
    LoadImages(cam0_dir, times_csv, vstrImages, vTimestamps);

    for(size_t i=0; i<vstrImages.size(); ++i) {
        cv::Mat im = cv::imread(vstrImages[i], cv::IMREAD_GRAYSCALE);
        if(im.empty()) {
            std::cerr << "Failed to load: " << vstrImages[i] << std::endl;
            continue;
        }
        SLAM.TrackMonocular(im, vTimestamps[i]);

        if(i+1 < vstrImages.size()) {
            double dt = vTimestamps[i+1] - vTimestamps[i];
            if(dt>0) cv::waitKey((int)std::min(1000.0*dt, 30.0));
        }
    }

    SLAM.Shutdown();
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
    SLAM.SaveTrajectoryTUM("CameraTrajectory.txt");
    return 0;
}

