#include <System.h>
#include <opencv2/opencv.hpp>
#include <iostream>
#include <chrono>


static double now_sec()
{
using clock = std::chrono::steady_clock;
static const auto t0 = clock::now();
auto t = clock::now();
return std::chrono::duration_cast<std::chrono::duration<double>>(t - t0).count();
}


int main(int argc, char** argv)
{
if (argc < 4) {
std::cerr << "Usage: " << argv[0] << " path_to_vocabulary path_to_settings cam_index_or_path" << std::endl;
return 1;
}


std::string voc = argv[1];
std::string settings = argv[2];
std::string src = argv[3];


// Create SLAM system in MONOCULAR mode
ORB_SLAM3::System SLAM(voc, settings, ORB_SLAM3::System::MONOCULAR, true);


cv::VideoCapture cap;
if (src.size() == 1 && std::isdigit(src[0])) cap.open(std::stoi(src));
else cap.open(src);


if(!cap.isOpened()) {
std::cerr << "ERROR: cannot open camera/source: " << src << std::endl;
return 2;
}


// Optional: set resolution from YAML if present via OpenCV props
// (OpenCV may ignore these depending on backend)


cv::Mat frame, gray;
while (true)
{
if(!cap.read(frame) || frame.empty()) break;
if(frame.channels()==3) cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
else gray = frame;


double tstamp = now_sec();
SLAM.TrackMonocular(gray, tstamp);


// Show the camera image as a sanity check (Press q to quit)
cv::imshow("input", frame);
if (cv::waitKey(1) == 'q') break;
}


SLAM.Shutdown();
SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
SLAM.SaveTrajectoryTUM("CameraTrajectory.txt");
return 0;
}
