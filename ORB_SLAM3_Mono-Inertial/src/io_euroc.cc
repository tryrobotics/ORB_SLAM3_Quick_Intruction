#include "io_euroc.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <algorithm>

static bool parse_csv_line(const std::string &line, std::vector<std::string> &cols) {
    cols.clear();
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) cols.push_back(item);
    return !cols.empty();
}

void LoadEurocImages(const std::string &cam_csv, const std::string &cam_folder,
                     std::vector<std::string> &image_paths, std::vector<double> &timestamps) {
    std::ifstream f(cam_csv);
    if (!f.is_open()) throw std::runtime_error("Cannot open: " + cam_csv);

    std::string line; std::vector<std::string> cols;
    // skip header lines starting with '#'
    while (std::getline(f, line)) { if (line.size() && line[0] != '#') break; }
    do {
        if (!parse_csv_line(line, cols)) continue;
        // EuRoC timestamps are in nanoseconds
        long long t_ns = std::stoll(cols[0]);
        double t = t_ns * 1e-9;
        timestamps.push_back(t);
        // filename usually equals timestamp.png
        image_paths.push_back(cam_folder + "/" + cols[0] + ".png");
    } while (std::getline(f, line));
}

void LoadEurocImu(const std::string &imu_csv, std::vector<ImuSample> &imu) {
    std::ifstream f(imu_csv);
    if (!f.is_open()) throw std::runtime_error("Cannot open: " + imu_csv);

    std::string line; std::vector<std::string> cols;
    while (std::getline(f, line)) {
        if (line.size() == 0 || line[0] == '#') continue;
        if (!parse_csv_line(line, cols)) continue;
        // time[ns], w_x, w_y, w_z, a_x, a_y, a_z
        double t = std::stoll(cols[0]) * 1e-9;
        ImuSample s;
        s.t = t;
        s.gyro = cv::Vec3f(std::stof(cols[1]), std::stof(cols[2]), std::stof(cols[3]));
        s.acc  = cv::Vec3f(std::stof(cols[4]), std::stof(cols[5]), std::stof(cols[6]));
        imu.push_back(s);
    }
    std::sort(imu.begin(), imu.end(), [](const ImuSample&a, const ImuSample&b){return a.t<b.t;});
}
