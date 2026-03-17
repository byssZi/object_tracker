#ifndef OBJECTTRACKER_H
#define OBJECTTRACKER_H

#include <vector>
#include <string>
#include <iostream>
#include <chrono>
#include <algorithm>
#include "Eigen/Dense"
#include "ukf.h"
#include "Hungarian.h"
#include <mutex>
#include "IDManager.h"
#include "tools.h"
#include "size_kf.h"//!!!!!!!!!!后添加功能

using namespace std;
using Eigen::MatrixXd;
using Eigen::VectorXd;


struct Bndbox {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float width = 0.0f;
    float length = 0.0f;
    float height = 0.0f;
    float rotation = 0.0f;
    float vx = 0.0f;
    float vy = 0.0f;
    float score = 0.0f;
    int label = -1;

    enum ObjectType {
        PERSON,
        CAR,
        TRUCK,
        BUS,
        BYCICLE,
        MOTOCYCLE,
        OTHER,
        NONE
    } object_type = NONE;

    enum Sensor{
        LIDAR,
        RADAR,
        CAMERA
    } sensor = LIDAR;

    Bndbox() = default;

    Bndbox(float x_, float y_, float z_, float width_, float length_, float height_,
           float rotation_, float vx_, float vy_, float score_, int label_,
           ObjectType object_type_, Sensor sensor_)
        : x(x_), y(y_), z(z_), width(width_), length(length_), height(height_),
          rotation(rotation_), vx(vx_), vy(vy_), score(score_), label(label_),
          object_type(object_type_), sensor(sensor_) {}
};

// 跟踪目标结构体
struct Track {
    Bndbox Box;
    UKF ukf;
    int id;
    int missed_count; // 记录未检测到的次数
    int birth_count; // 匹配到记录次数才会发布
    bool is_pub;
    bool lidar_associated;
    bool radar_associated;
    bool camera_associated;
    bool is_warning;
    vector<VectorXd> estimations;
    vector<VectorXd> ground_truth;
    SizeKF sizekf;//!!!!!!!!!!后添加功能
};

// 用于跟踪的管理类
class ObjectTracker {
public:
    // 构造函数：带默认参数（可无参构造）
    ObjectTracker() = default;
    ObjectTracker(float distance_threshold = kDefaultDistanceThreshold,
                  int max_missed_count = kDefaultMaxMissedCount,
                  int min_birth_count = kDefaultMinBirthCount);
    void ProcessMeasurement(const vector<Bndbox>& detections);
    vector<Track> tracks_; //在匹配池中处理

private:

    // 默认值与范围常量
    static constexpr float kDefaultDistanceThreshold = 1.0f;
    static constexpr float kMinDistanceThreshold = 0.1f;
    static constexpr float kMaxDistanceThreshold = 3.0f;

    static constexpr int kDefaultMaxMissedCount = 4;
    static constexpr int kMinMaxMissedCount = 2;
    static constexpr int kMaxMaxMissedCount = 10;

    static constexpr int kDefaultMinBirthCount = 2;
    static constexpr int kMinMinBirthCount = 1;
    static constexpr int kMaxMinBirthCount = 5;

    IDManager id_manager_;    
    float distance_threshold_;
    int max_missed_count_; // 最大未检测到次数
    int min_birth_count_; // 最小匹配创建次数
    Tools tools;
    void AssociateDetectionsToTracks(const vector<Bndbox>& detections, vector<int>& assignments,  vector<Track>& tracks);
    void CreateNewTracks(const vector<Bndbox>& unmatched_detections, vector<Track>& tracks);
    void RemoveDeadTracks(vector<Track>& tracks);
    VectorXd CalculateRMSE(const vector<VectorXd> &estimations, const vector<VectorXd> &ground_truth);
    void TrackLidarUpdate(Track& track, const Bndbox& detection);
    void TrackRadarUpdate(Track& track, const Bndbox& detection);
    void TrackCameraUpdate(Track& track, const Bndbox& detection);
};

#endif