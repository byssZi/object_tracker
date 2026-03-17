#include "object_tracker/objecttracker.h"
// Out-of-class definitions for static constexpr members (C++11 要求)
constexpr float ObjectTracker::kMinDistanceThreshold;
constexpr float ObjectTracker::kMaxDistanceThreshold;
constexpr float ObjectTracker::kDefaultDistanceThreshold;

constexpr int ObjectTracker::kMinMaxMissedCount;
constexpr int ObjectTracker::kMaxMaxMissedCount;
constexpr int ObjectTracker::kDefaultMaxMissedCount;

constexpr int ObjectTracker::kMinMinBirthCount;
constexpr int ObjectTracker::kMaxMinBirthCount;
constexpr int ObjectTracker::kDefaultMinBirthCount;

ObjectTracker::ObjectTracker(float distance_threshold,
                             int max_missed_count,
                             int min_birth_count) { 
    // 验证并限制 distance_threshold
    if (distance_threshold < kMinDistanceThreshold || distance_threshold > kMaxDistanceThreshold) {
        std::cerr << "ObjectTracker: distance_threshold out of range, clamping to ["
                  << kMinDistanceThreshold << ", " << kMaxDistanceThreshold << "]\n";
    }
    distance_threshold_ = std::max(kMinDistanceThreshold,
                                   std::min(distance_threshold, kMaxDistanceThreshold));

    // 验证并限制 max_missed_count
    if (max_missed_count < kMinMaxMissedCount || max_missed_count > kMaxMaxMissedCount) {
        std::cerr << "ObjectTracker: max_missed_count out of range, clamping to ["
                  << kMinMaxMissedCount << ", " << kMaxMaxMissedCount << "]\n";
    }
    max_missed_count_ = std::max(kMinMaxMissedCount,
                                 std::min(max_missed_count, kMaxMaxMissedCount));

    // 验证并限制 min_birth_count
    if (min_birth_count < kMinMinBirthCount || min_birth_count > kMaxMinBirthCount) {
        std::cerr << "ObjectTracker: min_birth_count out of range, clamping to ["
                  << kMinMinBirthCount << ", " << kMaxMinBirthCount << "]\n";
    }
    min_birth_count_ = std::max(kMinMinBirthCount,
                                std::min(min_birth_count, kMaxMinBirthCount));
}

void ObjectTracker::ProcessMeasurement(const vector<Bndbox>& detections) { 
    vector<Track> tracks(tracks_);
    std::vector<bool> track_matched(tracks.size(), false);   // 追踪结果是否匹配
    // 检测结果
    vector<Bndbox> all_detections = detections;
    // 数据关联
    vector<int> assignments(all_detections.size(), -1);
    if(assignments.empty()) {return;}
    AssociateDetectionsToTracks(all_detections, assignments, tracks);
    std::vector<Bndbox> matched_detections;
    std::vector<Bndbox> unmatched_detections;
    std::vector<Track> unmatched_tracks;

    for (int i = 0; i < static_cast<int>(assignments.size()); ++i) {
        if (assignments[i] >= 0 && assignments[i] < track_matched.size()) {
            // 检测结果匹配到跟踪结果
            matched_detections.push_back(all_detections[i]);
            track_matched[assignments[i]] = true; // 对应的track已匹配tracks[assignments[i]]与all_detections[i]是匹配上的
            switch(all_detections[i].sensor){
                case Bndbox::LIDAR:
                {
                    TrackLidarUpdate(tracks[assignments[i]], all_detections[i]);
                    break;
                }
                case Bndbox::RADAR:
                {
                    TrackRadarUpdate(tracks[assignments[i]], all_detections[i]);
                    break;
                }
                case Bndbox::CAMERA:
                {
                    TrackCameraUpdate(tracks[assignments[i]], all_detections[i]);
                    break;
                }
            }
        } else {
            // 检测结果未匹配到跟踪结果
            unmatched_detections.push_back(all_detections[i]);
        }
    }

    // 检查哪些跟踪结果未匹配到检测结果
    if (tracks.size() > 0) {
        for (int i = 0; i < static_cast<int>(tracks.size()); ++i) {
            if (tracks[i].birth_count > min_birth_count_) {
                tracks[i].is_pub = true;
                tracks[i].birth_count = 0;
            }
            if (!track_matched[i]) {//!track_matched[i]表示tracks[i]没匹配上
                unmatched_tracks.push_back(tracks[i]);
                tracks[i].missed_count++;
            }
            else {
                tracks[i].birth_count++;
            }
        }
    }
    std::cout<< "detections num = "<< all_detections.size() <<std::endl;
    std::cout<< "tracks num = "<< tracks.size() <<std::endl;
    std::cout<< "matched_detections_tracks num = "<< matched_detections.size() <<std::endl;
    std::cout<< "unmatched_detections num = "<< unmatched_detections.size() <<std::endl;
    std::cout<< "unmatched_tracks num = "<< unmatched_tracks.size() <<std::endl;

    // 创建新的跟踪目标
    CreateNewTracks(unmatched_detections, tracks);
    // 移除死掉的跟踪目标
    RemoveDeadTracks(tracks);
    tracks_.assign(tracks.begin(), tracks.end());
}

void ObjectTracker::AssociateDetectionsToTracks(const vector<Bndbox>& detections, vector<int>& assignments, vector<Track>& tracks) {
    size_t num_tracks = tracks.size();
    size_t num_detections = detections.size();
    if (static_cast<int>(num_tracks) == 0 || static_cast<int>(num_detections) == 0) {
        return;
    }

    // 创建二维向量 cost_matrix
    vector<vector<double>> cost_matrix(num_tracks, vector<double>(num_detections, 0.0));

    for (size_t i = 0; i < num_tracks; ++i) {
        for (size_t j = 0; j < num_detections; ++j) {
            const float dx = tracks[i].Box.x - detections[j].x;
            const float dy = tracks[i].Box.y - detections[j].y;
            const float dz = tracks[i].Box.z - detections[j].z;
            const float dis = sqrt(dx * dx + dy * dy + dz * dz); // 根据欧几里德距离创建
            const float a_max_dim = std::max(tracks[i].Box.length, std::max(tracks[i].Box.width, tracks[i].Box.height));
            const float b_max_dim = std::max(detections[j].length, std::max(detections[j].width, detections[j].height));
            const float ctr_dis = dis / std::min(a_max_dim, b_max_dim);
            cost_matrix[i][j] = ctr_dis;
        }
    }

    HungarianAlgorithm hungarian;
    vector<int> assignment;
    double cost = hungarian.Solve(cost_matrix, assignment);

    for (int i = 0; i < static_cast<int>(assignment.size()); ++i) {
        if (assignment[i] >= 0 && cost_matrix[i][assignment[i]] < distance_threshold_) {
            assignments[assignment[i]] = i;
        }
    }
}

void ObjectTracker::CreateNewTracks(const vector<Bndbox>& unmatched_detections, vector<Track>& tracks) {
    if (unmatched_detections.empty()) {return;}
    for (const auto& detection : unmatched_detections) {
        Track new_track;
        new_track.ukf = UKF();
        new_track.id = id_manager_.allocateID(); // 设置ID
        new_track.missed_count = 0; // 初始化未检测到次数
        new_track.Box = detection;
        new_track.birth_count = 0; // 初始化匹配到次数
        new_track.is_pub = false;
        new_track.is_warning = false;
        new_track.sizekf.process(detection.length, detection.width, detection.height);//!!!!!!!!!!后添加功能

        MeasurementPackage meas_package;
        auto now = std::chrono::high_resolution_clock::now();
        auto duration = now.time_since_epoch();
        meas_package.timestamp_= std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
        switch(detection.sensor){
            case Bndbox::LIDAR:
            {
                new_track.lidar_associated = true;
                new_track.radar_associated = false;
                new_track.camera_associated = false;

                meas_package.sensor_type_ = MeasurementPackage::LASER; // 使用激光雷达进行初始化
                meas_package.raw_measurements_ = VectorXd(2);
                meas_package.raw_measurements_ << detection.x, detection.y;

                new_track.ukf.ProcessMeasurement(meas_package);
                break;
            }
            case Bndbox::RADAR:
            {
                new_track.lidar_associated = false;
                new_track.radar_associated = true;
                new_track.camera_associated = false;

                double rho, phi, rho_dot;
                rho = sqrt(detection.x * detection.x + detection.y * detection.y);
                phi = atan2(detection.y, detection.x);
                rho_dot = (detection.x * detection.vx + detection.y * detection.vy) / rho;

                meas_package.sensor_type_ = MeasurementPackage::RADAR; // 使用毫米波雷达进行初始化
                meas_package.raw_measurements_ = VectorXd(3);
                meas_package.raw_measurements_ << rho, phi, rho_dot;

                new_track.ukf.ProcessMeasurement(meas_package);
                break;
            }
            case Bndbox::CAMERA:
            {
                new_track.lidar_associated = false;
                new_track.radar_associated = false;
                new_track.camera_associated = true;

                meas_package.sensor_type_ = MeasurementPackage::CAMERA; // 使用相机进行初始化
                meas_package.raw_measurements_ = VectorXd(2);
                meas_package.raw_measurements_ << detection.x, detection.y;

                new_track.ukf.ProcessMeasurement(meas_package);
                break;
            }
        }
        VectorXd gt_values(4);
    	gt_values(0) = detection.x;
    	gt_values(1) = detection.y;
        new_track.ground_truth.push_back(gt_values);

        VectorXd estimate(4);
    	double p_x = new_track.ukf.x_(0);
    	double p_y = new_track.ukf.x_(1);
    	estimate(0) = p_x;
    	estimate(1) = p_y; 
        new_track.estimations.push_back(estimate);

        tracks.push_back(new_track);
    }
}

void ObjectTracker::RemoveDeadTracks(vector<Track>& tracks) {
    if (tracks.empty()) {return;}
    std::vector<int> to_delete;

    for (int i = 0; i < static_cast<int>(tracks.size()); ++i) {
        if (tracks[i].missed_count >= max_missed_count_) {
            id_manager_.recycleID(tracks[i].id);
            to_delete.push_back(i);
        }
    }

    // 从后往前删除，保证 vector 下标安全
    for (int i = (static_cast<int>(to_delete.size()) - 1); i >= 0; --i) {
        int index = to_delete[i];
        tracks.erase(tracks.begin() + index);
    }

}

VectorXd ObjectTracker::CalculateRMSE(const vector<VectorXd> &estimations, const vector<VectorXd> &ground_truth) {
    return tools.CalculateRMSE(estimations, ground_truth);
}

void ObjectTracker::TrackLidarUpdate(Track& track, const Bndbox& detection){
    // 更新已存在的跟踪目标
    MeasurementPackage meas_package;
    meas_package.sensor_type_ = MeasurementPackage::LASER;
    meas_package.raw_measurements_ = VectorXd(2);
    meas_package.raw_measurements_ << detection.x, detection.y;
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = now.time_since_epoch();
    meas_package.timestamp_= std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
    track.ukf.ProcessMeasurement(meas_package);//!!!!!!!!!!后添加功能

    track.missed_count = 0; // 重置未检测到次数
    track.lidar_associated = true; // 激光雷达匹配到过

    double p_x = track.ukf.x_(0);
    double p_y = track.ukf.x_(1);
    double yaw = track.ukf.x_(3); 
    double v = track.ukf.x_(2);
    double v_x = cos(yaw)*v;
    double v_y = sin(yaw)*v;

    VectorXd gt_values(4);
    gt_values(0) = detection.x;
    gt_values(1) = detection.y;
    track.ground_truth.push_back(gt_values);

    VectorXd estimate(4);
    estimate(0) = p_x;
    estimate(1) = p_y; 
    track.estimations.push_back(estimate);
    if(track.estimations.size() > 10){
        track.estimations.erase(track.estimations.begin());
    }
    if(track.ground_truth.size() > 10){
        track.ground_truth.erase(track.ground_truth.begin());
    }
    VectorXd RMSE = CalculateRMSE(track.estimations, track.ground_truth);
    if(RMSE(0) < 1.0 && RMSE(1) < 1.0){
        track.is_warning = false;
    } else {
        track.is_warning = true;
    }
    track.Box.x = p_x;//ukf更新
    track.Box.y = p_y;//ukf更新
    track.Box.z = detection.z;//检测更新
    track.sizekf.process(detection.length, detection.width, detection.height);//!!!!!!!!!!后添加功能
    Eigen::Vector3d size = track.sizekf.x_;//!!!!!!!!!!后添加功能
    track.Box.width = size(1);//检测更新//!!!!!!!!!!后添加功能
    track.Box.length = size(0);//检测更新//!!!!!!!!!!后添加功能
    track.Box.height = size(2);//检测更新//!!!!!!!!!!后添加功能
    track.Box.rotation = detection.rotation;//检测更新
    if(!track.radar_associated){
        track.Box.vx = v_x;//毫米波雷达没匹配到过，ukf更新
        track.Box.vy = v_y;//毫米波雷达没匹配到过，ukf更新
    } else if(!track.camera_associated){
        track.Box.object_type = detection.object_type;//摄像头没匹配到过，检测更新
    } else{
        /* do nothing */
    }
    track.Box.sensor = Bndbox::LIDAR;
}

void ObjectTracker::TrackRadarUpdate(Track& track, const Bndbox& detection){
    // 更新已存在的跟踪目标
    MeasurementPackage meas_package;
    meas_package.sensor_type_ = MeasurementPackage::RADAR;
    meas_package.raw_measurements_ = VectorXd(3);
    double rho, phi, rho_dot;
    rho = sqrt(detection.x * detection.x + detection.y * detection.y);
    phi = atan2(detection.y, detection.x);
    rho_dot = (detection.x * detection.vx + detection.y * detection.vy) / rho;
    meas_package.raw_measurements_ << rho, phi, rho_dot;
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = now.time_since_epoch();
    meas_package.timestamp_= std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
    track.ukf.ProcessMeasurement(meas_package);
    track.missed_count = 0; // 重置未检测到次数
    track.radar_associated = true; // 毫米波雷达匹配到过

    double p_x = track.ukf.x_(0);
    double p_y = track.ukf.x_(1);
    double yaw = track.ukf.x_(3); 
    double v = track.ukf.x_(2);
    double v_x = cos(yaw)*v;
    double v_y = sin(yaw)*v;

    VectorXd gt_values(4);
    gt_values(0) = detection.x;
    gt_values(1) = detection.y;
    track.ground_truth.push_back(gt_values);

    VectorXd estimate(4);
    estimate(0) = p_x;
    estimate(1) = p_y; 
    track.estimations.push_back(estimate);
    if(track.estimations.size() > 10){
        track.estimations.erase(track.estimations.begin());
    }
    if(track.ground_truth.size() > 10){
        track.ground_truth.erase(track.ground_truth.begin());
    }
    VectorXd RMSE = CalculateRMSE(track.estimations, track.ground_truth);
    if(RMSE(0) < 1.0 && RMSE(1) < 1.0){
        track.is_warning = false;
    } else {
        track.is_warning = true;
    }

    track.Box.x = p_x;//ukf更新
    track.Box.y = p_y;//ukf更新
    track.Box.vx = detection.vx;//检测更新
    track.Box.vy = detection.vy;//检测更新
    if(!track.lidar_associated){
        track.Box.z = detection.z;//激光雷达没匹配到过，检测更新
        track.sizekf.process(detection.length, detection.width, detection.height);//!!!!!!!!!!后添加功能
        Eigen::Vector3d size = track.sizekf.x_;//!!!!!!!!!!后添加功能
        track.Box.width = size(1);//检测更新//!!!!!!!!!!后添加功能
        track.Box.length = size(0);//检测更新//!!!!!!!!!!后添加功能
        track.Box.height = size(2);//检测更新//!!!!!!!!!!后添加功能
        track.Box.rotation = detection.rotation;//激光雷达没匹配到过，检测更新
    } else if(!track.camera_associated){
        track.Box.object_type = detection.object_type;//摄像头没匹配到过，检测更新
    } else{
        /* do nothing */
    }
    track.Box.sensor = Bndbox::RADAR;
}

void ObjectTracker::TrackCameraUpdate(Track& track, const Bndbox& detection){
    // 更新已存在的跟踪目标
    MeasurementPackage meas_package;
    meas_package.sensor_type_ = MeasurementPackage::CAMERA;
    meas_package.raw_measurements_ = VectorXd(2);
    meas_package.raw_measurements_ << detection.x, detection.y;
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = now.time_since_epoch();
    meas_package.timestamp_= std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
    track.ukf.ProcessMeasurement(meas_package);
    track.missed_count = 0; // 重置未检测到次数
    track.camera_associated = true; // 摄像头匹配到过

    double p_x = track.ukf.x_(0);
    double p_y = track.ukf.x_(1);
    double yaw = track.ukf.x_(3); 
    double v = track.ukf.x_(2);
    double v_x = cos(yaw)*v;
    double v_y = sin(yaw)*v;

    VectorXd gt_values(4);
    gt_values(0) = detection.x;
    gt_values(1) = detection.y;
    track.ground_truth.push_back(gt_values);

    VectorXd estimate(4);
    estimate(0) = p_x;
    estimate(1) = p_y; 
    track.estimations.push_back(estimate);
    if(track.estimations.size() > 10){
        track.estimations.erase(track.estimations.begin());
    }
    if(track.ground_truth.size() > 10){
        track.ground_truth.erase(track.ground_truth.begin());
    }
    VectorXd RMSE = CalculateRMSE(track.estimations, track.ground_truth);
    if(RMSE(0) < 1.0 && RMSE(1) < 1.0){
        track.is_warning = false;
    } else {
        track.is_warning = true;
    }

    track.Box.x = p_x;//ukf更新
    track.Box.y = p_y;//ukf更新
    track.Box.object_type = detection.object_type;//检测更新
    if(!track.lidar_associated){
        track.Box.z = detection.z;//激光雷达没匹配到过，检测更新
        track.sizekf.process(detection.length, detection.width, detection.height);//!!!!!!!!!!后添加功能
        Eigen::Vector3d size = track.sizekf.x_;//!!!!!!!!!!后添加功能
        track.Box.width = size(1);//检测更新//!!!!!!!!!!后添加功能
        track.Box.length = size(0);//检测更新//!!!!!!!!!!后添加功能
        track.Box.height = size(2);//检测更新//!!!!!!!!!!后添加功能
        track.Box.rotation = detection.rotation;//激光雷达没匹配到过，检测更新
    } else if(!track.radar_associated){
        track.Box.vx = v_x;//毫米波雷达没匹配到过，ukf更新
        track.Box.vy = v_y;//毫米波雷达没匹配到过，ukf更新
    } else{
        /* do nothing */
    }
    track.Box.sensor = Bndbox::CAMERA;
}
