#include "object_tracker/objecttracker.h"



int main(int argc, char **argv)
{
    ObjectTracker tracker(4.0,1,1);  //初始化
    std::vector<Bndbox> detections;
    // 模拟一些检测结果
    Bndbox lidar_detection;
    lidar_detection.x = 1.0;//
    lidar_detection.y = 2.0;//
    lidar_detection.z = 0.0;//
    lidar_detection.width = 1.0;//
    lidar_detection.length = 1.0;//
    lidar_detection.height = 1.0;//
    lidar_detection.rotation = 0.0; // 旋转角度
    lidar_detection.score = 0.9; // 置信度
    lidar_detection.vx = 0.5; // 速度x
    lidar_detection.vy = 0.0; // 速度y
    lidar_detection.object_type = Bndbox::CAR;
    lidar_detection.sensor = Bndbox::LIDAR;


    Bndbox radar_detection;
    radar_detection.x = 1.5;
    radar_detection.y = 2.5;
    radar_detection.z = 0.0;
    radar_detection.width = 1.0;
    radar_detection.length = 1.0;
    radar_detection.height = 1.0;
    radar_detection.rotation = 0.1; // 旋转角度
    radar_detection.score = 0.8; // 置信度
    radar_detection.vx = 0.6; // 速度x
    radar_detection.vy = 0.1; // 速度y
    radar_detection.object_type = Bndbox::PERSON;
    radar_detection.sensor = Bndbox::RADAR;

    detections.push_back(lidar_detection);
    detections.push_back(radar_detection);

    tracker.ProcessMeasurement(detections);
    // 输出跟踪结果
    for (const auto& track : tracker.tracks_) {
        std::cout << "Track ID: " << track.id << ", Position: (" 
                  << track.Box.x << ", " << track.Box.y << "), "
                  << "Velocity: (" << track.Box.vx << ", " << track.Box.vy << ")"
                  << "Label: " << track.Box.object_type
                  << std::endl;
    }

    detections.clear();

     // 模拟一些检测结果
    Bndbox lidar_detection_2;
    lidar_detection_2.x = 1.1;
    lidar_detection_2.y = 2.0;
    lidar_detection_2.z = 0.0;
    lidar_detection_2.width = 1.0;
    lidar_detection_2.length = 1.0;
    lidar_detection_2.height = 1.0;
    lidar_detection_2.rotation = 0.0; // 旋转角度
    lidar_detection_2.score = 0.9; // 置信度
    lidar_detection_2.vx = 0.5; // 速度x
    lidar_detection_2.vy = 0.0; // 速度y
    lidar_detection_2.object_type = Bndbox::CAR;
    lidar_detection_2.sensor = Bndbox::LIDAR;

    detections.push_back(lidar_detection_2);

    tracker.ProcessMeasurement(detections);

    // 输出跟踪结果
    for (const auto& track : tracker.tracks_) {
        std::cout << "Track ID: " << track.id << ", Position: (" 
                  << track.Box.x << ", " << track.Box.y << "), "
                  << "Velocity: (" << track.Box.vx << ", " << track.Box.vy << ")"
                  << "Label: " << track.Box.object_type
                  << std::endl;
    }

    detections.clear();

      // 模拟一些检测结果
    Bndbox camera_detection;
    camera_detection.x = 1.05;
    camera_detection.y = 2.01;
    camera_detection.z = 0.0;
    camera_detection.width = 1.12;
    camera_detection.length = 1.03;
    camera_detection.height = 1.01;
    camera_detection.rotation = 0.0; // 旋转角度
    camera_detection.score = 0.9; // 置信度
    camera_detection.vx = 0.45; // 速度x
    camera_detection.vy = 0.0; // 速度y
    camera_detection.object_type = Bndbox::TRUCK;
    camera_detection.sensor = Bndbox::CAMERA;

    detections.push_back(camera_detection);

    tracker.ProcessMeasurement(detections);

    // 输出跟踪结果
    for (const auto& track : tracker.tracks_) {
        std::cout << "Track ID: " << track.id << ", Position: (" 
                  << track.Box.x << ", " << track.Box.y << "), "
                  << "Velocity: (" << track.Box.vx << ", " << track.Box.vy << ")"
                  << "Label: " << track.Box.object_type
                  << std::endl;
    }

    detections.clear();
   
    return 0;
}