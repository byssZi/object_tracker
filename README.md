# object_tracker
卡尔曼滤波实现来源于项目 https://github.com/omerwase/LIDAR-Radar-Sensor-Fusion-UKF<br>
匈牙利匹配实现来源于项目 https://github.com/mcximing/hungarian-algorithm-cpp<br>
具体匹配融合跟踪逻辑请自行修改`objecttracker.h/.cpp`<br>
`main.cpp`说明了该如何使用该工程<br>
# Step1
```bash
mkdir build
cd build
cmake ..
make
```

# Step2
```bash
./object_tracker_node
```

