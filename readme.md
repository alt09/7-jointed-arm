# Canadarm3 Simulation

A personal robotics simulation project inspired by **Canadarm3**, the robotic arm being developed for the Lunar Gateway.

The goal of this project is to explore robotic arm modeling, kinematics, computer vision, and autonomous positioning using a simulated environment.

## How to Run

1. Clone the repository.
2. Install the required Python dependencies:

```bash
pip install -r requirements.txt
```
3. Run the simulation

```bash
python Main.py
```
## Features
- 3D robotic arm simulation using pybullet
- URDF robot model
- Stereo computer vision 
- 3D triangulation
- Triangulation error checking to reject unreliable measurements
- Automatic aiming toward a detected target
- OpenCV target detection
- Inverse kinematics
- Forward kinematics
- Position error checking
- Last-known-target tracking when the target is temporarily out of sight
- Trajectory generation 
- Feedback control using PD controller
- Test logging and data visualization
- System requirements documentation
- System architecture documentation
- Verification plan and verification report
- Automated documentation updates

## Demo 
![](/Media/Demo/Video_Project_2.gif)
## Reference Data:
- source: https://www.asc-csa.gc.ca/eng/iss/canadarm2/canadarm-canadarm2-canadarm3-comparative-table.asp 
- Length = 8.5m long arm 
- Mass = 1076kg
- Diameter = 23cm
- Composition = carbon fiber composite
- joint rotation = 358°(estimation)

## Estimated Simulation Configuration:
```
GATEWAY / BASE
    │
    │
    ▼
┌───────────────┐
│ SHOULDER      │
│ J1 J2 J3      │
└──────┬────────┘
       │
       │ 520 mm shoulder assembly
       │
       ▼
════════════════════════════════════
       BOOM A
       3,350 mm
════════════════════════════════════
       │
       ▼
   ┌─────────┐
   │ ELBOW   │
   │   J4    │
   └────┬────┘
        │
        │
════════════════════════════════════
       BOOM B
       3,450 mm
════════════════════════════════════
        │
        ▼
   ┌───────────────┐
   │ WRIST         │
   │ J5 J6 J7      │
   └──────┬────────┘
          │
          │ 300 mm
          ▼
     ┌─────────┐
     │   LEE   │
     │  HAND   │
     └─────────┘
```

## Note:
The dimensions and joint arrangements shown above are my estimates created only for this project. This project is intended as an educational simulation than a replica of the flight system 

## Technologies
- Python
- PyBullet
- NumPy
- OpenCV
- URDF
- Git 
- json
- csv


## What I Learned
- Coordinate frames and transformations
- Stereo vision and triangulation
- Computer vision with OpenCV
- URDF robot modeling
- Quaternions vs Euler angles
- Inverse kinematics
- Forward kinematics
- Numpy
- 3D triangulation
- Motion and control
- Validation
- Documentation 
- Management of json and csv files 

# Accuracy  
## Inverse kinematics
<!-- IK_GENERAL_START -->
- Number of tests: 10000 tests
- Reachable targets: 9361/10000 
- Reachable target success rate: 100.00%
- Max iterations reached: 639/10000 (6.39%)
<!-- IK_GENERAL_END -->
```The unreachable targets are most likely caused by physically impossible positions, such as targets located inside the robotic arm or singularities```

### Position
<!-- IK_POSE_START -->
- Max Position Error: 9.905090138602456e-05 m
- Min Position Error: 6.1272005551632145e-09 m
- Mean Position Error: 4.807889128030726e-05 m
<!-- IK_POSE_END --> 
### Orientation
<!-- IK_ORIENTATION_START -->
- Max Orientation Error: 9.999125135668851e-05 rad (0.005729081530118168 °)
- Min Orientation Error: 1.217315894170747e-06 rad (6.974712198305141e-05 °)
- Average Orientation Error: 4.830070662314941e-05 rad (0.002767428974553298 °)
<!-- IK_ORIENTATION_END -->

### Media
![image](/Media/Test/Kinematics/statistics/Kinematics_Test_Statistics(Orientation_Error).png)
![image](/Media/Test/Kinematics/statistics/Kinematics_Test_Statistics(Pose_Error).png)
![image](/Media/Test/Kinematics/Elapsed_Time_vs_Test_Number.png)
## Vision
### Set up

<!-- VISION_GENERAL_START -->
- Number of tests: 125 tests
- Successful tests: 123/125
- Failed tests: 2/125

<!-- VISION_GENERAL_END -->
- Object: sphere2.urdf
- change DETECT_COLOR_MIN Constant to [0, 0, 0] (to detect all colors)

```The error can depend on the shape of the object and where the centeroid is located. A circle and sphere are the best shapes to test the accuracy)```

### Error measurements
<!-- VISION_ERROR_START -->
- Max Position Error: 0.1286419651131267 m
- Min Position Error: 0.0090625097548517 m
- Mean Position Error: 0.04569506872180201 m
<!-- VISION_ERROR_END -->  

### Results 
<!-- VISION_RESULTS_START -->
The mean position error across accepted detections was approximately 4.57 cm. The maximum error of 12.86 cm.
<!-- VISION_RESULTS_END -->

Increasing the resolution of the camera increased the accuracy of the measurements, but it also made the simulation slower. 
Increasing more the resolution will only make the simulation slower and the accuracy will remain almost the same.

The primary limitation is the detection range. As the target moves farther away, the vision system becomes less reliable, resulting in missed detections and occasional large position errors.

### Media

![image](/Media/Test/Vision/Error_vs_Distance.png)
![image](/Media/Test/Vision/Elapsed_Time_vs_Iterations.png)
![image](/Media/Test/Vision/statistics/Vision_Test_Statistics(error).png)

# System Architecture

The system integrates stereo vision, custom kinematics, trajectory generation, and PD control in a PyBullet simulation environment.

```mermaid
flowchart TD
    subgraph V["Stereo Vision — Vision/opencv.py"]
        A["Left and Right Camera Images"]
        B["Target Detection"]
        C["Stereo Triangulation"]
        A --> B --> C
    end

       C -->|"3D Target Position"| D
    subgraph K["Kinematics and Motion Planning — Movement/"]
        D["Inverse Kinematics<br/>kinematics.py"]
        E["Trajectory Generation<br/>trajectory.py"]
        D -->|"Target Joint Angles"| E
    end

        E -->|"Desired Joint Positions<br/>and Velocities"| F
    subgraph CTRL["Feedback Control — Utils/pid.py"]
        F["PD Controller"]
        G["Joint Torque Commands"]
        F --> G
    end

    subgraph SIM["Simulation — sim.py / URDF/arm.urdf"]
        H["7-DOF Robotic Arm<br/>PyBullet"]
        I["Joint States<br/>Position and Velocity"]
        G --> H
        H --> I
    end

    I -->|"Actual Joint States"| F
    H -->|"Simulated Camera Images"| A

    subgraph LOG["Logging and Performance Analysis"]
        J["CSV Data Logging"]
        L["Performance Metrics<br/>Tracking Error<br/>Settling Time<br/>Position and Orientation Error"]
        M["Automated documentation updates"]
        J --> L --> M
    end

    H -.->|"Simulation Data"| J
    E -.->|"Desired Trajectory"| J

    classDef vision fill:#73ceff,stroke:#0000eb,color:#111827
    classDef planning fill:#f8ff73,stroke:#16a34a,color:#111827
    classDef control fill:#73ff7f,stroke:#ea580c,color:#111827
    classDef simulation fill:#f3e8ff,stroke:#9333ea,color:#111827
    classDef logging fill:#d83bf7,stroke:#6b7280,color:#111827

    class A,B,C vision
    class D,E planning
    class F,G control
    class H,I simulation
    class J,L,M logging
```

### Data Flow

1. **Perception:** Stereo camera images estimate the target 3D position.
2. **Kinematics:** The inverse kinematics calculates the joint configuration required to reach the target.
3. **Trajectory Planning:** The trajectory generator produces a time dependent joint references.
4. **Control:** The PD controller uses desired and actual joint states to calculate torque.
5. **Simulation:** PyBullet simulates the robot and provides joint states and cameras
6. **Evaluation:** Logged data is used to analyze accuracy, settling behavior, and system performance.