# Real-world ground-robot / low-viewpoint RGB-D datasets for validating an RGB-D SLAM + Gaussian-splatting SLAM benchmark

Context: our target platform is a wheeled robot with a RealSense D435i at roughly 10 cm above the floor. Date: December 2026. Legend: **[V]** means verified from the primary source during this research. **[E]** means an estimate. **[U]** means unverified (from background knowledge only, or a secondary source). Fill in or check any [U] item before you publish.

### Table-ready summary

| Dataset | Citation | Platform | RGB-D sensor | Camera height | Environments | Sequences / length | Ground truth (accuracy) | Dense GT geometry? | License | Suitability for ~10 cm D435i |
|---|---|---|---|---|---|---|---|---|---|---|
| OpenLORIS-Scene | Shi et al., ICRA 2020, pp. 3139-3145, arXiv:1911.05603, https://lifelong-robotic-vision.github.io/dataset/scene | Segway Deliverybot S1 (Gaussian Scrubber 75 for market) [V] | RealSense D435i (RGB-D+IMU) + T265 [V] | "about one meter" [V] | office, corridor, home, cafe, market [V] | 22 seq., 2244 s total [V] | OptiTrack MCS 240 Hz (office); 2D LiDAR SLAM (Hokuyo UTM-30LX / RS-LiDAR-16) for others, about 3 cm ATE vs. MCS [V] | No (trajectories only) [V, implied] | open-source license file on site, terms not read [U] | Same sensor, but camera ~10x higher. Good for checking the D435i depth/IMU pipeline, not the low viewpoint |
| TUM RGB-D, Robot SLAM (fr2/pioneer_360, pioneer_slam, slam2, slam3) | Sturm et al., IROS 2012, https://cvg.cit.tum.de/data/datasets/rgbd-dataset | ActivMedia Pioneer 3 [V] | Microsoft Kinect v1, 640x480 at 30 Hz [V] | not stated [V]. Estimate ~0.4-0.6 m (Kinect on top of a Pioneer 3) [E] | industrial hall, 10x12 m. Search-and-rescue mock-up with office containers and boxes [V] | 4 seq.: 73 s, 156 s, 116 s, 112 s. 0.16-0.26 m/s, ~12-13 deg/s [V] | MotionAnalysis MCS, 8 Raptor-E cameras. Rod-length std. dev. 1.96 mm [V] | No [V via survey] | CC BY 4.0 (website); the paper says CC-BY 3.0 [V] | Canonical wheeled-robot RGB-D baseline with mm-level GT. Viewpoint higher than ours. The hall is large, so depth is often out of range |
| M2DGR | Yin et al., IEEE RA-L 7(2):2266-2273, 2021/2022, https://github.com/SJTU-ViSYS/M2DGR | GAEA ground robot [V] | RealSense D435i, 640x480 at 15 Hz [V] | not stated in README [U] | outdoor street/circle/gate/walk; indoor hall/door/lift/room/room-dark [V] | 36 seq., ~1.2 TB [V] | RTK/INS outdoors; Leica MS60 laser tracker (1 mm + 1.5 ppm); Vicon Vero 2.2 MCS (1 mm) indoors [V] | No [U] | MIT, academic use [V] | Same sensor and mm-level indoor GT. Camera height unknown |
| Ground-Challenge | Yin et al., ROBIO 2023, arXiv:2307.03890, https://github.com/sjtuyinjie/ground-challenge | custom ground robot, AgileX odometry [V] | RealSense D435i, 640x480 at 15 Hz [V] | not stated [V]. Lower than typical ("ground-around images" per ES-Gaussian) but higher than Dreame-SR [V qualitative] | darkroom, occlusion, office, room, motion blur, wall, hall, loop, rough road, corridor, rotation, static, slope [V] | 36 seq., ~1780 m, 2681.6 s, 78.8 GB [V] | not described. Repo has a "psudo_gt" folder [V] | No | MIT [V] | Same sensor plus corner cases. GT quality unclear |
| M3DGR (Ground-Fusion++) | Zhang, ..., J. Yin, IROS 2025, arXiv:2507.08364, https://github.com/sjtuyinjie/M3DGR | wheeled ground robot [V] | RealSense D435i at 15 Hz [V] | not stated [V] | 12 scenario types incl. dark, dynamic, corridor, elevator, grass, GNSS-denied [V] | 32 seq., ~11.9 km, ~4.1 h, 225 GB (some not yet released) [V] | RTK (0.8 cm H / 1.5 cm V), OptiTrack MCS (1 mm), ArUco [V] | No [U] | MIT [V] | Same sensor. Mostly outdoor and long sequences |
| VCU-RVI | Zhang, Jin, Ye, IROS 2020, https://vcu-rvi-dataset.github.io | wheeled robot (+ handheld) [V] | Occipital Structure Core RGB-D + IMU, 640x480 at 30 Hz, IMU 100 Hz [V] | not stated [U] | indoor lab, corridor [V] | 39 seq. total (handheld + wheeled) [V] | MCS in lab [U] | No [U] | not found [U] | Wheeled RGB-D-inertial data. Low IMU excitation is a known issue |
| PUT WiFiBot indoor RGB-D | Poznan Univ. of Technology, ACIVS 2013 (Springer LNCS); extension MVA 2016 (doi:10.1007/s00138-016-0802-6), https://putvision.github.io/dataset/indoor-rgbd-dataset-robot-navigation | WiFiBot (small wheeled robot) [V] | Kinect v1 (2013); Kinect v1 + v2 (2016) [V] | not found. WiFiBot is small, so likely <0.5 m [E] | indoor lab with added objects [V] | not found [U] | overhead calibrated cameras, 100 ms rate, <1 ms sync [V] | No | free for research/hobby [V] | Possibly a low viewpoint. Old sensors |
| Dreame-SR | Chen, Zeng, Li, Deng, Yan, Zhao, "ES-Gaussian", arXiv:2410.06613 (2024; ICRA 2025 submission suggested by figure filenames [U]) | low-cost floor robots (sweeping robot type) [V] | **RGB only** (no depth), 672x504, 75 deg FOV, ~5 Hz, plus single-line LDS [V] | **< 5 cm** [V] | living rooms, bedrooms, office, whole house [V] | 11 scenes, ~10k-15k frames each [V] | poses from 2D LiDAR SLAM (Cartographer-style), claimed error < 2 mm, no independent GT [V] | No (LDS points only) | public release not stated [V] | Closest real data to our viewpoint. No depth and unclear availability |
| Bonn RGB-D Dynamic | Palazzolo et al. (ReFusion), IROS 2019, https://www.ipb.uni-bonn.de/data/rgbd-dynamic-dataset | handheld [U] | ASUS Xtion Pro LIVE [V] | handheld height [U] | lab with dynamic people [V] | 24 dynamic + 2 static seq. [V] | OptiTrack Prime 13 (<0.2 cm / 0.5 deg per survey) [V] | **Yes**: Leica BLK360 TLS cloud, 394 M points (54.7 M subsampled) [V] | not checked [U] | Not a ground robot. Useful as a dense-geometry reference |
| CoRBS | Wasenmüller, Meyer, Stricker, WACV 2016, http://corbs.dfki.uni-kl.de | handheld Kinect v2 [V/U] | Kinect v2 [V] | handheld [U] | 4 scenes (objects) [V] | 20 seq. [V] | external MCS, sub-mm [V] | **Yes**: structured-light 3D scanner models [V] | not checked [U] | Not a ground robot. Reconstruction-accuracy reference |
| ETH3D SLAM | Schöps, Sattler, Pollefeys, CVPR 2019 (BAD SLAM), https://www.eth3d.net/slam_datasets | handheld rig [U] | global-shutter stereo + active depth, IMU [V partial] | handheld [U] | indoor/outdoor [U] | ~60+ train/test seq. [U] | MCS for indoor sequences (secondary source); hidden test GT, online leaderboard [V] | No for SLAM sequences [U] | CC BY-NC-SA 4.0 [U] | Not a ground robot |

## Q1. OpenLORIS-Scene: camera height, GT, scenes

### Takeaway
OpenLORIS-Scene uses exactly our sensor (D435i + T265) on wheeled service robots. The camera sits at about 1 m, so it is not a low viewpoint. GT is OptiTrack in the office scene and 2D-LiDAR SLAM in the others (~3 cm ATE against MCS). The scenes are office, corridor, home, cafe and market: 22 sequences, 2244 s in total.

### Cited Findings
- Sensors: a RealSense D435i (RGB-D + IMU) and a RealSense T265 (stereo fisheye + IMU), "mounted on a customized Segway Deliverybot S1 robot (for all the scenes except market) or a Gaussian Scrubber 75 robot (for the market scene), front-facing, at the height of about one meter." Raw (unaligned) depth is provided as well as aligned depth. Wheel odometry is included. — [OpenLORIS-Scene paper, arXiv:1911.05603](https://arxiv.org/abs/1911.05603)
- Each scene has 2-7 sequences: Office 7, Corridor 5, Home 5 (two-bedroom apartment), Cafe 2, Market 3. "There are 22 sequences in total. The accumulated length of the data is 2244 seconds." The sequences deliberately include scene changes (lifelong SLAM). — [arXiv:1911.05603](https://arxiv.org/abs/1911.05603)
- GT for office comes from an OptiTrack MCS at 240 Hz. For the other scenes, 2D laser SLAM localizes the robot in a prebuilt map (Hokuyo UTM-30LX on the Segway; RoboSense RS-LiDAR-16 on the Gaussian robot). "A comparison between laser-based ground-truth and MCS-based ground-truth ... gives an ATE of 3 cm." — [arXiv:1911.05603](https://arxiv.org/abs/1911.05603)
- Website data spec: D435i color/depth at 848x480, 30 FPS. T265 fisheye at 848x800, 30 FPS. Odometry at 20 Hz (40 Hz in market). LiDAR scans at 40 FPS with 270 deg FOV. Published at ICRA 2020, pp. 3139-3145. — [OpenLORIS-Scene website](https://lifelong-robotic-vision.github.io/dataset/scene)

### Inferences
- This is the best match for sensor and software (D435i, ROS-style data, wheeled robot, home scenes). Use it to validate the pipeline and the D435i depth noise model. It does not test the low-viewpoint effects (large floor fraction, near-field depth below the D435i minimum range, occlusion by furniture).
- Its GT is trajectory-only. With 2D-LiDAR GT at ~3 cm, ATE differences below ~3 cm between methods are not meaningful in the non-office scenes.

### Gaps
- I did not read the license terms. The site links to a license file.
- No dense GT geometry is provided as far as the paper describes.

## Q2. TUM RGB-D Pioneer sequences

### Takeaway
There are four sequences from a Kinect v1 on an ActivMedia Pioneer 3, driven manually in a 10x12 m industrial hall with MCS GT. The camera faces forward and is horizontal. The paper does **not** state the camera height (estimate ~0.4-0.6 m [E]). The sequences are short (73-156 s), the hall is large (depth often out of range), and the "slam" sequences are feature-poor.

### Cited Findings
- "We also recorded four sequences with a Kinect that was mounted on an ActivMedia Pioneer 3 robot ... We aligned the Kinect horizontally, looking forward into the driving direction ... the horizon was roughly located in the center of the image. ... the motion of the Kinect is not strictly restricted to a plane because occasional tremors (as a result of bumps and wires on the floor) deflected the orientation ... we joysticked the robot manually." — [Sturm et al., IROS 2012 (PDF)](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf)
- fr2/pioneer_360 is a loop in the mostly empty hall, and "the Kinect could not observe the depth of the distant walls for parts of the sequence." pioneer_slam, slam2 and slam3 take place in a search-and-rescue mock-up of office containers, boxes and feature-poor objects, "highly challenging for methods that rely on distinctive keypoints," each with several loop closures. — [Sturm et al. 2012](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf)
- Table I: durations of 73, 156, 116 and 112 s. Average translational velocities of 0.23, 0.26, 0.19 and 0.16 m/s. Average rotational velocities of 12.05, 13.38, 12.21 and 12.34 deg/s (pioneer_360, slam, slam2, slam3). — [Sturm et al. 2012](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf)
- fr2 hall: 10x12 m². GT from a MotionAnalysis system with 8 Raptor-E cameras. Calibration check gave a std. dev. of 1.96 mm in a ~2 m rod length over the capture area. Kinect recorded at 640x480, 30 Hz. — [Sturm et al. 2012](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf)
- License: the website says CC BY 4.0 (code BSD-2). The 2012 paper says CC-BY 3.0. — [TUM RGB-D website](https://cvg.cit.tum.de/data/datasets/rgbd-dataset); [Sturm et al. 2012](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf)
- TUM RGB-D lacks 3D map ground truth (survey comment). — [PUT dataset page/search summary](https://putvision.github.io/dataset/indoor-rgbd-dataset-robot-navigation)

### Inferences
- The Pioneer sequences are the de facto standard for "RGB-D SLAM on a wheeled robot". Including them makes our numbers comparable with the literature. Expect many methods to fail or drift on pioneer_slam*, and treat that as a known hard case rather than a pipeline bug.
- The Kinect v1 is structured light, while the D435i is active stereo. Their depth noise characteristics differ.

### Gaps
- Exact camera height is not stated in the paper or on the website. It could be estimated from the GT z-coordinate if the MCS frame origin is on the floor, but this is unverified. Pioneer 3-DX body height is ~0.24 m [U], and the Kinect sits on a mast/top plate, so ~0.4-0.6 m [E].

## Q3. Other candidates (ground-robot RGB-D, plus the requested reference datasets)

### Takeaway
The real wheeled-robot datasets that carry a **D435i** are OpenLORIS-Scene, M2DGR, Ground-Challenge and M3DGR (SJTU family). M2DGR/M3DGR have mm-level MCS/laser-tracker GT indoors. None states the camera height in its README. VCU-RVI (Structure Core) and PUT WiFiBot (Kinect) are older wheeled RGB-D options. ETH3D, Bonn, CoRBS and ScanNet are handheld.

### Cited Findings
- **M2DGR**: GAEA ground robot. RealSense D435i at 640x480, 15 Hz (200 Hz IMU). 36 sequences (~1.2 TB): Street, Circle, Gate, Walk, Hall, Door, Lift, Room, Room-dark. GT: RTK/INS outdoors; Leica MS60 laser tracker (1 mm + 1.5 ppm) for Hall/Door/Lift; Vicon Vero 2.2 MCS (1 mm, 50 Hz) for Room. MIT license for academic use. RA-L 7(2), 2266-2273. — [M2DGR GitHub](https://github.com/SJTU-ViSYS/M2DGR)
- **Ground-Challenge**: Velodyne VLP-16, D435i at 640x480 / 15 Hz, Xsens MTi-300, AgileX wheel odometry. 36 trajectories, ~1780 m, 2681.6 s, 78.8 GB. Corner cases include darkroom, occlusion, motion blur, few textures, pure rotation, wheel suspension, slope. GT method is not described (repo folder "psudo_gt"). MIT. ROBIO 2023. — [Ground-Challenge GitHub](https://github.com/sjtuyinjie/ground-challenge)
- **M3DGR**: D435i at 15 Hz. 32 sequences, ~11,869 m, ~14,821 s, 225 GB. Scenarios include dark/night, dynamic persons, long corridor, elevator, wheel float, grass, GNSS denial. GT: RTK (0.8 cm H / 1.5 cm V), OptiTrack (1 mm), ArUco. Some sequences not yet released. MIT. IROS 2025 / arXiv:2507.08364. — [M3DGR GitHub](https://github.com/sjtuyinjie/M3DGR); [arXiv:2507.08364](https://arxiv.org/html/2507.08364v1)
- **VCU-RVI**: Structure Core RGB-D + IMU. Aligned 640x480 color/depth at 30 Hz, IMU at 100 Hz. 39 indoor sequences, some handheld and some on a wheeled robot (lab, corridor, bumper variants). About half of the wheeled sequences start with strong IMU excitation. IROS 2020. — [VCU-RVI site](https://vcu-rvi-dataset.github.io); [IROS 2020 page](https://rising-turtle.github.io/david_zhang/publication/iros-20-2)
- **PUT WiFiBot**: WiFiBot robot + Kinect. GT from calibrated overhead cameras every 100 ms, <1 ms sync. Objects were placed so depth is always useful. Free for research/hobby. The 2016 MVA extension compares Kinect v1 and v2 on the same trajectories. — [PUT dataset page](https://putvision.github.io/dataset/indoor-rgbd-dataset-robot-navigation); [MVA 2016](https://doi.org/10.1007/s00138-016-0802-6)
- **MobileRGBD** (Inria, 2014): Kinect 2 on a mobile robot plus laser, ultrasound and IR. ~9.5 h across an experimental room, corridor and living lab. Aimed at human detection/tracking (static dummies). The GT localization method is unclear (map ICP + AR tags). Registration required. — [MobileRGBD](https://mobilergbd.imag.fr)
- **LaMAR** includes wheeled robots with RGB-D sensors, but GT comes from mapping platforms. Mentioned in a 2025 benchmark comparison. — [search summary of arXiv:2507.08364 context](https://arxiv.org/pdf/2507.08364)
- **ETH3D SLAM** (Schöps et al., CVPR 2019): synchronized global-shutter cameras and IMU, hidden test-set GT with an online leaderboard. — [BAD SLAM paper](https://openaccess.thecvf.com/content_CVPR_2019/papers/Schops_BAD_SLAM_Bundle_Adjusted_Direct_RGB-D_SLAM_CVPR_2019_paper.pdf). GT by external motion capture per a secondary source. — [MD-SLAM](https://arxiv.org/pdf/2203.13237)
- **TartanGround** (2025) is a large **simulated** ground-robot dataset with depth, LiDAR and GT poses. Its paper explicitly notes "the horizon caused by low altitude" as a challenge. — [arXiv:2505.10696](https://arxiv.org/pdf/2505.10696v2)
- **THUD++**: dynamic indoor dataset for mobile robots. Its simulated part uses a camera at 1.2 m height. — [arXiv:2412.08096](https://arxiv.org/html/2412.08096v1); [Sci. Data 2026](https://www.nature.com/articles/s41597-026-07993-8)
- **SLAM&Render** (2025) is a benchmark aimed at neural rendering, Gaussian splatting and SLAM (robot-arm-mounted camera, per background knowledge [U]). — [arXiv:2504.13713](https://arxiv.org/html/2504.13713)

### Inferences
- For a "same sensor, wheeled robot, accurate GT" validation set, use **M2DGR Room/Hall sequences** (Vicon / Leica MS60) and **OpenLORIS office** (OptiTrack). Add **TUM fr2/pioneer_*** for comparability with the literature.
- Heights for the SJTU datasets (M2DGR, Ground-Challenge, M3DGR) should be readable from their platform drawings or the URDF/extrinsics (camera-to-base_link z). They are probably well above 10 cm [E].

### Gaps
- Not verified in this session; treat as [U] from background knowledge:
  - Rosario dataset (Pire et al., IJRR 2019): agricultural wheeled robot with a **ZED stereo** camera, not active RGB-D. RTK-GPS GT.
  - TartanDrive (1.0/2.0): off-road ATV. Stereo/RGB plus LiDAR, no low RGB-D viewpoint.
  - FusionPortable (v1/v2): handheld, legged robot, UGV and vehicle platforms. Stereo frame/event cameras plus LiDAR, not RealSense RGB-D as the primary sensor [U].
  - Newer College: handheld Ouster + RealSense D435i stereo IR. GT from a Leica BLK360 prior map (dense TLS point cloud available).
  - Hilti SLAM challenge (2021-2023): handheld / helmet / robot. Survey-grade TLS GT points. Mostly no RGB-D.
  - UZH-FPV: drone, event + fisheye, not RGB-D.
  - ScanNet / ScanNet++: handheld (Structure sensor / iPad; ScanNet++ adds a Faro laser scan). Dense mesh GT, not robot-mounted.
  - InteriorNet, ICL-NUIM, Replica: synthetic. Arbitrary camera height.
- I found no dedicated "TurtleBot + Kinect at low height with 6-DoF GT" public SLAM dataset. One Wi-Fi-SLAM paper used a TurtleBot 2 + Kinect 360 with Cartographer 2D GT, but it is not presented as a benchmark. — [arXiv:1903.06687](https://arxiv.org/pdf/1903.06687)
- The arXiv entry 2610.41768 ("Visual-Inertial RGB-D SLAM with Encoders for a Differential Wheeled Robot") claims a released in-house dataset. Its metadata conflicts (IEEE Sensors J. 2022 vs. a 2026 arXiv date), and no height/GT details were found. Treat as unverified. — [arXiv:2610.41768](https://arxiv.org/abs/2610.41768)

## Q4. Datasets with very low camera height (< 30 cm)

### Takeaway
Only one real dataset found states a sub-30 cm camera explicitly: **Dreame-SR** (< 5 cm, robot vacuum class). It is **RGB-only + single-line LiDAR with no depth**, its poses come from SLAM rather than independent GT, and public release is not confirmed. No public real RGB-D (depth camera) dataset with a documented camera height below 30 cm and 6-DoF GT was found.

### Cited Findings
- Dreame-SR: "the first indoor dataset that utilizes a low-altitude camera and a single-line LiDAR sensor". Collected by low-cost ground robots "at a height of less than 5 cm from the floor." Images contain large poorly textured floor areas. — [ES-Gaussian, arXiv:2410.06613](https://arxiv.org/html/2410.06613v1)
- "Our dataset only includes RGB images without depth or stereo information." 672x504, 75 deg FOV, ~5 Hz. 11 scenes (LivingRoom00-03, BedRoom00-02, Office00, Whole-House00-02). Poses from a 2D LiDAR SLAM framework (Hess et al.) with claimed error <2 mm. No dataset URL or license given. — [arXiv:2410.06613](https://arxiv.org/html/2410.06613v1)
- ES-Gaussian also evaluates on Ground-Challenge, which it describes as having low-altitude, "ground-around" images, though higher than Dreame-SR. — [arXiv:2410.06613](https://arxiv.org/html/2410.06613v1)
- Small-footprint robots (TurtleBot/Kobuki) "are by necessity equipped with sensors which lie close to the ground". One IROS 2014 paper used a low Kinect for people detection, with only leg annotations and no pose GT. — [Giusti et al., IROS 2014](https://people.idsia.ch/~giusti/perceivingpeople/iros2014.pdf)
- Synthetic options with configurable low heights exist, e.g., TartanGround (ground robot sim), and a "home robot" synthetic dataset with a camera at fixed height above the floor (SUNCG-based). — [TartanGround](https://arxiv.org/pdf/2505.10696v2); [search summary, arXiv:1910.04755](https://arxiv.org/pdf/1910.04755)

### Inferences
- This is a real gap in the literature. A ~10 cm D435i dataset with MCS GT plus a TLS scan would be a novel contribution in its own right.
- The D435i's minimum depth range (~0.2-0.3 m depending on resolution [U]) combined with a 10 cm mount means a large share of floor pixels close to the robot will be invalid. No public dataset currently captures this regime with an active depth camera.

### Gaps
- Whether Dreame-SR is downloadable (no URL or license found).
- Camera heights for Ground-Challenge, M2DGR, M3DGR and the PUT WiFiBot are not stated in the sources read. They need checking from extrinsics or figures.

## Q5. Which provide dense GT geometry (laser scans/meshes), not only trajectories?

### Takeaway
None of the real wheeled-robot RGB-D datasets reviewed provides dense GT geometry. Dense GT comes from handheld datasets: **Bonn RGB-D Dynamic** (Leica BLK360 TLS cloud), **CoRBS** (structured-light scanner models), and, unverified, ScanNet++ (Faro), Newer College (BLK360 map) and Hilti (TLS).

### Cited Findings
- Bonn: "a ground truth 3D point cloud of the static environment recorded using a Leica BLK360 terrestrial laser scanner". Full cloud 394,109,339 points; subsampled 54,676,774 points. ASUS Xtion Pro LIVE. OptiTrack Prime 13 trajectories. TUM format. 24 dynamic + 2 static sequences. — [Bonn RGB-D Dynamic](https://www.ipb.uni-bonn.de/data/rgbd-dynamic-dataset)
- A survey lists OptiTrack Prime 13 at <0.2 cm / 0.5 deg and the BLK360 at ~8 mm accuracy. — [SLAM datasets survey, arXiv:2102.04036](https://arxiv.org/pdf/2102.04036)
- CoRBS: Kinect v2, 20 sequences across 4 scenes. External MCS trajectory GT and scene geometry from "a precise external 3D scanner using structured light", both described as sub-millimetre. Data is in one global frame. WACV 2016. — [CoRBS paper](https://www.cs.princeton.edu/courses/archive/fall16/cos526/papers/wasenmuller16.pdf); [DFKI page](https://av.dfki.de/?p=10272)
- TUM RGB-D lacks 3D map GT. — [survey arXiv:2102.04036](https://arxiv.org/pdf/2102.04036)
- M2DGR uses a Leica MS60 total station as a **laser tracker** for trajectory GT, not for dense geometry. — [M2DGR GitHub](https://github.com/SJTU-ViSYS/M2DGR)

### Inferences
- For our benchmark, evaluate Gaussian-splatting reconstruction (accuracy/completeness, depth L1) on Bonn static sequences or CoRBS. Evaluate trajectories on OpenLORIS, M2DGR and TUM Pioneer. For the 10 cm regime, record our own data and, if possible, add a TLS/iPhone-LiDAR scan as GT. Otherwise, rendering metrics (PSNR/SSIM/LPIPS on held-out frames) are the only reconstruction proxy available.

### Gaps
- License terms for Bonn and CoRBS were not checked. CoRBS's current download availability (corbs.dfki.uni-kl.de) is unverified.
- Whether M2DGR/M3DGR ship any dense map (e.g., a Leica scan of the hall) was not verified.
