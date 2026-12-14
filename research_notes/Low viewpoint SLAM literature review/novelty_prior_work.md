# Novelty check: benchmarking dense RGB-D SLAM and 3DGS SLAM on a low-cost, low-viewpoint (~10 cm) ground robot

Scope: prior work that overlaps with a paper benchmarking dense RGB-D SLAM and 3DGS SLAM (SplaTAM, MonoGS, Gaussian-SLAM, GS-ICP SLAM, Photo-SLAM, RTG-SLAM, ...) on a Pololu Romi with a RealSense D435i at about 10 cm above the floor, while varying camera height, speed, rotation rate, depth noise and texture (real data plus Gazebo with ground truth). Searched Dec 2026; about 15 tool calls (arXiv abstract/HTML pages plus web search). Items marked **[unverified]** were not checked against a primary source in this session.

## Q1. Has anyone benchmarked GS-SLAM or dense RGB-D SLAM on ground robots, small/low-cost robots, or low camera heights?

### Takeaway
This is only partially covered. The closest work is Schmidt et al.'s outdoor benchmark of NeRF/3DGS SLAM on the ROVER dataset. ROVER was recorded with a RealSense D435i on a small robotic-lawnmower UGV. That work evaluates outdoor gardens and parks, varies season and lighting, and runs everything on a desktop A6000 GPU. It does not vary camera height, speed, rotation or depth noise, does not report rendering metrics, and does not use SplaTAM or Gaussian-SLAM. I found no indoor GS-SLAM benchmark on a floor-level or low-cost ground robot.

### Cited Findings
- **Schmidt, Enzweiler, Valada, "NeRF and Gaussian Splatting SLAM in the Wild", arXiv:2412.03263 (Dec 2024, preprint, cs.RO).** The paper evaluates 11 methods: ORB-SLAM3; DROID-SLAM and DPV-SLAM; the NeRF methods GO-SLAM, Orbeez-SLAM, GlORIE-SLAM and Co-SLAM; and the 3DGS methods MonoGS, Photo-SLAM, Splat-SLAM and GS-ICP-SLAM. Inputs are monocular and RGB-D. All methods ran on an RTX A6000 with a Ryzen 9 CPU. Data comes from ROVER "Garden Small" (8 sequences across 4 seasons and 4 lighting conditions). It reports tracking (ATE), GPU memory and runtime, but **no rendering-quality metrics**. Findings: season had only a minor effect, low light hurt a lot, RGB-D beat monocular, and neural methods were more robust in low light but expensive. Splat-SLAM used about 18.8 GB GPU memory, and MonoGS in RGB-D mode took about 56 min on one sequence. Code: github.com/iis-esslingen/nerf-3dgs-benchmark. — [arXiv abs](https://arxiv.org/abs/2412.03263); [HTML](https://arxiv.org/html/2412.03263v1)
- **Schmidt, Daubermann, Mitschke, Blessing, Meyer, Enzweiler, Valada, "ROVER: A Multi-Season Dataset for Visual SLAM", arXiv:2412.02506 (v3 Jul 2025).** One search snippet says it was published in IEEE T-RO 2025 **[venue unverified]**. The platform is a modified robotic-lawn-mower prototype (a small UGV) driven at a constant 0.5 m/s. It carries a **RealSense D435i**, a T265 and a Pi camera, all front-mounted. It has 39 recordings across 5 outdoor locations, with seasons and day/dusk/night lighting. It benchmarks only classical and learned VO/SLAM methods (OpenVINS, VINS-Fusion, ORB-SLAM3, SVO Pro, DROID-SLAM, DPVO, DPV-SLAM), with no NeRF or 3DGS. **The camera mounting height is not given** in the text I read. — [arXiv HTML](https://arxiv.org/html/2412.02506v3); [project](https://iis-esslingen.github.io/rover)
- **Cerezo, Meli, Berriel Martins, Safronov, Civera, "SLAM&Render: A Benchmark for the Intersection Between Neural Rendering, Gaussian Splatting and SLAM", arXiv:2504.13713 (Apr 2025; comments say it was submitted to IROS 2026, acceptance not confirmed).** It has 40 static sequences recorded with a **robot manipulator**, with RGB-D, IMU, kinematics and ground-truth poses. The variables are 5 object setups, 4 lighting conditions, separate train and test trajectories, and object rearrangement and occlusion. It is not a ground robot and does not vary height. — [arXiv](https://arxiv.org/abs/2504.13713)
- **ES-Gaussian (Chen, Zeng, Li, Deng, Yan, Zhao), arXiv:2410.06613 (Oct 2024; WITHDRAWN in v2, which says it was based on an internal company report).** It describes 3DGS indoor *mapping* from a "low-altitude camera and single-line LiDAR" on a robot-vacuum-type platform. A search snippet says the new **Dreame-SR** dataset was captured at **less than 5 cm above the floor**, with many poorly textured floor regions. That figure came from a snippet; the abstract page only says "low-altitude" **[height unverified from full text]**. It is a mapping method, not a SLAM benchmark, and it is withdrawn, so cite it with caution. It is still the most direct evidence that floor-level 3DGS reconstruction has been tried. — [arXiv](https://arxiv.org/abs/2410.06613)
- 2D-GS RGB-D SLAM ("Globally Consistent RGB-D SLAM with 2D Gaussian Splatting", arXiv:2506.00970) evaluates on Replica, TUM and ScanNet plus some briefly described self-recorded mobile-robot data. Authors and robot details were not checked. — [arXiv](https://arxiv.org/pdf/2506.00970)
- The TUM RGB-D benchmark (Sturm et al., IROS 2012) has "pioneer" sequences from a Kinect on a wheeled Pioneer robot. This is the classic wheeled-robot RGB-D data that many GS-SLAM papers *don't* use. The Kinect height is not stated in what I read **[unverified]**. — [Sturm et al. workshop paper](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros_ws.pdf)
- A 2024 survey notes that 3DGS SLAM is evaluated mostly on Replica, ScanNet and TUM RGB-D, using ATE RMSE, depth L1, PSNR, SSIM and LPIPS. — [3DGS in Robotics survey, arXiv:2410.12262](https://arxiv.org/pdf/2410.12262)

Baseline method citations, from training knowledge **[identifiers not re-verified this session; confirm before citing]**:
- SplaTAM: Keetha et al., CVPR 2024, arXiv:2312.02126 ([link](https://arxiv.org/abs/2312.02126), seen in search results).
- MonoGS (Gaussian Splatting SLAM): Matsuki et al., CVPR 2024, arXiv:2312.06741 ([link](https://arxiv.org/abs/2312.06741), seen in search results).
- Gaussian-SLAM: Yugay et al., arXiv:2312.10070 ([link](https://arxiv.org/abs/2312.10070), seen in search results).
- GS-ICP SLAM: Ha et al., ECCV 2024, arXiv:2403.12550.
- Photo-SLAM: Huang et al., CVPR 2024, arXiv:2311.16728.
- RTG-SLAM: Peng et al., SIGGRAPH 2024, arXiv:2404.19706.

### Inferences
- The closest single competitor is Schmidt et al. 2024. It uses the same camera (D435i) on a small UGV, but it is outdoors, desktop-GPU only, varies only season and lighting, measures tracking only, and uses a different GS method set (no SplaTAM or Gaussian-SLAM). A Romi paper clearly differs from it on indoor floor-level viewpoint, controlled factor sweeps, rendering and reconstruction metrics, and the low-cost platform.
- ROVER's lawnmower camera is probably low (lawnmower robots are short), but the height is not reported. A reviewer could still point to it as a "low ground robot" GS-SLAM evaluation, so it should be cited and contrasted explicitly.

### Gaps
- ROVER camera height above ground: not found in the text I read.
- Whether any GS-SLAM paper reports results on TUM "pioneer" sequences was not systematically checked.
- I did not exhaustively scan the awesome-3DGS-SLAM GitHub lists or IROS/ICRA 2025-2026 proceedings, so a small workshop paper could have been missed.

## Q2. Studies of camera height / viewpoint elevation effects on visual SLAM or 3D reconstruction

### Takeaway
I found **no study that systematically varies camera height and measures the effect on visual SLAM or 3DGS reconstruction accuracy.** Height appears mainly as a scale or geometry prior (ground-plane VIO), as a generalization gap in other tasks (VLN, 3D detection), and in patents that discuss floor-level cleaning-robot cameras. This is the most open part of the planned paper.

### Cited Findings
- **Ground-VIO (arXiv:2306.08341, 2023)** treats the camera-ground geometry (height and pitch) as online-calibrated parameters for monocular VIO on ground vehicles. It notes that a 2 cm height error at 2 m height gives about 1% relative error. Height is used as a scale prior and is not studied as an accuracy factor. — [arXiv](https://arxiv.org/pdf/2306.08341)
- **Li, Zhou, Hong, Shao, Lyu, Qiao, Wu, "Ground-level Viewpoint Vision-and-Language Navigation in Continuous Environments", arXiv:2502.19024 (ICRA 2025 per the listing).** The authors claim to be the first to highlight a generalization gap across observation heights for low quadruped viewpoints. The task is VLN, not SLAM, and the abstract gives no numeric heights. — [arXiv](https://arxiv.org/abs/2502.19024)
- **GangnamLoop (arXiv:2606.16902, "Binary Tracking for Spatial QA and Navigation with Open VLMs")** pairs a quadruped's low camera (under about 0.8 m) with a head-mounted 1.5–1.9 m view. It is a spatial-QA benchmark, and its poses come from LiDAR-inertial SLAM. I saw this only in a search snippet **[unverified detail]**. — [arXiv](https://arxiv.org/pdf/2606.16902)
- CHARM3R (monocular 3D detection) reports degradation when camera height differs from training. I saw this only via an aggregator snippet **[unverified, not SLAM]**. — [aitopics listing](https://aitopics.org/tag/camera%20height)
- An iRobot-family patent (US 10705535 and related) states that the cleaning-robot form factor puts the camera low (for example "4 inches or less" above the ground). It says this makes 3D structure hard to recover from forward views, and it tilts the camera upward. This is patent text, not peer-reviewed. — [USPTO PDF](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10705535)
- An ISPRS 2026 paper evaluates UAV visual SLAM at multiple altitudes. This is the aerial analogue of a height sweep; I saw only the snippet. — [ISPRS Archives XLIX-B1-2026-63](https://isprs-archives.copernicus.org/articles/XLIX-B1-2026/63/2026/isprs-archives-XLIX-B1-2026-63-2026.pdf)
- Zienkiewicz et al. (JFR 2014) use a downward-facing floor-texture camera on a robot. Height above the floor is the single parameter that needs manual measurement. That is calibration, not an accuracy study. — [PDF](https://imperial.ac.uk/media/imperial-college/research-centres-and-groups/dyson-robotics-lab/jzienkiewicz_etal_jfr2014.pdf)

### Inferences
- A controlled height sweep (for example 5/10/20/40/80 cm in Gazebo, plus real 10 cm against a raised mount) for dense RGB-D and 3DGS SLAM appears to be **novel**. The expected mechanisms are a large floor fraction, so more low-texture pixels; more depth near or under the D435i minimum range (about 0.1–0.28 m depending on resolution **[from general knowledge, verify in Intel datasheet]**); occlusion by furniture; and reduced parallax. Each of these can be argued and measured.

### Gaps
- No primary-source study quantifying SLAM ATE vs camera height was found. Absence is not proof; Google Scholar and IEEE Xplore were not directly searched.

## Q3. Robustness benchmarks for SLAM / GS-SLAM under perturbations

### Takeaway
This is well covered on *synthetic* perturbations of Replica-style data. The Xu et al. line of work (Robust-SLAM 2024, then Robust-Ego3D at ICLR 2025) already sweeps faster motion (frame skipping), pose deviations, RGB corruptions including motion blur, depth noise, missing depth and RGB-D desync, for iMAP, NICE-SLAM, Co-SLAM, GO-SLAM, SplaTAM-S and ORB-SLAM3. A Romi paper therefore **cannot claim novelty on "robustness of GS-SLAM to speed/depth noise" in general**. It can claim novelty on *physically grounded* perturbations from a real low platform and on height and rotation-rate sweeps.

### Cited Findings
- **Xu, Zhang, Wang, Li, Chen, Li, Raj, Johnson-Roberson, Huang, "Customizable Perturbation Synthesis for Robust SLAM Benchmarking", arXiv:2402.08125 (Feb 2024, preprint).**
  - Perturbations: 16 RGB corruptions (noise, blur including motion blur, weather, post-processing), 4 depth corruptions (Gaussian noise, edge erosion, missing data, range clipping), 3 trajectory perturbations (rotation deviation of 1/3/5° std, translation deviation, faster motion by 2x/4x/8x frame subsampling), and RGB-depth frame delay.
  - Data: Replica (8 iMAP scenes).
  - Methods: ORB-SLAM3, iMAP, NICE-SLAM, Co-SLAM, GO-SLAM, SplaTAM-S.
  - Findings: most methods fail at high speed, while GO-SLAM and ORB-SLAM3 hold up. Depth Gaussian noise increases ATE for all methods except SplaTAM-S. SplaTAM-S degrades under motion blur.
  - There is no camera-height or viewpoint factor, and no explicit rotation-*rate* factor.
  - Related pipeline paper: arXiv:2406.16850, "From Perfect to Noisy World Simulation: Customizable Embodied Multi-modal Perturbations for SLAM Robustness Benchmarking".
  - — [arXiv HTML](https://arxiv.org/html/2402.08125v1); [2406.16850](https://arxiv.org/pdf/2406.16850)
- **Xu, Zhang, Zhao, Li, Wang, Chen, Li, Raj, Johnson-Roberson, Scherer, Huang, "Scalable Benchmarking and Robust Learning for Noise-Free Ego-Motion and 3D Reconstruction from Noisy Video", ICLR 2025, arXiv:2501.14319.**
  - Benchmark: Robust-Ego3D, with perturbations from dynamic motion, sensor imperfections and synchronization errors. It evaluates both localization and photorealistic mapping.
  - Method: CorrGS, a GS-based test-time adaptation method.
  - Findings: there are sharp declines under noise, and fast motion is a major failure point. A secondary summary says about 2.5 cm translation deviations can make SplaTAM-S lose track **[secondary source]**.
  - — [arXiv](https://arxiv.org/abs/2501.14319); [chatpaper summary (secondary)](https://chatpaper.com/paper/114774)
- **QueensCAMP: an RGB-D dataset for robust visual SLAM (arXiv:2410.12520)** covers real dynamic objects, motion blur and lighting changes. Its platform and height were not checked. — [arXiv](https://arxiv.org/html/2410.12520v1)
- "Measuring robustness of Visual SLAM" (arXiv:1910.04755) is an earlier, pre-neural robustness methodology. — [arXiv](https://arxiv.org/pdf/1910.04755)
- Schmidt et al. 2024 (above) vary lighting and season outdoors on real data. — [arXiv](https://arxiv.org/abs/2412.03263)
- Method papers (not benchmarks) target specific failures, for example MotionGS-SLAM for motion blur with event cameras (arXiv:2608.15024) and VarSplat for uncertainty-aware RGB-D GS-SLAM (arXiv:2603.09673). — [MotionGS-SLAM](https://arxiv.org/pdf/2608.15024); [VarSplat](https://arxiv.org/pdf/2603.09673)

### Inferences
- The overlap is substantial for speed and depth-noise factors. The defensible differences are:
  1. Real, physically induced perturbations (true rotation rate on a differential-drive robot, real D435i depth noise at close range, real motion blur) rather than synthetic corruptions.
  2. Camera height as a factor.
  3. Rotation-in-place rate as its own factor, distinct from frame subsampling.
  4. Sim-to-real comparison between Gazebo and the real robot.
  5. More GS methods (MonoGS, Gaussian-SLAM, GS-ICP, Photo-SLAM, RTG-SLAM), whereas Xu et al. only used SplaTAM-S.

### Gaps
- I did not verify the full Robust-Ego3D method list or its low-texture results from the primary PDF.

## Q4. Visual SLAM on resource-constrained platforms (Raspberry Pi, Jetson)

### Takeaway
Classical RGB-D SLAM on a Pi 5 and 3DGS SLAM on Jetson Orin have both been studied, but separately, and neither on a low ground robot. Running GS-SLAM onboard a Romi-class (Raspberry Pi) robot is infeasible. A defensible framing is "low-cost robot as sensor carrier, with offboard/streamed GS-SLAM", plus reporting of compute cost.

### Cited Findings
- **Patil, Joshi, Saluja, Ramakrishnan, "RGB-D SLAM on the Edge: Benchmarking and Profiling RTAB-Map and ORB-SLAM3 on the Raspberry Pi 5", arXiv:2611.16472 (Nov 2026).** It uses 6 TUM RGB-D sequences at 3 resolutions. ORB-SLAM3 takes 26–62 ms per frame for the full pipeline, and RTAB-Map 150–462 ms. Both lost track on most sequences at quarter resolution. ATE varied up to 27% between identical runs. The motivation is micro aerial vehicles, not ground robots. — [arXiv](https://arxiv.org/abs/2611.16472)
- **"Is Semantic SLAM Ready for Embedded Systems? A Comparative Survey" (arXiv:2505.12384)** compares geometric, NeRF and 3DGS SLAM on a Jetson AGX Orin. NeRF and 3DGS methods need substantial compute. Authors were not checked. — [arXiv](https://arxiv.org/html/2505.12384v1)
- GS-LIVO (arXiv:2501.08672) is described as the first real-time 3DGS SLAM on an embedded system (Jetson Orin NX), but it uses LiDAR-inertial-visual input. — [arXiv](https://arxiv.org/pdf/2501.08672)
- RTGS (arXiv:2510.06644) says 3DGS-SLAM struggles to reach 30 FPS on edge devices and proposes an algorithm-hardware co-design. Related works: MemGS (arXiv:2509.13536) and Splatonic (arXiv:2511.18755). — [RTGS](https://arxiv.org/pdf/2510.06644); [MemGS](https://arxiv.org/html/2509.13536v1); [Splatonic](https://arxiv.org/pdf/2511.18755)
- An enhanced ORB-SLAM2 on a Raspberry Pi 3 (PMC12567821). — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC12567821/)

### Inferences
- These papers measure compute, not viewpoint. A Romi paper that reports GPU memory and FPS per method (offboard) would complement them, not duplicate them.

### Gaps
- No paper was found running SplaTAM, MonoGS or similar *onboard* a Pi-class robot. That is expected to be infeasible, and I found no source confirming an attempt.

## Q5. Benchmarks using Gazebo-simulated data with ground truth for GS-SLAM

### Takeaway
I found **no** paper that benchmarks GS-SLAM on Gazebo-rendered data. GS-SLAM simulation evaluation uses Replica (and ICL-NUIM), and the perturbation benchmarks also build on Replica. A Gazebo/ROS 2 pipeline with ground truth for a low robot appears new, though it is a modest contribution on its own.

### Cited Findings
- SplaTAM and its follow-ups evaluate on Replica (synthetic), TUM RGB-D (mocap ground truth) and ScanNet. — [SplaTAM arXiv:2312.02126](https://arxiv.org/abs/2312.02126); [3DGS Robotics survey](https://arxiv.org/pdf/2410.12262)
- Robust-SLAM and Robust-Ego3D synthesize perturbations on Replica, not Gazebo. — [arXiv:2402.08125](https://arxiv.org/html/2402.08125v1)

### Inferences
- Gazebo's rendering realism (lighting, textures) is lower than Replica's. Reviewers may question whether Gazebo-based photometric results transfer. The paper should pair Gazebo sweeps with real Romi runs and state this limitation.

### Gaps
- Habitat, Isaac Sim and AirSim-based GS-SLAM evaluations were not searched. A sim benchmark on those platforms may exist and should be checked.

---

## Overall verdict (synthesis)
**Status: partially covered; the low-viewpoint angle is open.**
- Already done:
  - Synthetic perturbation robustness of dense neural and GS SLAM, covering speed, pose noise, depth noise and blur (Xu et al. 2024; ICLR 2025).
  - Outdoor GS-SLAM benchmarking on a small lawnmower UGV with a D435i, varying lighting and season (Schmidt et al. 2024 on ROVER).
  - Embedded profiling: classical SLAM on a Pi 5, GS-SLAM on Jetson.
- Not found:
  - A controlled study of **camera height** for dense or GS SLAM.
  - Any GS-SLAM benchmark at **floor level (~10 cm) indoors**. The only floor-level GS work is the withdrawn ES-Gaussian/Dreame-SR mapping paper.
  - **Rotation-rate** sweeps on a real differential-drive robot.
  - A **Gazebo** GS-SLAM benchmark.
  - Rendering-quality evaluation on a low ground robot.
- Defensible framing: "How low can you go? Benchmarking dense RGB-D and Gaussian-Splatting SLAM from a floor-level (~10 cm) viewpoint on a low-cost robot." Contributions:
  1. A controlled height sweep in simulation, validated on the real robot.
  2. Physically induced speed, rotation-rate, depth-noise and texture factors, positioned as complementary to the synthetic perturbations in Xu et al.
  3. Tracking, reconstruction and rendering metrics for 4–6 GS methods versus classical dense RGB-D.
  4. An open ROS 2/Gazebo pipeline and dataset.
- Must cite and contrast: arXiv:2412.03263, 2412.02506, 2402.08125, 2501.14319, 2504.13713, 2410.06613 (noting it was withdrawn), 2611.16472, 2505.12384 and 2502.19024. Avoid claiming "first robustness benchmark for GS-SLAM" or "first GS-SLAM on a ground robot".
