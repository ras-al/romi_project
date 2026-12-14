# Floor-level SLAM benchmarking: the gap is real

The ~10 cm viewpoint is the paper's one clearly open angle. Our search found **no published study that varies camera height in a controlled way and measures the effect on dense RGB-D or Gaussian-Splatting (GS) SLAM**, and no indoor GS-SLAM benchmark run from a floor-level ground robot. Two lines of prior work come close enough that some claims are already ruled out. Schmidt et al. benchmarked NeRF and 3DGS SLAM on a small lawnmower robot carrying the same RealSense D435i ([arXiv:2412.03263](https://arxiv.org/abs/2412.03263)). Xu et al. already swept speed, depth noise and blur for SplaTAM-class methods on Replica ([arXiv:2402.08125](https://arxiv.org/html/2402.08125v1); [ICLR 2025, arXiv:2501.14319](https://arxiv.org/abs/2501.14319)). So the paper cannot claim "first GS-SLAM robustness benchmark" or "first GS-SLAM on a ground robot". It can claim the first controlled camera-height study, physically induced (not synthetic) speed and rotation-rate factors on a real differential-drive robot, and a measured sim-to-real check of method rankings. Three changes to the plan matter most:

- **Do not rely on Gazebo alone for photometric claims.** Add Habitat-Sim/Replica renders at controlled heights.
- **Apply depth noise offline with a documented model.** Gazebo's depth camera historically ignores the noise tag.
- **Size every GS method for 8 GB.** SplaTAM at full resolution needs about 9 GB and has run out of memory on 8 GB cards ([SplaTAM #124](https://github.com/spla-tam/SplaTAM/issues/124)).

The best target for an April 2027 submission is **IEEE RA-L, which most likely leads to presentation at ICRA 2028, with ECMR 2027 as the student-friendly alternative**. Items marked **[UNVERIFIED]** were not checked against a primary source and must be checked before citing. Items marked **[ESTIMATE]** are projected from earlier years.

## Two prior works fence in the novelty claim, and camera height falls between them

The closest competitor is **Schmidt, Enzweiler and Valada, "NeRF and Gaussian Splatting SLAM in the Wild" (arXiv:2412.03263, Dec 2024, preprint)**. It evaluates 11 methods on 8 ROVER "Garden Small" sequences across seasons and lighting conditions. The method set covers ORB-SLAM3, DROID-SLAM, DPV-SLAM, GO-SLAM, Orbeez-SLAM, GlORIE-SLAM, Co-SLAM, MonoGS, Photo-SLAM, Splat-SLAM and GS-ICP-SLAM. Everything ran on an RTX A6000 desktop GPU. It reports **ATE, GPU memory and runtime but no rendering metrics**. Its findings: low light hurts much more than season, RGB-D beats monocular, and Splat-SLAM used about 18.8 GB of GPU memory ([arXiv HTML](https://arxiv.org/html/2412.03263v1)). The underlying ROVER dataset (Schmidt et al., arXiv:2412.02506) used a modified robotic lawnmower at a constant 0.5 m/s with a front-mounted D435i, T265 and Pi camera. It benchmarked only classical and learned VO/SLAM ([ROVER](https://arxiv.org/html/2412.02506v3)). ROVER's camera height is not given in the text we read. Its T-RO 2025 venue is [UNVERIFIED]. A reviewer could still cite it as "GS-SLAM on a low ground robot", so contrast it explicitly. Our angle differs in five ways: indoors, floor-level, controlled factor sweeps, rendering and reconstruction metrics, and a ~$300-class robot.

The second fence is the **robustness-benchmark line of Xu et al.**: "Customizable Perturbation Synthesis for Robust SLAM Benchmarking" (arXiv:2402.08125) and the ICLR 2025 follow-up "Scalable Benchmarking and Robust Learning for Noise-Free Ego-Motion and 3D Reconstruction from Noisy Video" (Robust-Ego3D, arXiv:2501.14319). These papers apply 16 RGB corruptions to Replica, including motion blur. They also apply 4 depth corruptions (Gaussian noise, edge erosion, missing data and range clipping), rotation and translation pose deviations, and "faster motion" through 2×/4×/8× frame subsampling. The methods tested are ORB-SLAM3, iMAP, NICE-SLAM, Co-SLAM, GO-SLAM and SplaTAM-S. Most methods failed at high speed, and SplaTAM-S degraded under motion blur ([arXiv:2402.08125](https://arxiv.org/html/2402.08125v1)). Neither paper has a **camera-height factor or a true rotation-rate factor**, and both use synthetic perturbations only. They also tested only one GS method.

Other works to cite and contrast:

| Work | What it covers | How it differs from this paper |
|---|---|---|
| SLAM&Render (Cerezo et al., [arXiv:2504.13713](https://arxiv.org/abs/2504.13713)) | 40 RGB-D sequences from a robot manipulator, built to evaluate neural rendering and GS SLAM | No ground robot and no height variation. The IROS 2026 venue is [UNVERIFIED]. |
| ES-Gaussian (Chen et al., [arXiv:2410.06613](https://arxiv.org/html/2410.06613v1)) | 3DGS mapping from a robot-vacuum camera **under 5 cm above the floor**, using the Dreame-SR dataset | **Withdrawn in v2.** RGB-only (no depth), a mapping method rather than a SLAM benchmark. Cite with caution. |
| RGB-D SLAM on the Edge (Patil et al., [arXiv:2611.16472](https://arxiv.org/abs/2611.16472)) | ORB-SLAM3 and RTAB-Map profiled on a Raspberry Pi 5, at 26–62 ms/frame and 150–462 ms/frame respectively | Profiles compute, not viewpoint |
| Embedded semantic SLAM survey ([arXiv:2505.12384](https://arxiv.org/html/2505.12384v1)) | Compares geometric, NeRF and 3DGS SLAM on a Jetson AGX Orin | Profiles compute, not viewpoint |
| Ground-level VLN (Li et al., [arXiv:2502.19024](https://arxiv.org/abs/2502.19024)) | Reports a generalisation gap across observation heights for low quadruped views | Studies navigation, not SLAM |
| Ground-VIO ([arXiv:2306.08341](https://arxiv.org/pdf/2306.08341)) | Uses camera height as a scale prior | Does not study height as an accuracy factor |
| iRobot patent ([US 10705535](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10705535)) | States that cameras "4 inches or less" above the floor make 3D structure hard to recover from forward views | Not peer-reviewed. Useful motivation only. |

**What the paper can claim** (each with "to our knowledge"):

- The first controlled camera-height sweep for dense RGB-D and GS SLAM.
- The first indoor floor-level (~10 cm) RGB-D benchmark covering tracking, geometry and rendering.
- Rotation-rate and speed factors produced physically on a differential-drive robot, complementing Xu et al.'s synthetic perturbations.
- A quantified sim-to-real comparison of method rankings.
- An open ROS 2 pipeline with low-viewpoint sequences.

**What it cannot claim:** a first robustness benchmark for GS-SLAM, first GS-SLAM on a ground robot, first D435i ground-robot GS evaluation, or onboard real-time GS-SLAM on a Pi. The Pi only carries and streams the sensor. GS-SLAM onboard a Pi-class robot is infeasible, and we found no source attempting it.

Our search was not exhaustive. Google Scholar, IEEE Xplore and the awesome-3DGS-SLAM lists were not systematically scanned, so run one more targeted search before submission.

## Eleven GS-SLAM methods, four datasets, and a known real-data collapse

The core 3DGS SLAM set (2023–2025) is below. Licences come from the GitHub API on 2026-12-15. Most methods are RGB-D only and have no loop closure; Photo-SLAM, LoopSplat, GLC-SLAM and Splat-SLAM are the exceptions.

| Method | Venue | Loop closure / global optimisation | Code licence | Note |
|---|---|---|---|---|
| SplaTAM ([repo](https://github.com/spla-tam/SplaTAM)) | CVPR 2024 | No [UNVERIFIED] | BSD-3 | 2.70 s/frame tracking and 18.5 GiB peak GPU on Replica office0 at default settings ([LoopSplat Table 7](https://arxiv.org/html/2408.10154v2)) |
| MonoGS ([repo](https://github.com/muskie82/MonoGS)) | CVPR 2024 | No, windowed keyframes [UNVERIFIED] | Non-SPDX, probably Inria non-commercial [UNVERIFIED] | Mono and RGB-D. Optimises affine brightness parameters. |
| Gaussian-SLAM ([repo](https://github.com/VladimirYugay/Gaussian-SLAM)) | Venue [UNVERIFIED] | Submaps, no loop closure | MIT | |
| GS-ICP SLAM ([repo](https://github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM)) | ECCV 2024 | No; G-ICP tracking | MIT | Claims 100 FPS in an "unlimited" mode; default scripts cap at 30 FPS |
| Photo-SLAM ([repo](https://github.com/HuajianUP/Photo-SLAM)) | CVPR 2024 | Yes, through ORB-SLAM3 | GPL-3.0 | |
| RTG-SLAM ([repo](https://github.com/MisEty/RTG-SLAM)) | SIGGRAPH 2024 | ORB backend [UNVERIFIED] | GPL-3.0 | |
| CG-SLAM ([repo](https://github.com/hjr37/CG-SLAM)) | ECCV 2024 [UNVERIFIED] | No | Apache-2.0 | |
| LoopSplat ([repo](https://github.com/GradientSpaces/LoopSplat)) | 3DV 2025 | Yes; 3DGS submap registration plus pose graph | MIT | 7.0 GiB peak GPU on an RTX 3090 |
| GLC-SLAM ([arXiv:2409.10982](https://arxiv.org/html/2409.10982v1)) | Preprint | Yes | No code found | |
| Splat-SLAM | CVPR 2025 Workshop (VOCVALC) | Yes | No licence file | RGB-only |
| GS-SLAM (Yan et al.) | CVPR 2024 | — | — | Only its rasterizer is public |

Sources for the table besides those linked: [LoopSplat paper](https://arxiv.org/html/2408.10154v2), [Splat-SLAM paper](https://openaccess.thecvf.com/content/CVPR2025W/VOCVALC/papers/Sandstrom_Splat-SLAM_Globally_Optimized_RGB-only_SLAM_with_3D_Gaussians_CVPRW_2025_paper.pdf). Newer 2025–2026 variants exist (GauS-SLAM, 2DGS-SLAM, VarSplat, LightSplat and others) but were checked by title only.

**Classical baselines.** On TUM, GS-SLAM papers compare against a standard set: ORB-SLAM2/3, BAD-SLAM, Kintinuous, ElasticFusion and BundleFusion, with DROID-SLAM as the learned baseline ([LoopSplat](https://arxiv.org/html/2408.10154v2)). RTAB-Map rarely appears in these tables, but it is the natural ROS 2 dense-mapping baseline.

**The finding that matters most for us: photometric GS trackers collapse on real data.** SplaTAM reports these average ATEs ([SplaTAM](https://arxiv.org/html/2312.02126v3)):

| Dataset | SplaTAM ATE | Notes |
|---|---|---|
| Replica | 0.36 cm | |
| TUM | 5.48 cm | ORB-SLAM2: 1.98 cm |
| ScanNet | 11.88 cm | |

The SplaTAM authors list "sensitivity to motion blur, large depth noise, and aggressive rotation" as limitations. A small robot turning in place at 10 cm height produces exactly those conditions. Across methods, the Tosi et al. survey finds that **most radiance-field methods still trail ORB-SLAM2 and BAD-SLAM on TUM**. The exceptions are methods with external trackers or loop closure ([Tosi et al., arXiv:2402.13255](https://arxiv.org/html/2402.13255v3)). The ScanNet++ results in the LoopSplat paper show how badly the gap can open ([LoopSplat](https://arxiv.org/html/2408.10154v2)):

| Method | ScanNet++ ATE |
|---|---|
| SplaTAM | 89.41 cm |
| Point-SLAM | 511 cm |
| Gaussian-SLAM | 3.08 cm |
| LoopSplat | 2.05 cm |

**Hypothesis to test:** ICP-, feature- or loop-closure-based methods (GS-ICP SLAM, LoopSplat, ORB-SLAM3) will degrade less at low height than purely photometric trackers (SplaTAM). The reason is that a floor-dominated, low-parallax view starves photometric gradients but leaves usable geometry in the near field.

**The four standard datasets play different roles** ([Tosi survey](https://arxiv.org/html/2402.13255v3)):

| Dataset | Type | Role |
|---|---|---|
| Replica | Synthetic, with GT meshes | Rendering and geometry evaluation |
| TUM RGB-D | Kinect v1 with motion-capture GT, no meshes | Tracking reference |
| ScanNet | Real; poses from BundleFusion, so ATE is measured against pseudo-GT | Real-data tracking and mapping |
| ScanNet++ | Laser scans plus held-out views | Novel-view evaluation |

None is recorded from a low viewpoint. One last warning: **published numbers for the same method disagree between papers.** SplaTAM's TUM ATE is reported as 3.3, 3.25 and 5.48 cm, depending on which sequences are averaged. The benchmark must re-run every method under one protocol and must not copy numbers from other papers.

## No public real RGB-D dataset sits below 30 cm, so validation has to be two-tiered

We found **no public real RGB-D (depth camera) dataset with a documented camera height under 30 cm and 6-DoF ground truth**. The only sub-30 cm real data is Dreame-SR (<5 cm), and it is RGB-only. Its poses come from LiDAR SLAM rather than independent GT, and it has no release URL ([ES-Gaussian](https://arxiv.org/html/2410.06613v1)). That makes the team's own real-robot sequences a contribution in their own right. Public data still has two jobs: checking the D435i pipeline, and making results comparable with the literature.

| Dataset | Platform / sensor | Camera height | Ground truth | Use for us |
|---|---|---|---|---|
| [TUM RGB-D](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf) fr2/pioneer_360, pioneer_slam, pioneer_slam2, pioneer_slam3 | Pioneer 3 + Kinect v1 | Not stated (estimated 0.4–0.6 m) | Motion capture, about 2 mm; 0.16–0.26 m/s, about 12–13 °/s | **Standard wheeled-robot comparison.** Expect failures on the slam* sequences. CC BY 4.0. |
| [OpenLORIS-Scene](https://arxiv.org/abs/1911.05603) | Segway delivery robot + **D435i** | About 1 m | OptiTrack in the office; 2D-LiDAR elsewhere (about 3 cm ATE) | Same-sensor check. Office sequences only for fine ATE. |
| [M2DGR](https://github.com/SJTU-ViSYS/M2DGR) | Ground robot + **D435i**, 15 Hz | Not stated | Vicon (1 mm) in Room; Leica laser tracker in Hall/Door/Lift | Same sensor with millimetre GT indoors. MIT licence. |
| [M3DGR](https://github.com/sjtuyinjie/M3DGR) / [Ground-Challenge](https://github.com/sjtuyinjie/ground-challenge) | Ground robot + D435i | Not stated | OptiTrack, RTK / pseudo-GT | Corner cases (dark, rotation, blur). Ground-Challenge GT quality is unclear. |
| [Bonn RGB-D Dynamic](https://www.ipb.uni-bonn.de/data/rgbd-dynamic-dataset) | Handheld Xtion | Handheld | OptiTrack + **Leica BLK360 scan** | Real dense-geometry reference (static sequences) |
| [CoRBS](https://www.cs.princeton.edu/courses/archive/fall16/cos526/papers/wasenmuller16.pdf) | Handheld Kinect v2 | Handheld | Motion capture + structured-light scans | Real dense-geometry reference |

Notes on the table. TUM's GT hall is 10×12 m, so the depth camera often cannot see the far walls. Camera heights for the SJTU datasets can probably be read from their extrinsics (camera to base_link z) [ESTIMATE: well above 10 cm]. PUT WiFiBot ([page](https://putvision.github.io/dataset/indoor-rgbd-dataset-robot-navigation)) is a small Kinect robot with overhead-camera GT and an unknown height, and may be worth a check. Its sensors are old.

**Recommended validation design.** Use TUM Pioneer plus one or two M2DGR Room sequences as an "existing-robot-data" sanity row. Then record your own Romi sequences at 10 cm and, mounting the same camera on a mast, at roughly 30 cm. Do this in one room with external GT.

For GT, motion capture is ideal if the university has it. Otherwise use a fixed overhead camera with AprilTags on the robot. Its accuracy is [UNVERIFIED]: measure it and state it, because reviewers check GT quality, and OpenLORIS was criticised for noisy depth and imperfect GT ([survey arXiv:2102.04036](https://arxiv.org/pdf/2102.04036)). A static laser or iPhone-LiDAR scan of the room would let geometry metrics be reported on real data. If no scan is available, held-out-view PSNR/SSIM/LPIPS is the only real-data reconstruction proxy.

## Gazebo alone will not convince reviewers; render the height sweep in Habitat-Sim/Replica

Gazebo (gz-sim, Ogre2) gives PBR materials and a Gaussian image-noise post-process ([gz-rendering](https://gazebosim.org/api/rendering/9/classgz_1_1rendering_1_1Ogre2GaussianNoisePass.html)). It has no global illumination. Its depth camera historically ignored the SDF `<noise>` tag, so depth noise needed a separate plugin ([gazebo_noisy_depth_camera](https://index.ros.org/p/gazebo_noisy_depth_camera/), which targets ROS 1 / Gazebo Classic). Whether current gz-sim honours depth noise is [UNVERIFIED]. Gazebo is excellent for what the team already has: a ROS 2 pipeline, exact GT, and repeatable control of speed and rotation rate. But reviewers who know the Replica-versus-TUM gap will discount photometric conclusions (PSNR, SplaTAM tracking) drawn from Gazebo textures. We found no paper that benchmarks GS-SLAM on Gazebo data. Doing so is new but weak as a standalone contribution.

The simulator options compare as follows:

| Simulator | Strengths | Limits on our setup |
|---|---|---|
| **Gazebo** (current) | ROS 2 pipeline, exact GT, repeatable speed/rotation control | No global illumination; low texture realism |
| **Habitat-Sim + Replica** | Renders RGB-D from arbitrary poses. The 8 Replica scenes are the ones NICE-SLAM, SplaTAM and MonoGS report on ([DATASETS.md](https://github.com/facebookresearch/habitat-sim/blob/main/DATASETS.md)). | The standard Replica-SLAM sequences are the iMAP authors' 2,000-frame handheld-height renders with noise-free depth ([iMAP](https://arxiv.org/pdf/2103.12352); [NICE-SLAM](https://github.com/cvg/nice-slam/)), so you must render your own low trajectories. Licences are research-only: Replica is "Research or Education only" (secondary source); HM3D/MP3D/Gibson/ScanNet need academic terms ([HM3D](https://github.com/facebookresearch/habitat-matterport3d-dataset)). Release trajectories plus a render script rather than raw frames where the terms require it. Setting a sensor offset such as `[0, 0.1, 0]` is [UNVERIFIED API detail]. |
| **Isaac Sim** | Photoreal rendering | Current docs give a **minimum of an RTX 4080 with 16 GB VRAM** ([requirements](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html)). On an 8 GB card the RTX renderer alone can need about 7 GB ([NVIDIA forum](https://forums.developer.nvidia.com/t/is-8gb-vram-enough-for-basic-isaac-sim-5-1-usage/373600)). Isaac Sim and SLAM would also compete for the same 8 GB. Not recommended as primary. |
| BlenderProc / Cycles | Path-traced photoreal stress test | All [UNVERIFIED] |
| TartanAir/AirSim, AI2-THOR, CARLA | — | Weaker fits (all [UNVERIFIED]) |

Habitat-Sim/Replica is the most reviewer-recognisable choice. One caveat for low viewpoints: scanned meshes show holes under furniture and smeared floor texture most clearly from near the floor. Replica, a high-quality scan, is least affected. State this as a limitation either way.

**Noise models.** Render clean depth, then add noise offline. This turns "depth noise" into a precisely controlled factor and works the same for Gazebo and Habitat.

- **Kinect-style model (ICL-NUIM).** The canonical reference is ICL-NUIM: Ẑ = 35130 / ⌊35130/Z(x+nₓ, y+n_y) + N(0, σ_d²) + 0.5⌋. It adds random pixel shifts, disparity noise, quantisation and normal-dependent dropout. Reference code: [simkinect](https://github.com/ankurhanda/simkinect). ICL-NUIM found that **adding noise hurt ICP tracking but sometimes helped photometric methods**, so rankings change between clean and noisy data ([Handa et al., ICRA 2014](https://www.doc.ic.ac.uk/~ahanda/VaFRIC/icra2014.pdf)).
- **D435-style model (Intel).** For active stereo, Intel gives depth RMS error = z² · subpixel / (f · b), with b ≈ 50 mm and subpixel ≈ 0.08 for a well-calibrated unit ([Intel BKMs](https://forums.intel.com/cipcp26785/attachments/cipcp26785/feeditem_no_topic/6364/1/BKMs_Tuning_RealSense_D4xx_Cam.pdf)). One user measured 2.71 mm against a predicted 2.9 mm at 1.11 m ([Intel community](https://community.intel.com/t5/Items-with-no-label/Correct-Distance-for-test-Subpixel-RMS-error/m-p/647631)).

**Order the noise terms by what matters at 10 cm.** The floor is seen at grazing angles beyond roughly 0.5–1 m. So angle-dependent dropout, edge "flying pixels" and minimum-range clipping matter more than the axial term. The D435 minimum range is about 0.1–0.3 m depending on resolution [UNVERIFIED; check the Intel datasheet]. The commonly quoted Nguyen 2012 coefficients are [UNVERIFIED]. Release the noise script with its parameters, as ICL-NUIM did.

**The sim-to-real gap is documented and large.** SplaTAM's ATE rises roughly 15× from Replica to TUM, and MonoGS RGB-D goes from 0.58 to 1.47 cm ([MonoGS](https://arxiv.org/html/2312.06741)). The authors blame blur, sparse or noisy depth and exposure changes. We found **no paper quantifying the sim-to-real gap for low viewpoints**. Testing "do rankings from simulation survive on the Romi?" is therefore a clean, publishable question.

## The RTX 5050 can run four GS methods if you plan for 8 GB from day one

The RTX 5050 has 8 GB and is a Blackwell card (sm_120) ([NVIDIA](https://nvidia.com/en-us/geforce/news/rtx-5050-desktop-gpu-and-laptops)). It needs CUDA 12.8 or newer, PyTorch 2.7 or newer built with cu128 ([PyTorch 2.7](https://pytorch.org/blog/pytorch-2-7/); [PyTorch forum on the 5050](https://discuss.pytorch.org/t/rtx-5050-sm-120-support-timeline-when-in-stable-pytorch/224288)), and a driver of at least 570.26. In practice that means driver 575.64.03 or newer, the version reported to list the 5050 ([CUDA release notes](https://docs.nvidia.com/cuda/cuda-toolkit-release-notes/index.html); [community comment](https://www.gamingonlinux.com/2025/07/nvidia-stable-driver-575-64-03-released/comment_id=280584)). **Every GS-SLAM repo pins a pre-Blackwell stack** (Torch 1.12–2.1, CUDA 11.6–12.1), so each must be re-pinned.

The working recipe comes from 3DGS users on other RTX 50 cards ([3DGS #1215](https://github.com/graphdeco-inria/gaussian-splatting/issues/1215); [#1313](https://github.com/graphdeco-inria/gaussian-splatting/issues/1313); [#1296](https://github.com/graphdeco-inria/gaussian-splatting/issues/1296)):

1. Install a system nvcc 12.8.
2. Install `torch` from the cu128 index (2.7.1 is the most-reported working version).
3. Set `TORCH_CUDA_ARCH_LIST="12.0"`.
4. Build each rasterizer with `pip install --no-build-isolation`.
5. Add `#include <cfloat>` to simple-knn.

**No SplaTAM, MonoGS, LoopSplat or GS-ICP issue reports Blackwell success or failure**, so success on this card is inferred, not confirmed. gsplat still had open "no kernel image" reports on a 5090 in 2026 ([gsplat #1053](https://github.com/nerfstudio-project/gsplat/issues/1053); [PR #1034](https://github.com/nerfstudio-project/gsplat/pull/1034)). Patch the original rasterizer forks rather than porting to gsplat.

Memory decides the shortlist. Our feasibility ranking for 8 GB is an inference from the sources cited in each row:

| Rank | Method | 8 GB outlook | Settings / risks |
|---|---|---|---|
| 1 | **SplaTAM** | About 2–3 GB at 340×600; **about 9 GB at full resolution** ([SplaTAM #21](https://github.com/spla-tam/SplaTAM/issues/21)). Default settings ran out of memory at frame 1,050 on 8 GB RTX 4060/4070 cards ([#124](https://github.com/spla-tam/SplaTAM/issues/124)). | Run the SplaTAM-S configuration. The authors also tested Torch 2.3. |
| 2 | **MonoGS RGB-D** | Likely fits headless at 640×480 [UNVERIFIED] | Move to Python 3.10. Run headless and add `torch.cuda.empty_cache()`: VRAM grows in GUI mode even on 24 GB ([MonoGS #101](https://github.com/muskie82/MonoGS/issues/101); [#136](https://github.com/muskie82/MonoGS/issues/136)). |
| 3 | **Gaussian-SLAM / LoopSplat** | Untested on 8 GB. Submap merging ran out of memory on a 12 GB card ([Gaussian-SLAM #48](https://github.com/VladimirYugay/Gaussian-SLAM/issues/48)). | Halve `new_submap_points_num` and the gradient-points setting. Evaluate in a separate process. |
| 4 | **GS-ICP SLAM** | Light dependencies | Open crash bug on TUM fr1_desk ([#61](https://github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM/issues/61)). Budget debugging time. |
| 5 | RTG-SLAM | — | Real data needs a fragile ORB-SLAM2 Python binding ([README](https://github.com/MisEty/RTG-SLAM)) |
| 6 | Photo-SLAM | — | Needs LibTorch and OpenCV-CUDA rebuilt for sm_120 ([README](https://github.com/HuajianUP/Photo-SLAM)). Highest toolchain risk. |

The classical baselines run on CPU. RTAB-Map installs from apt for Humble ([rtabmap_ros](https://github.com/introlab/rtabmap_ros)). ORB-SLAM3 needs a C++14 fork such as guyuehome's, tested on 22.04/Humble ([fork](https://github.com/guyuehome/ORB_SLAM3)). Both can run on the GPU-less development host.

**Report hardware honestly.** FPS and memory measured on an 8 GB laptop-class card are not comparable to the RTX 3090 numbers in the literature. Report them as "budget-GPU" results, and treat the budget GPU as part of the low-cost story.

## Metrics: use the standard four groups and declare every protocol choice

Use the reporting set that makes results comparable to the literature ([Tosi survey](https://arxiv.org/html/2402.13255v3); [LoopSplat](https://arxiv.org/html/2408.10154v2); [Co-SLAM eval](https://github.com/JingwenWang95/neural_slam_eval)):

| Group | Metrics | Protocol notes |
|---|---|---|
| Tracking | ATE RMSE in cm with SE(3) alignment, plus RPE for drift | Use [evo](https://github.com/MichaelGrupp/evo) (GPL-3.0) |
| Robustness | Failure / tracking-loss rate | Report explicitly: at 10 cm, failures will be common |
| Geometry | Accuracy, Completion, Completion Ratio at 5 cm; Precision/Recall/F1 at 1 cm (and 5 cm); Depth L1 | Thresholds [UNVERIFIED; check NICE-SLAM §4]. Compute on meshes culled the Co-SLAM way, and state the culling method: frustum-only and occlusion-aware culling give incomparable numbers. |
| Rendering | PSNR, SSIM, LPIPS on **held-out views**, as well as training views | Training-view scores are biased upward by overfitting, as SplaTAM, the Tosi survey and LoopSplat all note. Gaussian-SLAM's per-submap PSNR is not comparable to global-map PSNR. State the LPIPS backbone and render resolution. |
| Efficiency | Per-frame tracking and mapping time, end-to-end wall-clock FPS, peak GPU memory, map size (MB and number of Gaussians) | Per-iteration "FPS" is not system FPS |

Because simulation gives a perfect mesh, the full geometry set can be reported there. It could not be reported on real low-viewpoint data without a laser scan.

## A six-method shortlist, a question-style title, and RA-L as the target

**Recommended methods (six):**

| Method | Type | Why include it |
|---|---|---|
| **ORB-SLAM3 RGB-D** | Feature-based, CPU | Tracking reference. Features may starve on floor views. |
| **RTAB-Map** | ROS 2-native dense mapping, CPU | What a Romi user would actually deploy |
| **SplaTAM (SplaTAM-S settings)** | Photometric GS | Most cited; most likely to break |
| **MonoGS RGB-D** | GS with exposure compensation and keyframe window | Another widely used GS method; handles exposure changes |
| **GS-ICP SLAM** | Geometric-tracking GS | Fast |
| **LoopSplat**, or Gaussian-SLAM as fallback | GS with loop closure / submaps | Tests whether global optimisation rescues low-viewpoint drift |

Also add **TSDF fusion with GT poses** (for example Open3D). It is cheap and separates tracking errors from mapping errors. Drop Photo-SLAM and RTG-SLAM on toolchain grounds, and say why in the paper. Note the licences in the paper: MonoGS and the GPL repos are fine for research use but constrain redistribution.

**Positioning and title.** Copy OpenLORIS's successful "Are We Ready for Service Robots?" framing ([OpenLORIS](https://arxiv.org/pdf/1911.05603.pdf)). Suggested title: **"How Low Can SLAM Go? Benchmarking RGB-D and Gaussian-Splatting SLAM from a 10 cm Viewpoint on a Low-Cost Robot."** The four contributions should be:

1. A controlled camera-height sweep (for example 5/10/20/40/80 cm) in simulation, validated by real runs at 10 cm and about 30 cm.
2. Physically induced linear-speed, rotation-rate, depth-noise and floor-texture factors, framed as complementary to Xu et al.'s synthetic perturbations.
3. Tracking, geometry, rendering and compute results for six methods under one protocol on a budget GPU, with an analysis of why low views fail: floor fraction, invalid near-range depth, grazing-angle dropout, parallax.
4. An open ROS 2 + simulation pipeline, noise scripts, and Romi sequences in TUM format and as rosbags.

**Venues.** Re-check every date marked [ESTIMATE].

| Venue | Deadline | Format / notes | Fit |
|---|---|---|---|
| **IEEE RA-L** | Rolling | 6+2 pages. Decision within 6 months; about 4 months average to e-publication ([RAS](https://www.ieee-ras.org/publications/ra-l)). Acceptance must fall within 1 Aug 2026 – 30 Apr 2027 to present at IROS 2027, so an April 2027 submission most likely presents at **ICRA 2028** [ESTIMATE: window about 1 Mar – 31 Dec 2027]. | **First choice.** Hilti-style benchmark papers appear here ([Hilti RA-L](https://rpg.ifi.uzh.ch/docs/RAL22_HILTI.pdf)). |
| **ECMR 2027** | [ESTIMATE] late April – mid-May 2027; the 2025 deadline was 4 May ([ECMR 2025](https://ecmr2025.dei.unipd.it/?p=197)) | 6+2 pages, IEEE format | Mobile-robot focus, student-friendly |
| **TAROS 2027** | [ESTIMATE] late March – late April 2027; the 2026 deadline was 24 Apr ([CFP](https://groups.google.com/g/ai-robotics/c/AwWUJAqHDac)) | — | Student-friendly |
| **IROS 2027** | **1 Mar 2027 [CONFIRMED]** ([RAS deadlines](https://www.ieee-ras.org/events/category/deadlines/)) | — | Stretch, simulation-only version |
| ICRA/IROS 2027 workshops | Typically 1–3 months before the conference | 3–8 pages ([RoBoWoMo](https://groups.google.com/g/ai-robotics/c/4hldb-T8tsQ)); mostly non-archival | Early feedback before RA-L |
| WACV 2028 | [ESTIMATE] Round 1 about late June 2027 | — | Only for a rendering-focused version |
| RSS 2027 | Stage 1 passed on 4 Dec 2026 | — | Closed |
| NeurIPS E&D | — | 25.8% acceptance; Croissant metadata mandatory ([NeurIPS blog](https://blog.neurips.cc/2026/12/04/reflections-on-the-neurips-2026-evaluations-datasets-track/)) | Poor fit for a small robotics dataset |

ICRA reviewers do not have to open URLs ([ICRA 2027](https://2027.ieee-icra.org/?p=1964)). Put every key result and the dataset-comparison table (camera height, platform, GT, modalities) in the PDF itself, and attach a video.

**Concrete changes to the 16-week plan.** We do not have the team's week-by-week plan. The schedule below assumes the stated hybrid design and changes what each block delivers.

| Weeks | Work | Exit criterion |
|---|---|---|
| 1–2 | **De-risk the GPU first.** Build the cu128 stack on the RTX 5050. Get SplaTAM-S and MonoGS running on TUM fr1/desk. Install ORB-SLAM3 and RTAB-Map on CPU. | One reproduced TUM number per method, within reason of the published one |
| 3–4 | Freeze the protocol: metrics, culling, held-out-view split, noise script (Intel axial term + grazing-angle dropout + minimum-range clip). Add GS-ICP and LoopSplat. | Protocol document written; noise script validated by comparing real D435i floor depth against the model |
| 5–7 | **Simulation sweep in Habitat-Sim/Replica** (2–3 scenes × 5 heights × clean/noisy). Keep Gazebo for speed and rotation-rate sweeps through the existing ROS 2 pipeline, and present it as the pipeline/control environment, not the realism claim. | All sweep data rendered |
| 8–10 | Real Romi recording at 10 cm and about 30 cm (same camera on a mast), 3 speeds, 2 rotation rates, 2 floor textures, with external GT. Measure GT accuracy. Scan the room if possible. | Sequences recorded and GT accuracy measured |
| 11–12 | Run all methods on everything, including TUM Pioneer and M2DGR Room as anchors. Log failures as data. | Results tables complete |
| 13–14 | Analysis: per-factor effects, sim-versus-real rank correlation, failure mechanisms. | Paper figures and tables |
| 15–16 | Write in RA-L format, record the video, release the repo and data. Consider a short workshop version first. | Submission package |

Cut first if time slips: the second simulator scene set, LoopSplat (fall back to Gaussian-SLAM), and the texture factor. Never cut the real-robot validation or the height sweep. They are the paper.

## Conclusion

The scientific bet behind this paper is concrete and falsifiable. Floor-level views will hit photometric GS trackers harder than geometric or loop-closing ones, and rankings built on Replica-style data will reshuffle at 10 cm. Either outcome is publishable, provided the height factor is isolated cleanly and the real robot confirms or refutes the simulated trend. That changes what "good simulation" means for this project. Gazebo's exact ground truth is necessary but not sufficient. Credibility comes from a recognisable photoreal renderer, a documented D435-style noise model with grazing-angle dropout, and an honest sim-to-real rank comparison.

The 8 GB budget GPU is a constraint, but it also supports the paper's message. A benchmark showing which GS-SLAM methods survive on a $250 card and a $300 robot is more useful to the robotics community than another RTX 4090 leaderboard, provided the paper states that its timing numbers are not comparable to those leaderboards.
