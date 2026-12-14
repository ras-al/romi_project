# Methods, Benchmarks and Metrics for Gaussian-Splatting / NeRF SLAM and Classical Dense RGB-D SLAM

Legend:
- **[V]** means I checked it this session against the cited page (arXiv abstract or HTML, GitHub API or README).
- **[UNVERIFIED]** means it comes from prior knowledge and was not re-checked this session. Confirm it against the primary source before you cite it.
- Repository licenses come from the GitHub API (`gh api repos/...`) on 2026-12-15. "NOASSERTION" means GitHub could not match a standard SPDX license, which usually means a custom or non-commercial license.

---

## Q1. The main 3DGS SLAM methods, 2023-2026: venue, input, loop closure, speed, code and license

### Takeaway
The main 3DGS SLAM methods form a small set: SplaTAM, MonoGS, GS-SLAM, Gaussian-SLAM, Photo-SLAM, GS-ICP SLAM, RTG-SLAM, CG-SLAM, LoopSplat, GLC-SLAM and Splat-SLAM. Most are RGB-D systems with no loop closure. Loop closure comes either from a feature-based backend (Photo-SLAM uses ORB-SLAM3) or from submap registration (LoopSplat, GLC-SLAM). The methods differ sharply in speed. SplaTAM takes seconds per frame, while GS-ICP SLAM claims about 100 FPS.

Licenses matter for a student benchmark:
- Permissive (MIT, BSD or Apache): SplaTAM, Gaussian-SLAM, GS-ICP SLAM, CG-SLAM and LoopSplat.
- GPL-3.0: Photo-SLAM and RTG-SLAM.
- Custom license (likely the Inria non-commercial 3DGS license): MonoGS.

### Cited Findings

**Summary table.** Repo, license and stars are [V] via the GitHub API on 2026-12-15. Other cells are marked individually.

| Method | Venue | Input | Loop closure / global opt. | Reported speed | Code (license) |
|---|---|---|---|---|---|
| SplaTAM (Keetha et al.), arXiv 2312.02126 | CVPR 2024 [V, repo description] | RGB-D | No [UNVERIFIED] | Tracking 2.70 s/frame and mapping 4.89 s/frame; 404.5 MiB map; 18.5 GiB peak GPU on Replica office0 [V, LoopSplat Table 7] | github.com/spla-tam/SplaTAM (BSD-3-Clause), 2,234 stars |
| MonoGS / "Gaussian Splatting SLAM" (Matsuki, Murai, Kelly, Davison), arXiv 2312.06741 | CVPR 2024 Highlight and Best Demo [V, repo description] | Mono, RGB-D (stereo in repo [UNVERIFIED]) | No loop closure; windowed keyframe optimisation [UNVERIFIED] | System about 0.5-3 FPS [UNVERIFIED] | github.com/muskie82/MonoGS (NOASSERTION, likely the Inria 3DGS non-commercial license [UNVERIFIED]) |
| GS-SLAM (Yan et al.), arXiv 2311.11700 | CVPR 2024 Highlight [V, repo description] | RGB-D | No [UNVERIFIED] | About 8 FPS claimed [UNVERIFIED] | Only the modified rasterizer is public: github.com/yanchi-3dv/diff-gaussian-rasterization-for-gsslam (NOASSERTION). No full SLAM code found. |
| Gaussian-SLAM (Yugay, Li, Gevers, Oswald), arXiv 2312.10070 | arXiv preprint. Venue unconfirmed [UNVERIFIED]. | RGB-D | No; uses submaps | Not checked | github.com/VladimirYugay/Gaussian-SLAM (MIT) |
| Photo-SLAM (Huang et al.), arXiv 2311.16728 | CVPR 2024 [V, repo description] | Mono, stereo, RGB-D [V, repo description] | Yes, through ORB-SLAM3 tracking and loop closure [V, GLC-SLAM text notes it "depends on ORB-SLAM-style" loop closure] | Real-time, including on Jetson [UNVERIFIED] | github.com/HuajianUP/Photo-SLAM (GPL-3.0) |
| GS-ICP SLAM (Ha, Yeon, Yu), arXiv 2403.12550 | ECCV 2024 [V] | RGB-D | No; tracks with G-ICP [V, survey] | "100FPS Gaussian Splatting SLAM" in README title. Default scripts are "Limited to 30 FPS"; separate "unlimited tracking speed" scripts exist [V]. | github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM (MIT) |
| RTG-SLAM (Peng et al.), arXiv 2404.19706 | ACM SIGGRAPH 2024 [V, repo description] | RGB-D | Has an ORB-based backend for pose refinement [UNVERIFIED] | Real-time, about 17 FPS [UNVERIFIED] | github.com/MisEty/RTG-SLAM (GPL-3.0) |
| CG-SLAM (Hu et al.), arXiv 2403.16095 | ECCV 2024 [UNVERIFIED] | RGB-D | No; uses an uncertainty-aware Gaussian field | About 15 Hz [UNVERIFIED] | github.com/hjr37/CG-SLAM (Apache-2.0) |
| LoopSplat (Zhu et al.), arXiv 2408.10154 | 3DV 2025 Oral [V, repo] | RGB-D | Yes; registers 3DGS submaps for loop edges, then pose-graph optimisation [V] | Tracking 0.83 s/frame, mapping 0.93 s/frame, 1.36 s per registration edge; 49.7 MiB map; 7.0 GiB peak GPU (Replica office0, RTX 3090) [V] | github.com/GradientSpaces/LoopSplat (MIT) |
| GLC-SLAM (Xu, Li, Chen, Liu, Niu; Beihang), arXiv 2409.10982 | arXiv preprint; no venue found [V] | RGB-D [V] | Yes; global-to-local loop closure over 3DGS submaps [V] | Tracking 1.07 s/frame, mapping 0.80 s/frame, 7.0 GiB peak GPU (office0, RTX 3090) [V] | No code link in paper [V]. Guessed GitHub repos returned 404. |
| Splat-SLAM (Sandström et al.), arXiv 2405.16544 | CVPR 2025 Workshop (VOCVALC) [V, CVF open access] | RGB only (mono) | Yes; online loop closure and global BA with a deformable 3DGS map [V] | Not checked | github.com/eriksandstroem/Splat-SLAM (no license file detected) [V] |
| Loopy-SLAM (Liso et al.), neural point clouds rather than 3DGS | CVPR 2024 [UNVERIFIED] | RGB-D | Yes [V, survey table marks global BA and loop closure] | Registration 12.0 s per edge [V, LoopSplat Table 7] | Not checked |

Sources for the table:
- [SplaTAM repo](https://github.com/spla-tam/SplaTAM)
- [MonoGS repo](https://github.com/muskie82/MonoGS)
- [GS-SLAM rasterizer repo](https://github.com/yanchi-3dv/diff-gaussian-rasterization-for-gsslam)
- [Gaussian-SLAM repo](https://github.com/VladimirYugay/Gaussian-SLAM)
- [Photo-SLAM repo](https://github.com/HuajianUP/Photo-SLAM)
- [GS-ICP SLAM repo](https://github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM)
- [RTG-SLAM repo](https://github.com/MisEty/RTG-SLAM)
- [CG-SLAM repo](https://github.com/hjr37/CG-SLAM)
- [LoopSplat paper](https://arxiv.org/html/2408.10154v2) and [repo](https://github.com/GradientSpaces/LoopSplat)
- [GLC-SLAM paper](https://arxiv.org/html/2409.10982v1)
- [Splat-SLAM (CVPRW 2025)](https://openaccess.thecvf.com/content/CVPR2025W/VOCVALC/papers/Sandstrom_Splat-SLAM_Globally_Optimized_RGB-only_SLAM_with_3D_Gaussians_CVPRW_2025_paper.pdf) and [repo](https://github.com/eriksandstroem/Splat-SLAM)

**Reported accuracy, part 1: ATE RMSE in cm, averages from the Tosi et al. survey** [V] ([survey HTML](https://arxiv.org/html/2402.13255v3)).
- TUM RGB-D (fr1/desk, fr2/xyz, fr3/office average):
  - ORB-SLAM2 RGB-D 1.0
  - BAD-SLAM 1.5
  - Kintinuous 3.2
  - SplaTAM 3.3
  - GS-SLAM 3.7
  - MonoGS RGB-D 1.6
  - GS-ICP SLAM 2.4
  - CG-SLAM 2.0
  - RTG-SLAM 1.1
  - Point-SLAM 3.0
  - NICE-SLAM 2.5
  - GO-SLAM 1.1
  - DROID-SLAM (RGB) 1.7
  - MonoGS (RGB) 4.4
- Replica average:
  - iMAP 2.58
  - NICE-SLAM 1.95
  - Co-SLAM 0.86
  - ESLAM 0.63
  - MonoGS 0.58
  - Point-SLAM 0.52
  - GS-SLAM 0.50
  - SplaTAM 0.36
  - Loopy-SLAM 0.29
  - CG-SLAM 0.27
  - GS-ICP SLAM 0.16
- ScanNet average:
  - SplaTAM 11.88
  - Point-SLAM 12.19
  - NICE-SLAM 9.63
  - Co-SLAM 9.37
  - CG-SLAM 8.08
  - Loopy-SLAM 7.7
  - GO-SLAM 6.54
- Replica train-view PSNR, average dB:
  - NICE-SLAM 24.42
  - ESLAM 27.80
  - SplaTAM 34.11
  - GS-SLAM 34.27
  - Point-SLAM 35.17
  - MonoGS 37.50
  - GS-ICP SLAM 38.83
  - Photo-SLAM (RGB) 33.30

**Reported accuracy, part 2: the LoopSplat paper's tables** [V] ([LoopSplat](https://arxiv.org/html/2408.10154v2)). ATE RMSE in cm:

| Method | Replica | ScanNet++ | ScanNet | TUM |
|---|---|---|---|---|
| SplaTAM | 0.38 | 89.41 | 16.6 | 5.48 |
| MonoGS | 0.32 | 12.88 | 15.2 | 4.02 |
| Gaussian-SLAM | 0.31 | 3.08 | 18.4 | 6.08 |
| Loopy-SLAM | 0.29 | — | 7.7 | 3.85 |
| LoopSplat | 0.26 | 2.05 | 8.4 | 3.33 |
| ORB-SLAM2 | — | — | — | 1.98 |

Point-SLAM scores 511.24 cm on ScanNet++, which shows how photometric-only tracking can diverge.

**Reported accuracy, part 3: the GLC-SLAM paper's tables** [V] ([GLC-SLAM](https://arxiv.org/html/2409.10982v1)).
- GLC-SLAM ATE: 0.23 (Replica), 2.23 (TUM), 9.2 (ScanNet). Replica PSNR: 41.07.
- Baselines in the same paper:
  - SplaTAM: 0.38 / 3.25 / 11.9
  - Gaussian-SLAM: 0.31 / 3.14 / 17.1
  - Photo-SLAM: 0.60 / 1.32 / —

**Notable newer GS-SLAM work, 2025-2026.** These are arXiv IDs from search results only. I did not check details beyond the titles [UNVERIFIED].
- GauS-SLAM: Dense RGB-D SLAM with Gaussian Surfels — [arXiv 2505.01934](https://arxiv.org/pdf/2505.01934). Compares against SplaTAM and Gaussian-SLAM on Replica and other datasets, per search snippet.
- 2DGS RGB-D SLAM with MASt3R-based loop closure and relocalisation — [arXiv 2506.00970](https://arxiv.org/pdf/2506.00970).
- VTGaussian-SLAM: RGB-D SLAM for large-scale scenes with view-tied Gaussians — [arXiv 2506.02741](https://arxiv.org/pdf/2506.02741). Gives per-scene ATE on Replica, TUM and ScanNet.
- Large-Scale Gaussian Splatting SLAM — [arXiv 2505.09915](https://arxiv.org/pdf/2505.09915). Merges submaps through loop closure.
- CaRtGS: real-time GS-SLAM — [arXiv 2410.00486](https://arxiv.org/pdf/2410.00486).
- Robust GS-SLAM with loop closure for rotating multi-RGB-D rigs — [arXiv 2409.20111](https://arxiv.org/abs/2409.20111).
- GSFF-SLAM (semantic feature-field GS-SLAM) — [arXiv 2504.19409](https://arxiv.org/pdf/2504.19409).
- SplatMAP (monocular) — [arXiv 2501.07015](https://arxiv.org/pdf/2501.07015).
- VarSplat: uncertainty-aware 3DGS for robust RGB-D SLAM — [arXiv 2603.09673](https://arxiv.org/pdf/2603.09673).
- MyGO-Splat (RGB-only) — [arXiv 2606.29738](https://arxiv.org/pdf/2606.29738).
- GeoGS-SLAM (monocular, geometric priors) — [arXiv 2607.11184](https://arxiv.org/pdf/2607.11184).
- Geometry-Aware Online Mapping for 3DGS SLAM — [arXiv 2608.14902](https://arxiv.org/pdf/2608.14902).
- LightSplat: real-time 3DGS SLAM with loop closure — [arXiv 2609.07274](https://arxiv.org/pdf/2609.07274).
- Dynamic-scene variants: D²GSLAM — [arXiv 2512.09411](https://arxiv.org/pdf/2512.09411); LVD-GS — [arXiv 2510.22669](https://arxiv.org/pdf/2510.22669).
- Multi-agent work is surveyed in [A Survey on Collaborative SLAM with 3DGS, arXiv 2510.23988](https://arxiv.org/html/2510.23988v1). It covers, for example, MAGiC-SLAM and GRAND-SLAM.

### Inferences
- Published numbers for the same method on the "same" dataset differ between papers. SplaTAM's TUM ATE is 3.3 cm in the survey, 3.25 in GLC-SLAM and 5.48 in LoopSplat, because the papers average different TUM sequences (3 versus 5). MonoGS ScanNet and Gaussian-SLAM ScanNet values also differ (17.1 versus 18.4). A student benchmark should re-run every method under one protocol and state the sequence list explicitly, rather than copy numbers between papers.
- For a ROS 2 / Gazebo robot pipeline, practical shortlist candidates for reproducible, permissively licensed baselines are:
  - SplaTAM (BSD-3)
  - GS-ICP SLAM (MIT; fast)
  - Gaussian-SLAM and LoopSplat (MIT)
  - CG-SLAM (Apache-2.0)
  - MonoGS: likely usable for research only, given its non-SPDX license.
- Photo-SLAM, RTG-SLAM and ORB-SLAM3 are GPL-3.0. This matters only if code is redistributed.
- Photometric-only trackers (SplaTAM, Point-SLAM) degrade badly on real or noisy data (ScanNet, ScanNet++), even though they win on Replica. Methods with ICP, feature-based or loop-closure components are more robust. This is relevant to low-viewpoint robot data, which is likely to be noisier than Replica.

### Gaps
- I did not verify from primary papers the exact FPS for MonoGS, GS-SLAM, RTG-SLAM and CG-SLAM, or the venues for Gaussian-SLAM and CG-SLAM.
- I found no GLC-SLAM code.
- I did not retrieve the license text for MonoGS (GitHub reports "NOASSERTION").
- I did not verify venues or code for the 2025-2026 papers.
- I could not retrieve the survey's runtime/memory table (Table V). The survey states only that runtimes were measured on a single RTX 3090.

---

## Q2. Existing surveys and benchmarks of NeRF/3DGS SLAM

### Takeaway
No dedicated, independently re-run benchmark of GS-SLAM methods turned up. The main reference is Tosi et al.'s survey, which collects results reported in the papers under a shared protocol. The "NeRF vs Gaussian" DOCS 2024 paper is a small conference study. Surveys agree on four points:
- 3DGS methods give much better rendering, more than 10 dB over early NeRF SLAM.
- On real data, 3DGS tracking is still behind ORB-SLAM2 and BAD-SLAM unless the method adds an external tracker or global BA / loop closure.
- Train-view rendering metrics are biased.
- Reported numbers are not always comparable across papers.

### Cited Findings
- **Tosi, Zhang, Gong, Sandström, Mattoccia, Oswald, Poggi, "How NeRFs and 3D Gaussian Splatting are Reshaping SLAM: a Survey", arXiv:2402.13255.** Versions: v1 20 Feb 2024, v3 27 Mar 2025 ("updated to November 2024"). It is an arXiv preprint; no venue is listed. — [arXiv](https://arxiv.org/abs/2402.13255)
  - It reviews RGB-D and RGB radiance-field SLAM. It tabulates tracking (ATE) on TUM, ScanNet and Replica, rendering on Replica, reconstruction, and runtime/memory on an RTX 3090. — [HTML](https://arxiv.org/html/2402.13255v3)
  - Finding: most radiance-field methods trail BAD-SLAM and ORB-SLAM2 on TUM RGB-D. The best results come from methods with external trackers or global BA and loop closure, and the survey names NGEL-SLAM, Q-SLAM and GO-SLAM as the most accurate. On Replica, CG-SLAM, HF-GS SLAM and GS-ICP SLAM are strongest among Gaussian methods, but they "struggle with noise and complex scenes." — [HTML](https://arxiv.org/html/2402.13255v3)
  - Finding: Gaussian and neural-point methods improve PSNR by "over 10dB" over earlier neural SLAM. GS-ICP SLAM has the highest average Replica PSNR (38.83). — [HTML](https://arxiv.org/html/2402.13255v3)
  - On evaluation, the survey agrees with SplaTAM that "assessing the same training views used as input may introduce biases due to high model capacity and potential overfitting," and supports novel-view protocols. — [HTML](https://arxiv.org/html/2402.13255v3)
  - It says its selection of cross-verified results is "not exhaustive," and that methods using external trackers (DROID-SLAM, DPVO) are not directly comparable to standalone systems. — [HTML](https://arxiv.org/html/2402.13255v3)
- **Zhou et al., "Evaluating Modern Approaches in 3D Scene Reconstruction: NeRF vs Gaussian-Based Methods", arXiv:2408.04268.** Published at the 6th Int. Conf. on Data-driven Optimization of Complex Systems (DOCS 2024), pp. 926-931, DOI 10.1109/DOCS63458.2024.10704527. — [arXiv](https://arxiv.org/abs/2408.04268)
  - It compares NeRF-based and Gaussian-based methods (NICE-SLAM, SplaTAM) against ORB-SLAM2 on Replica and ScanNet, measuring tracking accuracy, mapping fidelity and view synthesis. — [arXiv](https://arxiv.org/abs/2408.04268)
  - Findings: NeRF is best at view synthesis but slower. Gaussian methods are fast and expressive but "lack comprehensive scene completion." NICE-SLAM and SplaTAM are described as more robust than ORB-SLAM2 in dynamic and complex environments. — [arXiv](https://arxiv.org/abs/2408.04268)
  - Caveat: that last claim conflicts with the Tosi survey's TUM tables, where ORB-SLAM2 beats SplaTAM on ATE: 1.0 cm versus 3.3 cm. — [Tosi survey](https://arxiv.org/html/2402.13255v3)
- **Chen et al., "A Survey on 3D Gaussian Splatting", arXiv:2401.03890.** It has a performance section with Replica and ScanNet tables comparing NICE-SLAM, Point-SLAM, Co-SLAM, Gaussian-SLAM and GS-SLAM. Per search snippet, it reports that GS-SLAM reaches competitive accuracy about 578 times faster than Point-SLAM. — [arXiv](https://arxiv.org/html/2401.03890) (snippet only)
- **Co-SLAM's "Neural SLAM Evaluation Benchmark"** (Wang et al., CVPR 2023). It re-runs iMAP, NICE-SLAM, Vox-Fusion, ESLAM and Co-SLAM under one protocol on Replica, ScanNet, TUM and SyntheticRGBD, and it standardises mesh culling. It notes that tracking and mapping "FPS" are per optimisation cycle, "not the system's real-time FPS". — [neural_slam_eval](https://github.com/JingwenWang95/neural_slam_eval) (Apache-2.0)
- A collaborative-SLAM survey covers multi-agent GS-SLAM. — [arXiv 2510.23988](https://arxiv.org/html/2510.23988v1)
- Other surveys exist that I did not open this session [UNVERIFIED]:
  - "3D Gaussian Splatting in Robotics: A Survey" (arXiv 2410.12262)
  - "Recent Advances in 3D Gaussian Splatting" (Wu et al.)

### Inferences
- The field has no neutral, re-run benchmark of GS-SLAM methods comparable to Co-SLAM's neural-SLAM benchmark. A student benchmark that re-runs SplaTAM, MonoGS, GS-ICP SLAM, LoopSplat and classical baselines under one protocol, especially on robot or low-viewpoint data, would fill a real gap.
- The DOCS 2024 study is a weak source (small venue, abstract-level claims). Cite the Tosi survey as the primary reference.

### Gaps
- My searches did not find a dedicated 2025-2026 "GS-SLAM benchmark" paper that re-runs methods independently. One may exist; a targeted search on Google Scholar is recommended.
- I could not extract the Tosi survey's runtime/memory table or its reconstruction table numbers.

---

## Q3. Classical baselines commonly used in GS-SLAM papers

### Takeaway
On TUM RGB-D, GS-SLAM papers almost always cite a fixed set of classical rows: ORB-SLAM2/3, BAD-SLAM, Kintinuous, ElasticFusion and BundleFusion. DROID-SLAM (and GO-SLAM, which builds on it) is the standard learned-tracking baseline. RTAB-Map and plain KinectFusion/TSDF rarely appear as rows in GS-SLAM tables. TSDF-fusion does appear in NeRF-SLAM reconstruction comparisons. For a robotics (ROS 2) benchmark, RTAB-Map and ORB-SLAM3 RGB-D are the natural classical baselines, even though GS papers seldom include RTAB-Map.

### Cited Findings
- LoopSplat's TUM table includes BAD-SLAM, Kintinuous, ORB-SLAM2, ElasticFusion, BundleFusion, Cao et al. and Yan et al. as classical rows. ORB-SLAM2 averages 1.98 cm on its 5-sequence set. — [LoopSplat](https://arxiv.org/html/2408.10154v2)
- The Tosi survey's TUM table includes Kintinuous (3.2), ORB-SLAM2 RGB-D (1.0), BAD-SLAM (1.5), DROID-SLAM RGB (1.7) and ORB-SLAM2 RGB (1.6). — [survey](https://arxiv.org/html/2402.13255v3)
- ScanNet ground-truth poses come from BundleFusion, which may make them less accurate than TUM's motion-capture ground truth. — [survey](https://arxiv.org/html/2402.13255v3)
- The Zhou et al. DOCS 2024 study used ORB-SLAM2 as its "traditional SLAM" baseline. — [arXiv](https://arxiv.org/abs/2408.04268)
- Repositories and licenses [V, GitHub API]:
  - ORB-SLAM3: [UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3), GPL-3.0
  - ORB-SLAM2: [raulmur/ORB_SLAM2](https://github.com/raulmur/ORB_SLAM2), GPL-3.0 per README [UNVERIFIED]; API reports NOASSERTION
  - RTAB-Map: [introlab/rtabmap](https://github.com/introlab/rtabmap), BSD-style per README [UNVERIFIED]; API reports NOASSERTION; actively maintained, last push Dec 2026
  - ElasticFusion: [mp3guy/ElasticFusion](https://github.com/mp3guy/ElasticFusion), NOASSERTION; non-commercial research license [UNVERIFIED]
  - BundleFusion: [niessner/BundleFusion](https://github.com/niessner/BundleFusion), NOASSERTION; last push 2020
  - DROID-SLAM: [princeton-vl/DROID-SLAM](https://github.com/princeton-vl/DROID-SLAM), BSD-3-Clause
- Citations [UNVERIFIED as to exact bibliographic details]:
  - ORB-SLAM3: Campos et al., IEEE T-RO 2021, arXiv 2007.11898
  - ORB-SLAM2: Mur-Artal & Tardós, T-RO 2017, arXiv 1610.06475
  - RTAB-Map: Labbé & Michaud, J. Field Robotics 2019
  - ElasticFusion: Whelan et al., RSS 2015 / IJRR 2016
  - BundleFusion: Dai et al., ACM TOG 2017
  - KinectFusion: Newcombe et al., ISMAR 2011
  - DROID-SLAM: Teed & Deng, NeurIPS 2021, arXiv 2108.10869
  - BAD-SLAM: Schöps et al., CVPR 2019

### Inferences
- On TUM, ORB-SLAM2/3 RGB-D gives ATE of about 1-2 cm. That is still as good as or better than most GS-SLAM methods, so it is the essential tracking baseline. RTAB-Map is the obvious ROS 2-native dense-mapping baseline; it outputs point clouds or meshes that can be scored with the same reconstruction metrics. KinectFusion/TSDF (for example Open3D's TSDF integration with GT or estimated poses) is a cheap geometry upper or lower bound.

### Gaps
- I did not verify which GS papers include RTAB-Map. The papers I checked do not.
- I did not verify DROID-SLAM RGB-D averages on ScanNet in the survey.

---

## Q4. Standard datasets: Replica, TUM RGB-D, ScanNet, ScanNet++

### Takeaway
The four datasets play different roles:
- **Replica** is synthetic, clean and the "easy" case. Use it for rendering and reconstruction because GT meshes exist.
- **TUM RGB-D** is real Kinect data with motion-capture GT. It is the tracking reference, but it has no GT mesh.
- **ScanNet** is real, noisy and has motion blur. Its GT poses come from BundleFusion, so its ATE is relative to that pseudo-GT.
- **ScanNet++** has high-quality laser scans, DSLR and iPhone captures, and held-out views for proper novel-view evaluation.

### Cited Findings
- **Replica:** 18 photorealistic indoor scenes with dense meshes, HDR textures and 88 semantic classes. SLAM sequences are rendered synthetically, so they lack specularities and motion blur. — [Tosi survey](https://arxiv.org/html/2402.13255v3)
  - Standard SLAM split [UNVERIFIED]: the 8 scenes rendered by iMAP/NICE-SLAM (room0-2, office0-4), 2,000 frames each at 1200×680.
  - Paper: Straub et al. 2019, arXiv 1906.05797 [UNVERIFIED ID].
- **TUM RGB-D:** 39 sequences from handheld and robot platforms. Kinect colour and depth at 640×480, with GT from a motion-capture system. — [Tosi survey](https://arxiv.org/html/2402.13255v3)
  - Common GS subsets are fr1/desk, fr2/xyz and fr3/office (survey, GLC-SLAM). SplaTAM and LoopSplat use 5 sequences, adding fr1/desk2 and fr1/room [UNVERIFIED].
  - Paper: Sturm et al., IROS 2012 [UNVERIFIED].
- **ScanNet:** 2.5M images from 1,513 scans of 707 spaces, with poses, reconstructions, semantics and CAD models. Poses come from BundleFusion. — [Tosi survey](https://arxiv.org/html/2402.13255v3)
  - Common scenes are 0000, 0059, 0106, 0169, 0181 and 0207 [UNVERIFIED].
  - Paper: Dai et al., CVPR 2017 [UNVERIFIED].
- **ScanNet++:** 460 high-resolution indoor reconstructions with more than 1,000 semantic classes, plus DSLR and iPhone RGB-D sequences. — [Tosi survey](https://arxiv.org/html/2402.13255v3)
  - LoopSplat evaluates novel-view synthesis on held-out ScanNet++ test views at 876×584 after 10K iterations of global refinement. — [LoopSplat](https://arxiv.org/html/2408.10154v2)
  - Paper: Yeshwanth et al., ICCV 2023 [UNVERIFIED].
- **Other datasets seen in this literature:** ETH3D-SLAM, EuRoC MAV, 7-Scenes, NeuralRGBD (10 synthetic scenes with simulated depth noise), Bonn dynamic RGB-D (24 dynamic and 2 static sequences), KITTI and Newer College. — [Tosi survey](https://arxiv.org/html/2402.13255v3)
- **Co-SLAM's benchmark** adds SyntheticRGBD and a custom RealSense D435i "MyRoom" sequence. — [neural_slam_eval](https://github.com/JingwenWang95/neural_slam_eval)

### Inferences
- None of these datasets has a low-height ground-robot viewpoint. All are handheld or head-height, except some TUM "robot" (Pioneer) sequences [UNVERIFIED: TUM fr2/pioneer_* exist]. TUM's Pioneer sequences are the closest existing low-viewpoint real data with GT, and they are known to be hard. A simulated Romi or Gazebo dataset with GT poses and a GT mesh would make it possible to report the full Replica-style metric set from a low viewpoint.

### Gaps
- I did not confirm the exact resolutions or frame counts of the Replica SLAM sequences, or the standard ScanNet++ scene IDs.

---

## Q5. Metrics and tools: definitions and thresholds

### Takeaway
The standard reporting set has four groups:
- **Tracking:** ATE RMSE in cm after alignment, via the TUM scripts or `evo`. RPE is optional.
- **Geometry:** Accuracy, Completion and Completion Ratio at 5 cm (NICE-SLAM style) or Precision/Recall/F1 at 1 cm (Point-SLAM, Gaussian-SLAM and LoopSplat style), on culled meshes, plus Depth L1.
- **Rendering:** PSNR, SSIM and LPIPS. Training-view scores are optimistic; prefer held-out views.
- **Efficiency:** per-frame tracking and mapping time or FPS, peak GPU memory and map size.

### Cited Findings
- **ATE RMSE.** Translation-only Euclidean error between estimated and GT positions after trajectory alignment, usually reported as RMSE in cm. — [Tosi survey](https://arxiv.org/html/2402.13255v3)
  - Tools: `evo` (`evo_ape`, `evo_rpe`; [MichaelGrupp/evo](https://github.com/MichaelGrupp/evo), GPL-3.0, actively maintained) [V].
  - The TUM benchmark scripts `evaluate_ate.py` and `evaluate_rpe.py` use Horn/Umeyama alignment [UNVERIFIED].
  - For RGB-D, alignment is SE(3) with no scale. For monocular input, use Sim(3) (`evo -as`) [UNVERIFIED].
- **RPE.** Relative pose error over a fixed interval (for example 1 s or per frame). It measures local drift and is reported less often in GS-SLAM papers (from the TUM benchmark; [UNVERIFIED] definition detail).
- **Reconstruction metrics** — [Tosi survey](https://arxiv.org/html/2402.13255v3):
  - Accuracy (cm): mean distance from points sampled on the reconstructed mesh to the nearest GT point.
  - Completion (cm): mean distance from points sampled on the GT mesh to the nearest reconstructed point.
  - Precision (%): share of reconstructed points within threshold d.
  - Recall, also called Completion Ratio (%): share of GT points within d.
  - F-score: harmonic mean of precision and recall.
  - L1-Depth (cm): absolute difference between depths rendered from the reconstructed and GT meshes at random viewpoints.
  - Threshold conventions [UNVERIFIED from primary PDFs; the NICE-SLAM PDF fetch failed]:
    - iMAP and NICE-SLAM use d = 5 cm for Completion Ratio, and evaluate Depth L1 on about 1,000 random views.
    - Point-SLAM, Gaussian-SLAM and LoopSplat report Precision, Recall and F1 at 1 cm. LoopSplat meshes with marching cubes at a stated voxel size and computes F1 against GT mesh vertices, but the fetched text did not give the threshold. — [LoopSplat](https://arxiv.org/html/2408.10154v2)
- **Mesh culling** is required because neural maps extrapolate into unobserved space. — [neural_slam_eval](https://github.com/JingwenWang95/neural_slam_eval)
  - Frustum-only (iMAP, NICE-SLAM) leaves artefacts, for example behind walls.
  - Frustum plus occlusion (Neural-RGBD, GO-Surf) can remove valid occluded geometry.
  - Co-SLAM's frustum plus occlusion plus virtual cameras is the most complete option.
  - State which culling you used; results are not comparable across culling strategies.
- **PSNR, SSIM and LPIPS.**
  - LoopSplat computes them on full-resolution renders of training views and acknowledges this "may be overly optimistic." — [LoopSplat](https://arxiv.org/html/2408.10154v2)
  - SplaTAM and the Tosi survey warn about overfitting bias in training-view evaluation. — [survey](https://arxiv.org/html/2402.13255v3)
  - Novel-view protocol: held-out ScanNet++ test views. — [LoopSplat](https://arxiv.org/html/2408.10154v2)
  - Other details vary between papers [UNVERIFIED]: LPIPS backbone (VGG vs AlexNet), resolution, and whether every frame or every Nth frame is rendered. Report all of these.
- **Gaussian-SLAM submap caveat.** Gaussian-SLAM's rendering numbers come from per-submap rendering, not a global map. They are therefore "not directly comparable" (Replica PSNR 42.08 vs LoopSplat 36.63). — [LoopSplat](https://arxiv.org/html/2408.10154v2)
- **Efficiency reporting conventions.**
  - LoopSplat reports tracking and mapping in s/frame, registration in s/edge, embedding (map) size in MiB and peak GPU in GiB. — [LoopSplat](https://arxiv.org/html/2408.10154v2)
  - GLC-SLAM reports ms/iteration and s/frame on Replica office0 with an RTX 3090. — [GLC-SLAM](https://arxiv.org/html/2409.10982v1)
  - Co-SLAM's benchmark warns that per-iteration "FPS" is not real-time system FPS. — [neural_slam_eval](https://github.com/JingwenWang95/neural_slam_eval)
  - GS-ICP SLAM's 100 FPS claim depends on an "unlimited" mode, while its default scripts cap at 30 FPS. — [GS-ICP SLAM README](https://github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM)
- **The de-facto efficiency reference** is Replica office0 on a single RTX 3090. Used by LoopSplat, GLC-SLAM and the Tosi survey. — [LoopSplat](https://arxiv.org/html/2408.10154v2), [GLC-SLAM](https://arxiv.org/html/2409.10982v1), [survey](https://arxiv.org/html/2402.13255v3)

### Inferences
- A literature-comparable protocol would include:
  1. ATE RMSE in cm (evo, SE(3) alignment, all frames), plus RPE for drift.
  2. Acc, Comp and Comp-Ratio at 5 cm, plus F1 at 1 cm and 5 cm, on meshes culled the Co-SLAM way, plus Depth L1.
  3. PSNR, SSIM and LPIPS on both training views and held-out views (for example every 8th frame withheld, or a separate test trajectory).
  4. Wall-clock end-to-end FPS, per-frame tracking and mapping time, peak GPU memory, and map size in MB and number of Gaussians.
- Because the host has no GPU (per project memory), the GPU-memory and FPS columns will not be comparable to RTX 3090 literature numbers. State the hardware explicitly, or run those columns on separate GPU hardware.

### Gaps
- I could not fetch the NICE-SLAM PDF (it exceeded the size limit), so the 5 cm completion-ratio threshold and the 1,000-view Depth L1 protocol are unverified. Check them in NICE-SLAM (arXiv 2112.12130, CVPR 2022) Section 4.
- I did not verify the exact F1 threshold used by Point-SLAM, Gaussian-SLAM or LoopSplat.
- I did not verify the alignment details in the TUM scripts.
