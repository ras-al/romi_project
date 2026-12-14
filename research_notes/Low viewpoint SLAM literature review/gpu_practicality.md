# Practicality of Gaussian-Splatting SLAM on an NVIDIA GeForce RTX 5050 (Blackwell, 8 GB)

Research date: December 2026. Items marked **[Inferred]** are my reasoning from the cited material and are not confirmed by a source. Nobody in the sources tested these SLAM repos on an RTX 5050 specifically. All Blackwell evidence comes from other RTX 50-series cards (5060, 5070 Ti, 5080, 5090), which share compute capability 12.0 (sm_120).

## 1. RTX 5050 specs and the minimum software stack (CUDA, PyTorch, driver)

### Takeaway
Both the desktop and laptop RTX 5050 have 8 GB of VRAM and 2,560 Blackwell CUDA cores (sm_120). To use one you need CUDA 12.8 or newer, PyTorch 2.7.0 or newer built against cu128, and a driver of at least 570.26 (CUDA 12.8 GA). In practice the driver also has to be from a branch that lists the 5050 (575.64.03 or newer on Linux). No SplaTAM/MonoGS-era environment file (CUDA 11.x, Torch 1.12/1.13/2.0/2.1) will run on this card unmodified.

### Cited Findings
- Desktop RTX 5050: 2,560 Blackwell CUDA cores, 8 GB GDDR6, 128-bit bus, about 130 W max draw, from $249, available second half of July 2025. Laptop RTX 5050: 2,560 CUDA cores, 8 GB GDDR7 at 24 Gbps, laptops from $999, available June 24, 2025 — [NVIDIA GeForce news](https://nvidia.com/en-us/geforce/news/rtx-5050-desktop-gpu-and-laptops)
- The desktop 5050 is reported to be the only Blackwell GeForce with GDDR6. The laptop TGP is up to 100 W plus 15 W Dynamic Boost — [PCWorld](https://www.pcworld.com/article/2825838/nvidias-geforce-rtx-5050-is-official-8gb-250-coming-in-july.html), [LaptopMag](https://www.laptopmag.com/laptops/gaming-laptops-pcs/nvidia-rtx-5050-officially-launches). One Yahoo/LaptopMag leak said laptops would ship with GDDR6. This conflicts with NVIDIA's own page, which says GDDR7 — [Yahoo Tech](https://tech.yahoo.com/computing/articles/nvidia-rtx-5050-gpu-leaks-211811192.html)
- sm_120 is the compute capability of GeForce RTX 50-series cards. Blackwell is officially supported starting with CUDA 12.8 — [NVIDIA dev forum](https://forums.developer.nvidia.com/t/cuda-toolkit-12-8-what-gpu-is-sm-120/322128), [gsplat #855 comment citing NVIDIA blog](https://github.com/nerfstudio-project/gsplat/issues/855)
- Minimum driver per the CUDA release notes: CUDA 12.8 GA needs Linux driver >=570.26 (Windows >=570.65). CUDA 12.8 Update 1 needs >=570.124.06 (Windows >=572.61) — [CUDA Toolkit release notes](https://docs.nvidia.com/cuda/cuda-toolkit-release-notes/index.html)
- The Linux 575.64.03 driver release added the GeForce RTX 5050 (desktop and laptop) to the supported-products list. This comes from a user comment, not an NVIDIA document — [GamingOnLinux comment](https://www.gamingonlinux.com/2025/07/nvidia-stable-driver-575-64-03-released/comment_id=280584). Users report the `nvidia-driver-575-open` package working for a 5070 Ti on Ubuntu — [NVIDIA forum](https://forums.developer.nvidia.com/t/linux-drivers-50-series/337225)
- PyTorch 2.7 (April 2025) introduced Blackwell support with prebuilt CUDA 12.8 wheels. It was labelled a prototype feature — [PyTorch 2.7 blog](https://pytorch.org/blog/pytorch-2-7/)
- In a thread titled "RTX 5050 (sm_120) Support Timeline", PyTorch staff (ptrblck) said in Jan, Feb and Jun 2026 that every release from 2.7.0 onward built with CUDA 12.8 or newer supports Blackwell, including sm_120. They referred custom-kernel problems to the authors of those repos. Some users still reported failures, for example on a Dell ProMax 16 with 2.9/2.11/2.12 — [PyTorch forums](https://discuss.pytorch.org/t/rtx-5050-sm-120-support-timeline-when-in-stable-pytorch/224288)
- The typical failure with older wheels: "RTX 5090 with CUDA capability sm_120 is not compatible with the current PyTorch installation… supports sm_50 … sm_90". The fix is cu128 wheels — [PyTorch forums](https://discuss.pytorch.org/t/nvidia-geforce-rtx-5090-with-cuda-capability-sm-120-is-not-compatible-with-the-current-pytorch-installation/216518/22)
- A user confirmed that stable torch 2.7.1 (cu128) works for 3DGS on RTX 50-series without needing nightlies — [graphdeco 3DGS #1215](https://github.com/graphdeco-inria/gaussian-splatting/issues/1215)

### Inferences
- **[Inferred]** Recommended baseline for this project: Ubuntu 22.04, NVIDIA open kernel driver at 575 or newer (580-series is in use on 5090s, see gsplat PR #1034), a system CUDA toolkit of 12.8 (nvcc must know sm_120), `pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128` (torch 2.7.1 is the most-reported working version), Python 3.10.
- **[Inferred]** CUDA 13 is also usable, but the 2026 issue trackers show more build friction with it. CUDA 12.8 with torch 2.7.x is the most-trodden path.
- **[Inferred]** The repo's memory file says the current dev host has no GPU. The splatting work therefore needs the RTX 5050 machine, which must have the stack above installed.

### Gaps
- I found no NVIDIA document that states the exact minimum driver for the RTX 5050. The 575.64.03 figure comes from a community comment.
- I could not confirm the laptop TGP range from NVIDIA directly. It may vary by OEM.

## 2. Compiling custom CUDA extensions (diff-gaussian-rasterization, simple-knn, gsplat) for sm_120

### Takeaway
The extensions do compile and run on RTX 50-series, but only if three things hold. The system nvcc must be 12.8 or newer. PyTorch must be a cu128 build. You must rebuild with sm_120 in the arch list (`TORCH_CUDA_ARCH_LIST="12.0"`, `pip install --no-build-isolation`). Small source patches are common, for example `#include <float.h>`/`<cfloat>` in simple_knn.cu. gsplat has open 2026 reports of "no kernel image" on 5090 and a compile bug fix in an open PR, so pin a version and build from source.

### Cited Findings
- simple-knn fails to compile with CUDA 12.8 for sm_120 (`-gencode=arch=compute_120,code=sm_120`). The fix is to add `#include <cfloat>` to simple_knn.cu. Opened Dec 2025, still open — [graphdeco 3DGS #1296](https://github.com/graphdeco-inria/gaussian-splatting/issues/1296)
- An open issue asks whether Blackwell (RTX 50 / RTX Pro 6000) is supported for building 3DGS — [graphdeco 3DGS #1295](https://github.com/graphdeco-inria/gaussian-splatting/issues/1295)
- A working RTX 5090 + CUDA 12.8 recipe: install the CUDA 12.8 toolkit system-wide (the system nvcc compiles the submodules), add `#include <float.h>` to simple-knn, and use torch cu128. Reported pitfalls are Ubuntu 25.04 (fixed by moving to 24.04), conda cuda-toolkit 12.4 downloads, and installing a non-cu128 torch from the default pip index ("incompatible with sm_120"). One user said stable torch 2.7.1 works — [graphdeco 3DGS #1215](https://github.com/graphdeco-inria/gaussian-splatting/issues/1215)
- An RTX 50-series recipe for Ubuntu 22.04 (WSL2): CUDA 12.8+, `pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128`, `pip install cmake ninja`, then `pip install submodules/diff-gaussian-rasterization --no-build-isolation`, and the same for simple-knn and fused-ssim. A commenter needed gcc-12 instead of gcc-13 on Ubuntu 24.04. Another said a CUDA 11.8 toolkit "could not properly compile these sub-modules" for 50-series — [graphdeco 3DGS #1313](https://github.com/graphdeco-inria/gaussian-splatting/issues/1313)
- A gsplat build with CUDA 12.6 on a 5090 compiled only `compute_90/sm_90` and could not recognise sm_120. The answer was to use CUDA 12.8 or newer — [gsplat #855](https://github.com/nerfstudio-project/gsplat/issues/855)
- gsplat 1.0.0, 1.3.0 and 1.5.3 all crashed with "no kernel image is available" on an RTX 5090 (driver 580.159.03, torch 2.7.1+cu128, CUDA 12.8). Building from source also failed because `cudaEventCreate(&e, cudaEventDisableTiming)` in `Utils.cpp` takes the wrong number of arguments. The fix is `cudaEventCreateWithFlags`. With the fix, splatfacto trained for 700 iterations. The PR was still open in Jul 2026 — [gsplat PR #1034](https://github.com/nerfstudio-project/gsplat/pull/1034), [gsplat PR #1028](https://github.com/nerfstudio-project/gsplat/pull/1028)
- An open issue (Sep 2026) reports "no kernel image" on a 5090 with CUDA 12.8 and torch 2.7.1 — [gsplat #1053](https://github.com/nerfstudio-project/gsplat/issues/1053). Another reports failure to set up on an RTX 5060 under both Windows and WSL — [gsplat #866](https://github.com/nerfstudio-project/gsplat/issues/866)
- An illegal memory access in gsplat MCMC relocation on Blackwell at 8M or more Gaussians — [gsplat #1040](https://github.com/nerfstudio-project/gsplat/issues/1040). That is far beyond SLAM-scale maps. There are also NVIDIA-contributed "Blackwell tolerance fix" and CUDA 13 portability PRs — [gsplat PR #1019](https://github.com/nerfstudio-project/gsplat/pull/1019), [gsplat PR #1085](https://github.com/nerfstudio-project/gsplat/pull/1085)
- The general symptom "no kernel image is available for execution on the device" means a binary was built without sm_120/compute_120 code. NVIDIA forum advice is to compile for `compute_120,sm_120` — [NVIDIA forum](https://forums.developer.nvidia.com/t/rtx-5090-no-kernel-image-is-available-for-execution-on-the-device/337381)
- `nvcc fatal: Unsupported gpu architecture 'compute_120'` means the toolkit is too old — [PyTorch forums](https://discuss.pytorch.org/t/building-from-source-nvcc-fatal-unsupported-gpu-architecture-compute-120/222262)

### Inferences
- **[Inferred]** All the SLAM repos below vendor a fork of the original graphdeco diff-gaussian-rasterization: SplaTAM uses JonathonLuiten's `-w-depth` fork, MonoGS ships its own submodule, and Gaussian-SLAM/LoopSplat use rmurai0610's `-w-pose` fork. They should all respond to the same recipe: cu128 torch, system nvcc 12.8, `export TORCH_CUDA_ARCH_LIST="12.0"`, `pip install --no-build-isolation <path>`, and header patches (`<cfloat>`/`<float.h>`, and possibly `<cstdint>` in the rasterizer headers with newer gcc). The `<cstdint>` fix is from my memory of earlier 3DGS issues and was not verified in this session.
- **[Inferred]** On Ubuntu 22.04, the default gcc-11 works with CUDA 12.8. The gcc-13 problems reported in #1313 apply to 24.04.
- **[Inferred]** For gsplat, `pip install gsplat` prebuilt wheels or the JIT build may not include sm_120. Build from source with `TORCH_CUDA_ARCH_LIST="12.0"` and apply the PR #1034 one-line fix if the compile fails.

### Gaps
- I found no SplaTAM, MonoGS, Gaussian-SLAM, LoopSplat, RTG-SLAM or GS-ICP SLAM GitHub issue mentioning RTX 50 / sm_120 / 5090. Searches of each repo's issues for "5090" and "sm_120" returned nothing. Success on Blackwell is therefore inferred from the 3DGS/gsplat reports, not confirmed for these repos.
- I could not read the comment thread on gsplat #1053 (API timeout), so I do not know whether it was resolved.

## 3. Per-method pinned dependencies, paper hardware, memory, and 8 GB reports

### Takeaway
Every method pins a pre-Blackwell stack, so each needs re-pinning to torch 2.7+/cu128. The Python-only methods (SplaTAM, MonoGS, Gaussian-SLAM, LoopSplat, GS-ICP SLAM, RTG-SLAM's Replica path) should port with moderate effort. Photo-SLAM (C++/LibTorch ≤2.1.2 plus OpenCV built with CUDA) is the hardest to port. On memory, SplaTAM at half resolution (about 3 GB) and MonoGS with `empty_cache` and no GUI are the most realistic on 8 GB. SplaTAM at full resolution (about 9 GB) and Gaussian-SLAM/LoopSplat with default submap sizes are known to OOM on 8–12 GB cards.

### Cited Findings

**SplaTAM (CVPR 2024)**
- `environment.yml` pins Python 3.10, pytorch 1.12.1, cudatoolkit 11.6, and diff-gaussian-rasterization-w-depth @cb65e4b. The README says Torch 1.12 is "not a hard requirement" and that it was also tested with Torch 2.3.0 and CUDA 12.1 — [SplaTAM README](https://github.com/spla-tam/SplaTAM), [environment.yml](https://github.com/spla-tam/SplaTAM/blob/main/environment.yml)
- Memory (author JayKarhade): Replica downsampled to 340×600 takes about 2–3 GB of GPU memory. Full resolution (680×1200) takes about 9 GB. Keyframes are stored on the GPU, so memory grows with sequence length. One user saw more than 20 GB on a 500-frame custom 680×1200 sequence — [SplaTAM #21](https://github.com/spla-tam/SplaTAM/issues/21)
- An RTX 4060 (8 GB) user hit OOM at tracking step 1050 on Replica office0 at default settings. An RTX 4070 (8 GB) user hit the same error. The author's advice was to run at lower resolution via `configs/replica/splatam_s.py` (SplaTAM-S). The 3080 Ti used by the authors has 12 GB — [SplaTAM #124](https://github.com/spla-tam/SplaTAM/issues/124)

**MonoGS / Gaussian Splatting SLAM (CVPR 2024)**
- `environment.yml` pins Python 3.7.13, pytorch 1.12.1, and cudatoolkit 11.6, with a local diff-gaussian-rasterization submodule. The README tells users to change pytorch/cudatoolkit versions "depending on your setup". All experiments ran on an RTX 4090. There is a faster `dev.speedup` branch (up to 10 fps monocular on an RTX 4090) — [MonoGS README](https://github.com/muskie82/MonoGS), [environment.yml](https://github.com/muskie82/MonoGS/blob/main/environment.yml)
- VRAM grows with frame count until OOM on an RTX 3090 (24 GB). This does not happen in headless/eval mode — [MonoGS #101](https://github.com/muskie82/MonoGS/issues/101). The community fix is `torch.cuda.empty_cache()` in the tracking loop in `utils/slam_frontend.py` (around line 164) — [MonoGS #136](https://github.com/muskie82/MonoGS/issues/136). Another OOM report is in `distCUDA2` (simple-knn) — [MonoGS #197](https://github.com/muskie82/MonoGS/issues/197)

**Gaussian-SLAM (Yugay et al.)**
- `environment.yml` pins Python 3.10, pytorch 2.1.2, pytorch-cuda 12.1, and cuda-toolkit 12.1. Tested on RTX 3090 and RTX A6000, Ubuntu 22 and CentOS 7.5 — [Gaussian-SLAM README](https://github.com/VladimirYugay/Gaussian-SLAM)
- An RTX 4070 (12 GB desktop) user hit OOM while merging submaps for evaluation on Replica room0. The author said merging is "VRAM-hungry" and suggested two things: free VRAM first or run merging and evaluation as a separate process, and halve `new_submap_points_num: 600000` and `new_submap_gradient_points_num: 50000` — [Gaussian-SLAM #48](https://github.com/VladimirYugay/Gaussian-SLAM/issues/48)

**LoopSplat (3DV 2025; built on Gaussian-SLAM)**
- `environment.yml` pins Python 3.10, pytorch 2.1.2, CUDA 12.1, numpy 1.26.4, and diff-gaussian-rasterization-w-pose @43e21bf. Tested on Ubuntu 22.04 with CUDA 12.2 on RTX 4090/3090, and on CentOS 7 with CUDA 12.4 on A100/A6000 — [LoopSplat README](https://github.com/GradientSpaces/LoopSplat), [environment.yml](https://github.com/GradientSpaces/LoopSplat/blob/main/environment.yml)

**GS-ICP SLAM**
- README: Python 3.9, pytorch 2.0.0 with pytorch-cuda 11.8, and a C++ `fast_gicp` submodule built with `setup.py install`. A Docker setup is provided — [GS_ICP_SLAM README](https://github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM)
- Open issues report low FPS ([#60](https://github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM/issues/60)) and a floating-point exception crash in the tracker's first `align()` on TUM fr1_desk, reproducible in vanilla source (Jul 2026) ([#61](https://github.com/Lab-of-AI-and-Robotics/GS_ICP_SLAM/issues/61))

**Photo-SLAM (CVPR 2024)**
- C++ system on ORB-SLAM3. Tested on Ubuntu 20.04/22.04 with CUDA 11.8 and Jetson (JetPack 5.1.2, CUDA 11.4). Needs LibTorch "up to 2.1.2" (README example: libtorch 2.0.1+cu118) and OpenCV 4.7/4.8 built from source with opencv_contrib and CUDA. The Jetson used was an AGX Orin 64 GB — [Photo-SLAM README](https://github.com/HuajianUP/Photo-SLAM)

**RTG-SLAM (SIGGRAPH 2024)**
- README: Python 3.9, CUDA 11.7, pytorch 1.13.1. Real data needs a modified ORB-SLAM2 Python binding (Pangolin, OpenCV and boost-python built by script). Replica (synthetic) runs without it. Its abstract claims about half the memory of NeRF-based RGB-D SLAM thanks to a compact opaque/transparent Gaussian representation and optimising only unstable Gaussians — [RTG-SLAM README](https://github.com/MisEty/RTG-SLAM)

### Inferences
- **[Inferred] Feasibility ranking for an RTX 5050 8 GB (most to least practical):**
  1. **SplaTAM**: pure Python with a single rasterizer fork, already tested by its authors on Torch 2.3/CUDA 12.1 (so the code is not tied to Torch 1.12), and documented to run in about 3 GB at half resolution. Use `splatam_s.py`-style downscaling (for example 340×600 or lower) and limit sequence length or keyframe count. Full resolution (about 9 GB) will not fit.
  2. **MonoGS (RGB-D or mono)**: Python. You must bump Python from 3.7 to 3.10 because torch 2.7 does not support 3.7 (general knowledge, not checked against a source in this session). Run headless (`use_gui=False`) and add `torch.cuda.empty_cache()`. Its sliding keyframe window limits optimisation cost, but the paper GPU was an RTX 4090 and growth was reported even on 24 GB in GUI mode. **[Inferred]** Short sequences at TUM 640×480 are likely to fit in 8 GB headless, but this is unverified.
  3. **Gaussian-SLAM / LoopSplat**: the code is torch 2.1/CUDA 12.1-era, so moving to cu128 is a small version step. Default submap sizes OOM'd during merge on a 12 GB 4070, though. Halve `new_submap_points_num` and `new_submap_gradient_points_num` and run evaluation as a separate process. LoopSplat adds registration and loop-closure overhead on top. Its 8 GB fit is untested.
  4. **GS-ICP SLAM**: low dependency weight, but has an open crash bug on TUM (#61) and needs fast_gicp built against the new toolchain.
  5. **RTG-SLAM**: memory-efficient by design, but real-data runs need an ORB-SLAM2 Python binding that is fragile to build.
  6. **Photo-SLAM**: hardest to port. It needs LibTorch built for cu128/sm_120, which is newer than the README's "up to 2.1.2" limit, and a source build of OpenCV-with-CUDA for sm_120 (OpenCV's CUDA modules must be compiled with CUDA 12.8 and `CUDA_ARCH_BIN=12.0`). It does run on a Jetson Orin, so compute and memory are probably fine, but toolchain risk is high.
- **[Inferred]** General 8 GB levers: lower input resolution, fewer mapping and tracking iterations per frame, a smaller keyframe window or fewer stored keyframes (SplaTAM keeps all keyframes on GPU), capped Gaussian densification, headless mode with no GUI or viewer, `PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True` to reduce fragmentation, and running evaluation or mesh extraction as a separate process. The desktop 5050 also drives the display, which takes a few hundred MB of VRAM.

### Gaps
- I did not extract quantitative GPU-memory tables from the papers (SplaTAM, MonoGS, GS-ICP, RTG-SLAM, LoopSplat). Only the README hardware statements and author issue comments above are cited.
- I found no reports of MonoGS, LoopSplat, GS-ICP SLAM, Photo-SLAM or RTG-SLAM running on any 8 GB GPU.
- I did not verify whether newer community forks (for example Python-3.10 MonoGS forks) already exist with cu128 environments.

## 4. gsplat as a maintained rasterizer backend, and SLAM methods built on it

### Takeaway
gsplat (nerfstudio) is the actively maintained alternative to the 2023 graphdeco rasterizer. Its 2026 issue tracker shows NVIDIA contributions and Blackwell-specific fixes. Its Blackwell support was still rough in mid/late 2026, though, with open "no kernel image" reports and an open compile-fix PR. None of the major SLAM repos above use gsplat out of the box.

### Cited Findings
- gsplat's 2026 activity includes NVIDIA-authored PRs ("[NV] … Blackwell tolerance fix", "[NV] 3dgs compact cta rasterizer") and CUDA 13/MSVC portability work — [PR #1019](https://github.com/nerfstudio-project/gsplat/pull/1019), [PR #944](https://github.com/nerfstudio-project/gsplat/pull/944), [PR #1085](https://github.com/nerfstudio-project/gsplat/pull/1085)
- Blackwell problems are still open: [#1053](https://github.com/nerfstudio-project/gsplat/issues/1053), [#866](https://github.com/nerfstudio-project/gsplat/issues/866), [PR #1034](https://github.com/nerfstudio-project/gsplat/pull/1034)
- Searching the SplaTAM and MonoGS issue trackers for "gsplat" found no official gsplat port — [SplaTAM issues](https://github.com/spla-tam/SplaTAM/issues), [MonoGS issues](https://github.com/muskie82/MonoGS/issues)
- A web search surfaced 2DGS-SLAM (PRBonn) as another open RGB-D Gaussian SLAM, but did not confirm it uses gsplat — [arXiv 2506.00970](https://arxiv.org/html/2506.00970v1), [PRBonn/2DGS-SLAM](https://github.com/PRBonn/2DGS-SLAM)

### Inferences
- **[Inferred]** For students, switching a SLAM method's rasterizer to gsplat is a porting project in its own right. Patching the original rasterizer forks for sm_120 is lower risk. gsplat is mainly worth it if you also want offline 3DGS training of the final map (for example nerfstudio splatfacto) on the 5050.

### Gaps
- I could not confirm a well-known, maintained Gaussian-splatting SLAM system built on gsplat. The search was inconclusive, so treat this as unknown rather than non-existent.

## 5. Classical baselines on Ubuntu 22.04 / ROS 2 Humble (CPU): ORB-SLAM3 and RTAB-Map

### Takeaway
RTAB-Map is the easy baseline: Humble binaries via `sudo apt install ros-humble-rtabmap-ros`. ORB-SLAM3 has no official ROS 2 support and needs community forks or wrappers. Its build gotchas on 22.04 are the C++11 to C++14 standard, OpenCV version checks in CMake, Pangolin version, and Sophus/Eigen. Neither needs a GPU.

### Cited Findings
- rtabmap_ros: "ROS 2 Humble minimum required". Binaries for Humble on 22.04 install with `sudo apt install ros-$ROS_DISTRO-rtabmap-ros`. The README says to uninstall the apt binaries before building from source — [rtabmap_ros README](https://github.com/introlab/rtabmap_ros)
- Source builds of rtabmap_ros on Humble can still fail ([#1356](https://github.com/introlab/rtabmap_ros/issues/1356), [#771](https://github.com/introlab/rtabmap_ros/issues/771)). Users have asked about combining it with ORB-SLAM3 odometry on Humble ([#1368](https://github.com/introlab/rtabmap_ros/issues/1368))
- ORB-SLAM3 build problems: C++17 incompatibility (`mnFullBAIdx` bool increment) — [ORB_SLAM3 #550](https://github.com/UZ-SLAMLab/ORB_SLAM3/issues/550); Pangolin build errors — [#374](https://github.com/UZ-SLAMLab/ORB_SLAM3/issues/374)
- The guyuehome fork is "successfully tested in Ubuntu 22.04 and ROS2 Humble" with OpenCV 4.2 or newer, and switches to C++14 — [guyuehome/ORB_SLAM3](https://github.com/guyuehome/ORB_SLAM3). Its ROS 2 wrapper lists Ubuntu 22.04, Humble and OpenCV 4.5.4, and needs ORB-SLAM3 and Pangolin on `LD_LIBRARY_PATH` plus Sophus installed — [guyuehome/ORB_SLAM3_ROS2](https://github.com/guyuehome/ORB_SLAM3_ROS2)
- The ORB-SLAM3 troubleshooting guide lists "OpenCV > 4.4 not found" as a common error. The fix is to edit `find_package(OpenCV …)` in the main and DBoW2 CMakeLists — [ORB_SLAM3 troubleshooting](https://www.mintlify.com/UZ-SLAMLab/ORB_SLAM3/advanced/troubleshooting)
- Advice on Pangolin versions conflicts. One guide says versions that are too new break the build. Another tested v0.9.2 on 24.04 — [CSDN guide](https://blog.csdn.net/skjfhsef/article/details/125911127), [HackMD guide](https://hackmd.io/@dennis40816/rJqjMi6tJe)

### Inferences
- **[Inferred]** Practical recipe: use ORB-SLAM3 from a maintained fork (guyuehome, or thien94 / shanpenghui "Fixed"), build with C++14, use the system OpenCV 4.5.4 from apt, pin Pangolin to a tagged v0.8/v0.9.x, and use the guyuehome ROS 2 wrapper (or run ORB-SLAM3 offline on rosbag-extracted images). Install RTAB-Map from apt. Both run on CPU, so they can run on the GPU-less dev host as well as the 5050 machine.

### Gaps
- I did not verify which ORB-SLAM3 ROS 2 wrapper is the most actively maintained as of December 2026, or whether any of them support RGB-D plus IMU on Humble.
