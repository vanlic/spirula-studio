# LCC Studio 2.7 视频重建逆向与复现

LCC 将普通视频抽成有序 JPEG，用共享内参的增量 SfM 恢复相机和稀疏点，随后去畸变、执行多视图稠密重建，再训练 3D Gaussian Splatting（3DGS）。图片序列入口复用抽帧后的重建流程。本文对应 **Windows Universal 2.7.0.019 / Build 0.17.0.5-vulkan**。原版流程和参数来自随包配置及二进制控制流。随包 FFmpeg 的抽帧已在实拍视频上执行，后续由 Spirula 获得相机和高斯 PLY。原版 GUI 从 SfM 到模型导出的整链结果未实测。

## 1. 样本与原软件复现

采用一段 **71 秒、1280×720、H.264、SDR、约 60 FPS** 的单镜头 MP4，固定焦距和曝光，缓慢绕静态目标走一圈。保持画面重叠与平移视差，避免只在原地转动。设置 **2 FPS、标准效率（NORMAL，档 2）、最大高斯点数 12M、跨平台优化关、坏曝光优化关**。12M 是本对照设置。实际训练容量以任务的 `--capacity` 为准。使用具备 PLY 导出权限的账号可取得同格式的对照结果。

1. 在「马上生成 → 视频重建」选择「视频」，导入一个片段，显式设置上述参数，开始重建。
2. 完成后记录报告中的输入类型、抽帧率、源视频编码／分辨率、注册覆盖和模型体积。可用时启用 Creator Data，保留实际训练图像、相机模型和稀疏点，以及随任务保存的日志。在「我的模型」导出 PLY，保留最高精度层和配套文件。
3. 要单独验证抽帧阶段，按第 2 节生成 JPEG，再把同一目录作为「图片序列」输入，沿用相同重建参数，使用新的任务目录。比较注册数、相机轨迹与相同位姿下的渲染。相机和场景采用视觉尺度，比较不同重建的坐标前需用共享相机拟合 Sim(3)。

视频入口接收 MP4、MOV、WebM，解码范围为 H.264、H.265、AV1、VP9，手册把时长上限定为 1000 s，分辨率范围写为 720–4090 px。采样选项按时长计算，`T ≤ 250 s` 可用 1／2／4 FPS，`250 < T ≤ 500 s` 可用 1／2 FPS，`500 < T ≤ 1000 s` 可用 1 FPS。图片序列接收 50–1000 张同分辨率 JPG、JPEG、PNG，最长边 4090 px。两个入口均使用普通透视图像。普通视频的采样档和效率档是两个独立参数。[Windows 2.7 视频重建手册](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/01-lcc-studio/v2.7.0/16-%E8%A7%86%E9%A2%91%E9%87%8D%E5%BB%BA.html) · [重建参数与导出说明](https://docs.xgrids.com/en-us/06-lixel-cybercolor/01-lcc-studio/v2.7.0/06-model-reconstruction.html)

同版 Windows 的 FFprobe 预检代码要求两边均 ≥720 px，时长检查接受 `0 < T ≤ 1000`。构造帧率菜单的比较条件更具体，三个范围是 `0.01 < T < 250`、`250.01 < T < 500` 和 `500.01 < T < 1000`。切在临界秒附近的素材可能通过时长检查后仍拿到空的帧率选项。需贴近边界交付时，可用 249、499、999 秒这三个整数时长。

## 2. 抽帧与中间数据

主程序从任务的 `VideoDecodeFPS` 组装 FFmpeg 输出选项。先建 `images/video0/`，再写 `000001.jpg` 等固定宽度的序号。源图宽高以 4096 为内部缩放上限，等比缩小，Lanczos 插值。保留原版的输出端 `-r` 和 JPEG `-q:v 0`。

```powershell
$ffmpeg = 'C:/Program Files (x86)/LccStudio/plugins/build/runfiles/ffmpeg.exe'
$clip = (Resolve-Path './input.mp4').Path
$work = Join-Path (Get-Location).Path 'lcc-video-repro'
if (Test-Path -LiteralPath $work) { throw "Choose a fresh output directory: $work" }
$frames = Join-Path $work 'images/video0'
New-Item -ItemType Directory -Path $frames | Out-Null
$fps = 2
$scale = "scale='min(4096,iw)':'min(4096,ih)':force_original_aspect_ratio=decrease:flags=lanczos"
& $ffmpeg -i $clip -r $fps -q:v 0 -vf $scale "$frames/%06d.jpg"
if ($LASTEXITCODE -ne 0) { throw 'FFmpeg failed' }
$frameCount = @(Get-ChildItem -LiteralPath $frames -File -Filter '*.jpg').Count
if ($frameCount -eq 0) { throw 'No extracted frames' }
"Extracted frames: $frameCount"
```

用安装包里的 **FFmpeg 7.1** 可重放同一个采样器。输出端 `-r` 要在 `-i` 后，FFmpeg 按输出时间基丢帧或复制帧。实测 71.116622 s 的 VFR 视频得到 **144** 张，同一视频改用 FFmpeg 8.1.1 的 `-vf fps=2` 得到 **142** 张。校验帧数以实际文件为准。图片序列入口跳过 FFmpeg，按文件名次序准备 JPEG 或 PNG，保留同一镜头且统一尺寸。

## 3. 相机和稀疏场景

| 阶段 | 原版实现及有效参数 |
| --- | --- |
| 局部特征 | `test_feature_extractor.exe` 从 `images/` 写 `database.db`。设备文件 `device_video.yaml.enc` 设 `map_type=video`、`single_camera=true`、`single_camera_per_folder=false`、`camera_model=RADIAL`、`force_rtk=false`。视频预算键 `max_num_features_video` 在四档质量文件均缺省，原生初始化值 **10000** 特征／图。通用 `max_num_features=3000` 属于另一字段。 |
| 全局描述子 | `test_global_descriptor_extractor.exe` 计算 MegaLoc 描述子，写 `retrieval_database/video0/`。设备配置 `retrival_topK=1000`（沿用原拼写）、`similarity_threshold=0.30`、`keep_topK=75`。 |
| 候选与几何验证 | `test_squential_matcher.exe`（原文件拼写）匹配邻帧和回环。四档均为 `overlap_video=10`、`loop_detection=true`、`loop_detection_num_images_video=60`、`loop_detection_period_video=1`、`loop_detection_max_num_features_video=5120`，设备配置 `use_rig_group=false`。10 是顺序窗口，60 是回环候选预算，75 是检索保留上限。匹配结果回写数据库。 |
| 弱匹配增强 | `EnableMatchEnhancement=true` 时运行 `test_match_enhancer.exe`，使用基础候选图对、SuperPoint 和 LightGlue，写 `database_enhancement.db`。`VideoOption` 构造阶段开启该开关。弱匹配参数见下表。 |
| 增量建图 | `test_sfm.exe` 读图像和匹配库，传 `--sfm_config_file sfm_config.yaml.enc`、质量及设备配置和 `--keep_max_reconstruction 1`，写 `sfm_result/`。从双视图种子起步，三角化图像轨迹，用 2D–3D PnP 注册新相机，随模型增长执行局部和全局 BA，再筛掉几何不稳的点。按 COLMAP 约定解释相机，`X_cam = R_w2c X_world + t_w2c`。 |

本机 Vulkan 安装的权重在 `plugins/build/config/loopy/`，MegaLoc 用 `xloc.param` 与 `xloc.bin`，增强用 `xextractor.param/.bin` 和 `xmatcher.param/.bin`。主程序另有 ONNX 路径。使用安装包原样启动可保留模型与运行器的版本配对。

特征库的 `RADIAL` 是一份共享内参 `[f,cx,cy,k1,k2]`。增量配置 `VIDEO_0` 另外写有 `camera_model=OPENCV`。两处位于不同的配置层，原软件复现应保留两者。读导出的 `cameras.bin` 验证实际模型 ID 和参数。依据配置层推断同一镜头的训练相机模型容易出错，去畸变时应直接使用稀疏模型里的内参。

### SfM 增量参数

| 作用 | `sfm_config.yaml.enc` 的 `VIDEO_0` |
| --- | --- |
| 种子 | `init_min_tri_angle=16°`，`init_max_error=4 px`，`init_min_num_inliers=100` |
| 扩图与 PnP | `find_next_images_nearest=3`，`find_next_images_low_weight=0.5`，`reg_min_ratio=0.25` |
| 三角化 | `tri_min_angle=2°`，`filter_min_angle=2°`，`tri_max_num_trials=500` |
| BA | `local_max_refinements=1`，`ba_local_max_num_iterations=25`，`ba_global_images_ratio=1.2`。质量文件另设 `max_num_iterations=100`，`max_cluster_size=-1`，`max_each_cluster_iteration=5`，`max_whole_cluster_iteration=2`。 |
| Group BA | `if_use_group_ba=true`，`image_number_threshold_groupba=200`，`max_latest_images_num=20`，`max_group_image_num=20`，`group_similarty_ratio=0.3` |
| Group BA 触发量 | `add_new_3dpoints_num=100`，`add_new_3dpoints_ratio=0.2`，`project_err_threshold=6 px`，`max_project_err_num=60`，`err_more_than_ratio=0.2` |
| 点分布 | `if_use_distribute_3dpoints=true`，`image_number_threshold_distribute=100`，`max_3dpoints_to_distrubute=5000`，`distribute_feature_number=128`，`distribute_feature_type=1`（按格网和像素误差） |
| 坐标 | `if_use_gnss=false`，`noorm_coord=false`。配置的 GNSS 门槛 `min_image_number_for_gnss=50`、`reg_with_rtk_opti_distance=2.0` 和 `reg_with_rtk_check_time=1` 随 GNSS 路径生效。 |

### SuperPoint 和 LightGlue 参数

| 作用 | `match_enhancer_config.yaml.enc` |
| --- | --- |
| 验证阈值 | `skip_sift_inliers=30`，`min_sp_inliers=30` |
| 局部特征 | `superpoint_max_image_size=1024`，`superpoint_max_num_features=2048`，`block_size=1225` |
| 候选 | `include_low_sift_matched_pairs=true`，`include_sequential_pairs=true`，`sequential_overlap=5`，`sequential_quadratic_overlap=false`，`sequential_use_rig_group=true`，`sequential_skip_strong_sift_pairs=true`，`max_enhance_pairs=0` |
| 检索可选支路 | `include_retrieval_pairs=false`。该支路配置为 MegaLoc，`retrieval_topK=50`，`max_retrieval_pairs_per_image=50`，`retrieval_similarity_threshold=0.38`。 |
| 执行 | `extract_superpoint=true`，`clear_sp_database=true`，`run_matching=true` |

## 4. 去畸变、稠密点与 3DGS

原版调度将视频加入 `video_mvs` 任务列表。SfM 之后生成 `perspective_mvs_<编号>/`，以透视图和对应的 COLMAP 外参运行 `DensifyPointCloud.exe`，写 `scene_dense_<编号>.ply`。稠密阶段以共视和三角化角选邻图，以级联 PatchMatch 在每个视图估计深度和法线，再用跨视图一致性融合三维点。视频与航拍走共用 MVS 调度，`video_mvs` 是任务类型，配置参数来自该次任务的质量文件。四个普通质量文件均没有 `densify`、`fusion` 段，以下为该 EXE 的编译缺省。

| 阶段 | `DensifyPointCloud.exe` 缺省参数 |
| --- | --- |
| 邻视图 | `min_triangulation_angle=1.5°`，`triangulation_angle_percent=75`，`max_neighbors_num=12`，`neighbor_coverage_selection=false`，`same_camera_only=false` |
| PatchMatch | `cascade_num_levels=3`，`cascade_debug_coarse_only=false`，`cascade_use_depth_range=false`，`cascade_reduce_fine_search=false`，`prop_neighbor_count=3`，`smooth_amp_depth=0.08`，`smooth_amp_normal=0.08`，`smooth_sigma_depth=0.005`，`smooth_sigma_normal_deg=8.5°` |
| 像素及批次 | `speckle_size=100`，`depth_diff_threshold=0.01`，`image_sample_step=1`，`max_pixels_per_view=200000`，`gpu_batch_size=2` |
| 融合 | `min_consistent_views=4`，`depth_rel_th=0.006`，`normal_angle_deg=45°`，`fuse_search_radius=4`，`max_view_per_point=32`，`fuse_color=false`，`save_visibility=false`，`truncate_max_depth=true`，`enable_spill=true` |
| 可见性与占据 | `gpu_visibility=true`，`vis_depth_th=0.005`，`vis_batch_size=100000000`，`occupancy_filter=true`，`occ_threshold=0.1`，`occ_min_hits=2`，`occ_depth_abs=-1`，`occ_depth_k=1`，`occ_max_dist=-1` |

### MVS 点云如何参与高斯训练

**原版用 MVS 点云初始化高斯。** `stageMVSLidar` 把 `video_mvs` 返回的 PLY 路径追加到 `SceneDensePlys`，训练命令逐个传 `--ply-path`。`ReconstructScene.exe` 通过 `dense_ply_file` 交给 `Dataset::LoadDensePoints`，读取 PLY 的 XYZ。初始化器把稠密点和 SfM 稀疏点放入同一批种子，并用邻点间距设初始尺度。PLY 种子初始不透明度为 **0.1**。同版训练器的共用加载配置为 `load_points_from_ply=1`、`ply_points_downsample=0.2`、`dense_points_max_count=12000000`。最后一个数限制合计加载的稠密种子，与训练的 `--capacity` 独立。

在已核对的 Vulkan 图像训练路径中，**没有发现把 MVS 深度、法线或点云坐标作为逐步损失的真值**。图像子步用照片做颜色监督，另有 `DepthTransparencyGradient`，输入是同一视图渲染出的深度、中位深度和剩余透射率，以及可选图像掩码。它约束高斯自己渲染出的几何。独立的 `StepLidar` 以激光回波做深度监督，只有加载了雷达帧才执行。普通视频的 MVS PLY 走的是种子入口。

### 训练与导出

`DivideScene.exe` 是共用的可见像素分区工具。允许分区时每块预算为 **24 GPixels**。视频构造器起始值 `Block3DGS=false`、`OutOfCore=false`，单一小场景按一块验收。`ReconstructScene.exe` 加载相机、照片和初始化点，按可见性渲染带位置、尺度、旋转、不透明度及颜色的高斯，最小化渲染和照片之间的误差，通过增密和剪枝调整点集。后处理可执行 `ReconstructDownsample.exe` 生成 LOD，再封装原生模型。PLY 对照应固定 LOD 和 SH 设置。

| `quality_N.yaml.enc` 的 Gaussian 参数 | 0 PREVIEW | 1 LOW | 2 NORMAL | 3 HIGH |
| --- | ---: | ---: | ---: | ---: |
| `max-image-size`（px） | 1920 | 4608 | 4608 | 4608 |
| `iteration` | −16 | −24 | −24 | −24 |
| `lod-iteration` | −2 | −3 | −3 | −3 |
| `ply-point-initialize-opacity` | 0.1 | 0.1 | 0.1 | 0.1 |
| `division-gpixels` | 24 | 24 | 24 | 24 |

训练器按 `iteration > 0 ? iteration : 19999 − iteration × N` 求主训练步数，`N` 是该批次实际加载的训练图数。NORMAL 下 144 张全部加载时为 **23,455** 步。容量由 `--capacity` 控制。`VideoOption` 结构构造时填入 2 FPS、质量字符串 `3`、跨平台优化开、容量 25,600,000、坏曝光优化关。任务调用可覆盖这些构造值。质量文件的通用 `out_fps=1/1/2/3` 和 `frame_step=24/24/12/8` 与用户视频入口独立，后者把 `VideoDecodeFPS` 写到 `-r`。关闭跨平台优化可请求带 SH 的原版结果，实际阶数读导出的 PLY 属性。Linux API 文档另行规定自己的容量范围、显存公式和视频请求参数。[Linux 1.6 视频任务 API](https://docs.xgrids.com/en-us/06-lixel-cybercolor/05-lcc-studio-linux/v1.6.0/06-api-reference.html#410-create-a-video-reconstruction-job)

下表给出同版 `ReconstructScene.exe` 在普通扫描模式下打印的共用训练配置。视频质量文件没有覆盖这些键。原软件对照应保留任务自身的生效配置，视频没有扫描模式的 LiDAR 输入。

| 作用 | 共用训练配置观测值 |
| --- | --- |
| 图像目标 | Huber 权重 0.8，SSIM 权重 0.2 |
| 初始化与增密 | 稀疏点初始 opacity 0.1，PLY 点初始 opacity 0.1，`densify_grad_threshold=0.0002`，`densify_size_threshold=8` |
| 剪枝 | `prune_opacity_threshold=0.005`，终止阈值 0.005，迭代剪枝比例阈值 0.1，迭代剪枝权重阈值 50 |
| 学习率 | 位置 0.001，SH 0.1，opacity 0.05，scale 0.005，rotation 0.001，appearance 0.05，encoder 0.001，qvec 0.00001，tvec 0.001 |
| 外观与相机 | `optimize_encoding=1`、`optimize_appearance=1`、`optimize_extrinsics=1`、`optimize_distortion=1`、`coarse_to_fine=1` |

## 5. 用 Spirula 从抽帧重建到 PLY

在仓库根目录运行第 2 节，再执行下列命令。需要构建 Vulkan 可执行文件时运行 `build_develop.bat -DSS_BACKEND=vulkan`。本次验证用 Vulkan 执行 SfM 与训练。已生成的 COLMAP 数据也可交给同仓库的 CUDA 训练器。

```powershell
$spirula = (Resolve-Path './build_vulkan/spirula.exe').Path
& $spirula sfm auto "$work/images" -o $work `
  --data-type video --quality high --features sift --pairs sequential `
  --overlap 10 --sequence video0 --camera-mode single --camera-model radial `
  --max-image-size 4096 --max-features 10000 --max-error 3 `
  --init-min-tri-angle 16 --min-pnp-ratio 0.25 --ba-growth 1.2 --max-models 1
if ($LASTEXITCODE -ne 0) { throw "SfM failed or incomplete: $LASTEXITCODE" }
foreach ($file in 'cameras.bin', 'images.bin', 'points3D.bin') {
  if (!(Test-Path -LiteralPath "$work/sparse/0/$file" -PathType Leaf)) { throw "Missing $file" }
}

& $spirula train 3dgs --data $work --data-format colmap `
  --num-iterations 6000 --max-steps 6000 --cap-max 750000 --sh-degree 3 `
  --depth-supervision-weight 0 --disable-viewer 1 --output-dir-prefix "$work/train-output"
if ($LASTEXITCODE -ne 0) { throw "Training failed: $LASTEXITCODE" }
$ply = Get-ChildItem -LiteralPath "$work/train-output" -File -Recurse -Filter splat.ply |
  Sort-Object LastWriteTime -Descending | Select-Object -First 1
if (!$ply) { throw 'Missing Gaussian PLY' }
$ply.FullName
```

固定 `--pairs sequential` 是为了在 100 张以上继续使用有序候选及回环，避免受到 Spirula 自动选像对策略的影响。Spirula 的回环检索、局部 BA、点初始化和 3DGS 实现有自己的配置。命令中的 `--max-error 3` 是 Spirula 的像对／建图阈值，`6000` 步与 `750000` 点是固定的实测预算。训练从 COLMAP 读取带畸变内参的图像。代码中的 `--max-models 1` 保留主连通模型，所以必须核对覆盖率。图片序列复现可直接新建 `$work/images/video0` 并填入同分辨率的图像，以排序后的文件名表示采集顺序，然后运行本节。[Spirula SfM 参数](../../src/sfm/README.md#options)

本节的实测用 SfM 稀疏点初始化。要复现稠密点初始化，可在同一 COLMAP 坐标系准备带 RGB 的普通 PLY，在训练命令加 `--seed-pointcloud "$work/seed.ply"`，继续设 `--depth-supervision-weight 0`。该参数会替换数据集的默认种子。做稀疏点与稠密点联合初始化时，把两类点都写入 `seed.ply`。当前仓库还可以用 `spirula dense` 生成稠密种子。[外部种子 PLY 约定](../datasets.md#seed-points) · [Spirula 稠密重建](../dense.md#running-the-command)

验收时确认至少 90% 的帧注册，平均重投影误差 ≤2 px，轨迹覆盖整圈，`splat.ply` 的 `element vertex` 在 1 到 750000 之间，并含 `opacity`、`scale_0`、`rot_0`、`f_dc_0`。SH3 输出还含 `f_rest_44`。加载 PLY 检查目标背面、遮挡边界和漂浮点。跨实现比较时用相同留出位姿和同一颜色空间，避免把训练日志中当前帧的 PSNR 当作留出视角分数。注册不足时，先看失败帧是否集中在转角、遮挡或镜头切换处。对 250 s 内的连续视频可改用 4 FPS 重抽并用新目录开跑，确保相邻视图包含足够视差。

## 6. 实测与证据定位

实拍样本来自本地，SHA-256 为 `ef867d3c2998bc7567dd7ed3d675d54b5b50005e748ecf0a5e53409feb3a16a1`。本机用 RTX 4070 12 GB、驱动 621.01、Spirula `2026.10.30 (a293234-dirty)`。随包 FFmpeg 在 2 FPS 输出 144 张。第 5 节的 SfM 保留 **3296/3315** 个已验证图对、**144/144** 个已注册视图、**93,190** 个稀疏点，观测重投影误差平均 **0.618 px**、中位 **0.511 px**，SfM 总计 16.197 s。

训练完成 **6000** 步，用时 **73.954 s**，写出包含 **749,969** 个高斯的 SH3 PLY，文件大小 185,993,843 B。检查了二进制 PLY 的顶点计数、颜色、不透明度、尺度和旋转属性。该结果以原版 FFmpeg 抽帧和 Spirula 重建得到。

| 二进制 | 定位方法 |
| --- | --- |
| `LccStudio.exe` 输入预检 | RVA `0xD52924–0xD529FD` 比较编码标识，`0xD52C6A–0xD52C83` 检时长，`0xD52EC8–0xD52EDA` 检分辨率，`0xD53288 / 0xD53498 / 0xD5360B` 构造时长对应的帧率选项。 |
| `LccStudio.exe` | RVA `0xD851E0` 初始化视频选项，Go 字段表 `0x6A18C00` 给出 `VideoDecodeFPS`、`LCCMaxPoints` 等字段。调度 `0xD7DE41` 进入 `processVideoSfm` (`0xD787E0`)。抽帧、特征、描述子、顺序匹配、增强、增量恢复的调用点依次为 `0xD78C69 / 0xD79040 / 0xD792B5 / 0xD79521 / 0xD79800 / 0xD79A40`。`BuildFFmpegArgs` 为 `0xD8DD20`，`--capacity` 组装在 `0xD80502–0xD80546`。 |
| `test_feature_extractor.exe` | 缺项初始化 `0x82B00` 写 10000，键读取 `0x8363A`，选择视频特征预算 `0x38CDA–0x38CFA`。 |
| `test_squential_matcher.exe` | 视频专用窗口／回环键读取 `0xB5EC6–0xB6000`。 |
| `test_sfm.exe` | `0xBC960–0xBC9B2` 读取 `VIDEO_0`。REA PE 资源记录 `ev_0fb251aadf05f396b740a2b6479d12763e527980c0ba136e9dd746e11d305ad5` 核对样本身份。 |
| `DensifyPointCloud.exe` | 主程序的 `0xD7F8E9–0xD7F904` 创建 `video_mvs` 类型任务，`0xD7E149` 调 MVS，`0xD7A7AA` 构造稠密工具命令，`0xD8EC02` 获取质量文件。稠密工具缺省构造 `0x90F0` 和 `0x8A90`，YAML 键绑定 `0x31550–0x3406C`。 |
| `ReconstructScene.exe` | `0x3648E` 注册 `--ply-path`，`0x3916E` 读取，`0x2702C` 调 `LoadDataset`。`0x27ADF–0x27AF2` 计算主训练步数，`NumImages` 对应当前加载批次。 |
| MVS PLY 进入训练 | 主程序 `0xD9FF7C–0xDA006C` 把 `video_mvs` 结果追加到 `SceneDensePlys`，字段表 RVA `0x6A08520`。`0xD81F0A–0xD81F50` 把该列表变成 `--ply-path`。 |
| `GaussianReconstruct.dll` | `LoadDensePoints` 在 `0x1E278` 调 `ReadPly`，`0x1E347–0x1E363` 保存 PLY 点，`InitializeCloud` 在 `0xA9BB2–0xA9C01` 合并种子并调 `AddPoints`。`0xAB5B1–0xAB5C3` 检查雷达帧再调 `StepLidar`，`0xAB99F` 进入图像损失，`0xA60D0–0xA673B` 构造及派发深度与透射率梯度。 |

| 文件 | SHA-256 |
| --- | --- |
| `LccStudio.exe` | `882489fd64eb8606a73067dcd37a625ab2aa0b41cdd3ea09553f5a0eed3b70d5` |
| `plugins/build/runfiles/ffmpeg.exe` | `9ebafbcfc0dec3901efdd075669e039d2d5c7f2c852c033f61db77569f3bce04` |
| `plugins/build/config/device_video.yaml.enc` | `328fe6616df8b59205852b7c9d1c80af59035b7396decb6a26f45d17af08c9b0` |
| `plugins/build/config/sfm_config.yaml.enc` | `1d6da1e4319c21d65da2c32cd8c334e5ace577005e76a583b9e2cd8b971f4691` |
| `plugins/build/config/quality_2.yaml.enc` | `3d46dd584c816ffb6cf2e9f1d11dabb166c1daa1b7db2710b0fe77abcb32a86f` |
| `test_feature_extractor.exe` | `b38a09ece167f7d28eaa0606e2615d3dd3ba99a86bbf218481549c765e6f8dff` |
| `test_squential_matcher.exe` | `170fdcf50f477b36b1588f6b098e04b0d482318953acdab8baf04fca34b6e1ed` |
| `test_sfm.exe` | `b87882da6d3fbc06d34cc9dc0cd0b3ed36fd1e0a14d504b1195636ef6f9923a1` |
| `DensifyPointCloud.exe` | `c475866b462c6777981b63126698abf6e01a7ec75cf946d2ec89e07db1845685` |
| `ReconstructScene.exe` | `642daf7f23578e149e2609d91f694e91b78333fa9973252fd01d2182ba721a31` |
| `GaussianReconstruct.dll` | `3eee5f41f9b06c07a07618ee340b8244d5473cab38402b409232e731db3f7ed9` |

## 7. MVS 稠密种子对照

复用第 6 节的 144 张原图和已求出的相机内外参，文件名排序后从第 1 张起每隔 8 张留出一张。两组均在 126 张训练图上训练，在同一组 18 张留出图上评分。SfM 标定仍来自全序列，两组使用同一份 93,190 个 SfM 种子。MVS 从输入模型中删除留出相机的图像记录及轨迹观测，留出图片既不作参考图也不作匹配源图。

试验组用 COLMAP 4.1.1 CUDA 做去畸变、PatchMatch 和几何一致性融合。保留全部原稀疏点，在融合的有限点中以固定随机数种子无放回抽取 20%，合计以训练容量 750,000 为上限。两组都设置 6,000 步、SH3、75 万点容量、训练图采样种子 0 和深度监督权重 0。该试验检验稠密点初始化对结果的影响。COLMAP 和 LCC 的 PatchMatch、融合以及 Spirula 和 LCC 的训练器有各自的实现。[COLMAP 稠密重建 CLI](https://colmap.github.io/cli.html)

### 重放命令

在第 5 节生成的 COLMAP 数据集上运行。下例在仓库根目录执行，`$work` 仍指向第 5 节的数据集。把 `$colmap` 改为本机 CUDA 版 COLMAP 的路径。将下文 Python 代码保存为当前目录的 `merge-seeds.py`，验证环境为 Python 3.12 与 NumPy 2.5.0。

```powershell
$data = (Resolve-Path $work).Path
$trial = Join-Path (Get-Location).Path 'lcc-mvs-seed-trial'
$colmap = (Get-Command colmap.exe -ErrorAction Stop).Source
$spirula = (Resolve-Path './build_vulkan/spirula.exe').Path
if (Test-Path -LiteralPath $trial) { throw "Choose a fresh output directory: $trial" }
New-Item -ItemType Directory -Path "$trial/sparse-train-only" | Out-Null

$names = @(Get-ChildItem "$data/images/video0" -File -Filter '*.jpg' |
    Sort-Object Name | ForEach-Object { 'video0/' + $_.Name })
if ($names.Count -ne 144) { throw "Expected 144 registered frames, got $($names.Count)" }
$heldOut = for ($i=0; $i -lt $names.Count; $i+=8) { $names[$i] }
$heldOut | Set-Content -Encoding ascii "$trial/held-out.txt"

& $colmap image_deleter --input_path "$data/sparse/0" `
    --output_path "$trial/sparse-train-only" --image_names_path "$trial/held-out.txt"
if ($LASTEXITCODE -ne 0) { throw 'Removing hold-out views failed' }
& $colmap image_undistorter --image_path "$data/images" `
    --input_path "$trial/sparse-train-only" --output_path "$trial/mvs" `
    --output_type COLMAP --max_image_size 1280
if ($LASTEXITCODE -ne 0) { throw 'Undistortion failed' }
$cfg = "$trial/mvs/stereo/patch-match.cfg"
(Get-Content -LiteralPath $cfg) -replace '^__auto__, .*$', '__auto__, 12' |
    Set-Content -LiteralPath $cfg -Encoding ascii
& $colmap patch_match_stereo --workspace_path "$trial/mvs" --workspace_format COLMAP `
    --PatchMatchStereo.gpu_index 0 --PatchMatchStereo.max_image_size 1280 `
    --PatchMatchStereo.geom_consistency 1 --PatchMatchStereo.filter_min_triangulation_angle 1.5 `
    --PatchMatchStereo.num_iterations 3 --PatchMatchStereo.num_samples 10 `
    --PatchMatchStereo.window_step 2 --PatchMatchStereo.cache_size 8
if ($LASTEXITCODE -ne 0) { throw 'PatchMatch failed' }
& $colmap stereo_fusion --workspace_path "$trial/mvs" --workspace_format COLMAP `
    --input_type geometric --output_path "$trial/scene_dense.ply" `
    --StereoFusion.min_num_pixels 4 --StereoFusion.max_reproj_error 2 `
    --StereoFusion.max_depth_error 0.006 --StereoFusion.max_normal_error 45
if ($LASTEXITCODE -ne 0) { throw 'Stereo fusion failed' }
python ./merge-seeds.py "$data/sparse/0/points3D.bin" "$trial/scene_dense.ply" "$trial/sparse-plus-mvs.ply"
if ($LASTEXITCODE -ne 0) { throw 'Seed merge failed' }

$train = @('train', '3dgs', '--data', $data, '--data-format', 'colmap',
    '--num-iterations', '6000', '--max-steps', '6000', '--cap-max', '750000', '--sh-degree', '3',
    '--depth-supervision-weight', '0', '--disable-viewer', '1', '--eval-mode', 'interval',
    '--eval-interval', '8', '--eval-lpips', '0', '--save-eval-images', '1')
& $spirula @train --seed-pointcloud sparse --output-dir-prefix "$trial/sparse-run"
if ($LASTEXITCODE -ne 0) { throw 'Sparse training failed' }
& $spirula @train --seed-pointcloud "$trial/sparse-plus-mvs.ply" --output-dir-prefix "$trial/dense-run"
if ($LASTEXITCODE -ne 0) { throw 'Dense seed training failed' }
```

<details>
<summary>merge-seeds.py</summary>

```python
import math
import struct
import sys
from pathlib import Path

import numpy as np

XYZ = ("x", "y", "z")
RGB = ("red", "green", "blue")
SEED_TYPE = np.dtype([(name, "<f8") for name in XYZ] + [(name, "u1") for name in RGB])
PLY_TYPES = {"float": "<f4", "double": "<f8", "uchar": "u1"}


def read_sparse(model):
    point = struct.Struct("<QdddBBBdQ")
    with model.open("rb") as stream:
        count, = struct.unpack("<Q", stream.read(8))
        points = np.empty(count, dtype=SEED_TYPE)
        for index in range(count):
            _, x, y, z, r, g, b, _, track = point.unpack(stream.read(point.size))
            points[index] = (x, y, z, r, g, b)
            stream.seek(track * 8, 1)
    return points


def read_dense(path):
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply" or stream.readline().strip() != b"format binary_little_endian 1.0":
            raise ValueError("Expected a binary little-endian COLMAP PLY")
        count = 0
        fields = []
        for raw in stream:
            words = raw.decode("ascii").split()
            if not words or words[0] == "comment":
                continue
            if words[0] == "element":
                if words[1] != "vertex" or fields:
                    raise ValueError("Expected only the vertex element")
                count = int(words[2])
            elif words[0] == "property":
                fields.append((words[2], PLY_TYPES[words[1]]))
            elif words[0] == "end_header":
                break
        points = np.fromfile(stream, np.dtype(fields), count)
        if len(points) != count or not count:
            raise ValueError("Missing or truncated dense points")
        return points


def main():
    sparse_path, dense_path, out_path = map(Path, sys.argv[1:])
    sparse = read_sparse(sparse_path)
    dense = read_dense(dense_path)
    valid = np.flatnonzero(np.logical_and.reduce([np.isfinite(dense[key]) for key in XYZ]))
    count = min(math.floor(0.2 * len(valid)), 750000 - len(sparse))
    if count <= 0:
        raise ValueError("No room for MVS seeds")
    keep = np.sort(np.random.default_rng(20261202).choice(valid, count, replace=False))
    combined = np.empty(len(sparse) + count, dtype=SEED_TYPE)
    combined[:len(sparse)] = sparse
    for name in XYZ + RGB:
        combined[name][len(sparse):] = dense[name][keep]
    header = f"ply\nformat binary_little_endian 1.0\nelement vertex {len(combined)}\n"
    header += "".join(f"property double {name}\n" for name in XYZ)
    header += "".join(f"property uchar {name}\n" for name in RGB)
    with out_path.open("xb") as stream:
        stream.write((header + "end_header\n").encode("ascii"))
        combined.tofile(stream)
    print(f"SfM={len(sparse)} MVS_fused={len(dense)} MVS_finite={len(valid)} MVS_kept={count} total={len(combined)}")


if __name__ == "__main__":
    main()
```

</details>

### 本机结果

COLMAP 为 126 张训练图各写出一份光度深度图和一份几何一致性深度图。PatchMatch 用时 407.0 s，融合用时 20.6 s。融合得到 1,213,287 个有效点，按 20% 抽到 242,657 个，加上 93,190 个原稀疏点，共 335,847 个训练种子。训练器日志确认了这个输入点数。

| 指标 | SfM 稀疏种子 | SfM + MVS 种子 |
| --- | ---: | ---: |
| 加载的初始点 | 93,190 | 335,847 |
| 首条达到 750,000 高斯的进度日志 | 第 4,801 步 | 第 2,201 步 |
| 训练耗时（s） | 76.35 | 86.45 |
| 导出高斯数 | 749,952 | 749,978 |
| 留出 PSNR（dB） | 26.571 | 26.698 |
| 留出 SSIM | 0.89428 | 0.89596 |
| 留出 RGB L1 | 0.03490 | 0.03475 |
| 颜色校正后 PSNR（dB） | 28.073 | 28.317 |
| 颜色校正后 SSIM | 0.88665 | 0.88973 |

两组的坐标变换文件及 18 张评估参考图逐字节一致。加入 MVS 后，18 个视角中有 12 个 PSNR 上升，13 个 SSIM 上升。平均 PSNR 提升 0.127 dB。单帧 PSNR 差值约从 −0.80 到 +0.59 dB，降幅最大的第 89 帧可见地面镜面反射的重影。MVS 预处理增加了约 428 s，训练另外多用 10.1 s。这个样本显示小幅平均图像质量收益，测试没有实测深度真值。

## 8. 加入照片几何约束

使用 `codex/lcc-photo-geometry` 的提交 `d0b21bfde73e2e40af35688a90d73764fc8b39dc` 构建 Vulkan 训练器。此分支的 `photo-geometry` 在 `3dgs` 预设上把以下三项的权重从 0 改为正值。两组的外部深度监督均关闭。

| 参数 | 开启值 | 作用 |
| --- | ---: | --- |
| `depth_median_huber_weight` | 0.01 | 把当前渲染的中位深度固定为目标，约束期望深度。中位深度须大于 0，剩余透射率 `T < 0.1`。残差为 `(1 − T) × (期望深度 − 中位深度)`，Huber 梯度截断点为 0.1，额外乘以置信权重 `1 − 10T`。 |
| `transmittance_binary_weight` | 0.2 | 透射率梯度为 `0.2 × (0.5 − T)`，推动剩余透射率靠近 0 或 1。 |
| `transmittance_smooth_weight` | 0.1 | 对图内四邻域累加 `0.1 × sign(T − T邻居)`，压低相邻像素的透射率差异。 |

复用第 7 节的 335,847 个种子和同一份 COLMAP 模型，两组都在 126 张图上训练 6,000 步，容量 750,000，SH3，在相同的 18 张留出帧上评分。每组都从点云重新初始化。种子 PLY 的 SHA-256 为 `b986e534057346d58f60ece0367cb5af8acfde1517f8350716f9c54efecd6ef0`。

在上述提交的源码目录运行以下构建命令。本机使用 RTX 4070 12 GB、MSVC 14.29.30133、Slang 2026.12.0.1、Vulkan Headers 1.4.357 和 LASzip 3.5.0。最后三项 CMake 参数对应本机 MSVC 的 Debug 探测及 UTF-8 编码问题。`$data` 和 `$trial` 沿用第 7 节。

```powershell
$env:PYTHONUTF8 = '1'
$env:SS_DEV_BUILD_TARGET = 'spirula photo_geometry_test'
& .\build_develop.bat -DSS_BACKEND=vulkan -DSS_BUILD_GUI=OFF -DSS_BUILD_SFM=OFF `
    -DSS_BUILD_SAM=OFF -DSS_BUILD_BACKEND_TESTS=ON -DCMAKE_TRY_COMPILE_CONFIGURATION=Release `
    '-DCMAKE_CXX_FLAGS=/DWIN32 /D_WINDOWS /GR /EHsc /utf-8' '-DCMAKE_C_FLAGS=/DWIN32 /D_WINDOWS /utf-8'
if ($LASTEXITCODE -ne 0) { throw 'Photo geometry build failed' }
& .\build_vulkan\photo_geometry_test.exe
if ($LASTEXITCODE -ne 0) { throw 'Photo geometry gradient test failed' }

$photoExe = (Resolve-Path './build_vulkan/spirula.exe').Path
$geometryRun = Join-Path $trial 'photo-geometry'
$common = @('--data', $data, '--data-format', 'colmap',
    '--seed-pointcloud', "$trial/sparse-plus-mvs.ply",
    '--num-iterations', '6000', '--max-steps', '6000', '--cap-max', '750000',
    '--sh-degree', '3', '--depth-supervision-weight', '0', '--disable-viewer', '1',
    '--eval-mode', 'interval', '--eval-interval', '8', '--eval-lpips', '0', '--save-eval-images', '1')
& $photoExe train 3dgs @common --output-dir-prefix "$geometryRun/off"
if ($LASTEXITCODE -ne 0) { throw 'Baseline training failed' }
& $photoExe train photo-geometry @common --output-dir-prefix "$geometryRun/on"
if ($LASTEXITCODE -ne 0) { throw 'Photo geometry training failed' }
```

### 留出视角与模型结果

`photo_geometry_test.exe` 输出 `Photo geometry: PASS`。两组导出各 750,000 个高斯。核对 `config.json`，训练参数的差异只有表中的三个权重。两组的 `scene_transform.json` 和 18 张评估参考 PNG 逐字节一致。以下均值来自各次运行生成的 `metrics.json`。

| 指标 | 关闭约束 | 开启约束 |
| --- | ---: | ---: |
| 留出 PSNR（dB） | 26.685 | 26.468 |
| 留出 SSIM | 0.89483 | 0.89432 |
| 留出 RGB L1 | 0.03433 | 0.03565 |
| 颜色校正后 PSNR（dB） | 28.184 | 28.136 |
| 颜色校正后 SSIM | 0.88806 | 0.88840 |
| 图像对齐后 PSNR（dB） | 27.749 | 27.444 |
| 训练耗时（s） | 91.88 | 80.74 |

开启后，18 个视角中有 3 个 PSNR 上升、7 个 SSIM 上升。第 33 帧下降最多，为 −0.872 dB。第 49 帧上升最多，为 +1.406 dB。两组的首次训练步耗时不同，表中耗时是单次观测。

表面一致性使用第 7 节的完整融合 PLY。先按第 7 节的采样顺序排除 242,657 个已入种子的 MVS 点，再从其余有限点的升序行号中用 `np.random.default_rng(97531).choice(..., 100000, replace=False)` 选参考点。对训练导出的 PLY，保留 `sigmoid(opacity) >= 0.1` 的高斯中心，按 `scene_transform.json` 的 `world_from_train` 变换到 COLMAP 源坐标。用欧氏距离查最近邻，正向从参考点查高斯中心，反向从保留的高斯中心查完整融合点云。距离使用 COLMAP 重建单位。

| 指标 | 关闭约束 | 开启约束 |
| --- | ---: | ---: |
| 不透明度至少 0.1 的高斯数 | 429,354 | 433,746 |
| MVS 点到高斯中心中位距离 | 0.003071 | 0.003070 |
| MVS 点到高斯中心 P90 距离 | 0.02583 | 0.02570 |
| 高斯中心到完整 MVS 中位距离 | 0.003156 | 0.003247 |
| 高斯中心到完整 MVS P90 距离 | 0.05695 | 0.06439 |

在这段视频上，几何约束使留出 PSNR 平均下降 0.217 dB。MVS 参考点到高斯的覆盖距离基本持平，高斯中心到 MVS 的 P90 距离上升约 13%。这组距离衡量与训练图像生成的 MVS 表面的一致性。本次评估的范围为一段视频和 18 个留出视角。
