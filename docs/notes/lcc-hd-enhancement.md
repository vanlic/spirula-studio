# LCC Studio 2.7 高清补拍逆向与复现

LCC 高清补拍把手机或相机照片变成带位姿的训练视角。它先恢复补拍照片的稀疏地图，再把补拍地图对齐到扫描坐标系，合并观测并做联合捆绑调整（BA）。同一套高斯使用扫描图像和补拍图像训练，补拍类别拥有各自的分辨率、抽样倍率和损失倍率。输入是原始扫描工程与补拍原图，输出是一次联合重建的模型。

目标版本为 **Windows LCC Studio Universal 2.7.0.019 / Build 0.17.0.5-vulkan**。第 1–4 节依据该版安装文件的配置与指令，并用历史扫描训练日志交叉核对缺项值。第 5–6 节是独立的 Spirula 复现和实测。原版高清补拍任务的端到端运行未验证，本机可复核的 LCC 历史日志只覆盖普通扫描训练。

## 1. 拍摄和原版重放

| 输入 | 可照做的设置 |
| --- | --- |
| 扫描 | 保留原始 XGRIDS 工程与随工程生成的采集数据。先在补拍目标附近走过一次，留下能穿过目标区的扫描相机视角。 |
| 外部相机 | 固定同一镜头、焦距和分辨率，拍 JPG/JPEG/PNG 透视原图。建议水平视场约 100°，分辨率大于 1024×768。固定焦距并保持正常曝光，保留原始 EXIF。 |
| 单区域 | 实际开拍用 30 张，连续行走，邻图重叠至少 80%。至少一张与扫描相机的位置及朝向接近，现场按 3–5 张桥接图安排。桥接图同时保留目标边缘及扫描图共有的上下文。 |
| 无控制点 | 用一个 20–500 张的补拍集合。多个区域之间保留可匹配的过渡照片，以共享同一连通地图。 |
| 有控制点 | P1 用采集端记录高清补拍点，按原工程中的点名绑定每个照片目录，每点至少 20 张，总计 20–1000 张。发布说明另列 K1/L2 Pro 支持高清补拍点和 20–1000 张，通用采集指南对 K/L 给的是 20–500 张。需要覆盖所有说明时用每点 30 张、总计 ≤500 张。 |

在专业版「单模型重建」导入原始扫描工程，添加高清照片。有补拍点时按界面点名逐组选择目录。质量选 **NORMAL**，显存按官方建议大于 8 GB。启用 Creator Data 后保留导出的图像、掩膜、COLMAP 稀疏模型和优化扫描点云。对照任务用相同扫描工程和质量档创建，高清照片只加入实验组。采集规格和产品用量见官方资料。[采集指南](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/04-capture-guide/11-%E9%AB%98%E6%B8%85%E8%A1%A5%E6%8B%8D.html) · [单模型重建](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/01-lcc-studio/v2.7.0/07-%E5%8D%95%E6%A8%A1%E5%9E%8B%E9%87%8D%E5%BB%BA.html) · [版本说明](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/01-lcc-studio/v2.7.0/02-%E7%89%88%E6%9C%AC%E4%B8%8E%E6%9B%B4%E6%96%B0.html) · [FAQ](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/01-lcc-studio/v2.7.0/17-%E5%B8%B8%E8%A7%81%E9%97%AE%E9%A2%98.html)

## 2. 补拍照片如何进入 SfM

1. 地面支路解算米制扫描轨迹、设备相机位姿、图像特征和稀疏地图。补拍支路独立处理外部透视照片。`processHDSfm` 把每个补拍输入挂到 `images/hd_<编号>/`，准备 `database.db`、`retrieval_database` 和 `sfm_result/extra`，并用相同图像前缀挂入后续融合图像目录。出厂 `device_hde.yaml.enc` 设 `map_type=hdr`、`camera_model=OPENCV`、`single_camera=true`、`single_camera_per_folder=true`、`use_rig_group=false`、`force_rtk=false`。地图类型 `hdr` 与报告类别 `HDE` 都用于高清补拍。
2. `test_feature_extractor` 建图像／相机／SIFT 特征库。`test_global_descriptor_extractor` 提取 MegaLoc 全局描述子。`test_squential_matcher`（安装文件保留该拼写）做同序列近邻匹配及回环。每图序列跨度为 **5**，档位表里的回环窗口、周期及特征预算见下。高清设备配置另外给出 MegaLoc `retrival_topK=1000`、`similarity_threshold=0.30`、`keep_topK=75`。地图融合阶段有独立检索配置。
3. 可选的 `test_match_enhancer` 以 `base_candidate_pairs.txt` 为输入候选，增强库为 `database_enhancement.db`。用 SuperPoint 特征和 LightGlue 匹配补弱 SIFT 对。入口 `0xD761ED–0xD7623F` 有运行选项与设备分支。配置开放该分支时使用最长边 1024、每图 2048 特征、每块 1225 对，SIFT 少于 30 几何内点进入弱对，SuperPoint 分支至少 30 内点。序列跨度 5、线性窗口、rig 分组和跳过强 SIFT 对开启。额外检索候选关闭，预设为 MegaLoc topK 50、每图 50 对、相似度 0.38，`max_enhance_pairs=0`。提特征、重建增强库、执行匹配均开启。
4. `test_sfm` 以增量 SfM 消费匹配库和可用的增强库。先选种子对并三角化，按与已注册视图的共视或 2D–3D 支持选择待注册图，PnP 后做局部 BA、补新点和周期性全局 BA。补拍读取 `sfm_config.yaml.enc` 的 `HD_2`。各可用稀疏子模型交给融合，`report.yaml` 用于核查覆盖。执行层通过阶段状态决定是否复用中间结果。
5. 无控制点的配准依赖全局检索及跨地图的共同景物。有控制点时，任务额外构造控制点标签到图像目录前缀的映射。融合以同名标签找到扫描轨迹附近的帧和对应补拍组，优先建立局部跨图回环。控制点给的是搜索区域和姿态上下文，补拍帧的投影射线仍来自各自的已标定位姿。最终位置由同一景物的对应关系和 BA 决定。

### HD_2 与原生缺项值

| 阶段 | 实际参数 |
| --- | --- |
| 初始化 | `init_min_tri_angle=16°`，`init_max_error=4 px`，`init_min_num_inliers=100` |
| 下一张图 | `find_next_images_nearest=-1`，`find_next_images_low_weight=0.5` |
| 注册 | `reg_min_ratio=0.25`。`if_use_gnss=false`、`noorm_coord=false`。`min_image_number_for_gnss=50`、RTK 距离限 2 m 和首轮检查属于未启用的 GNSS 路径。 |
| 局部及全局 BA | `local_max_refinements=2`，`ba_local_max_num_iterations=25`，`ba_global_images_ratio=1.4` |
| 增量三角化 | `tri_min_angle=2°`、`filter_min_angle=2°`，`tri_max_num_trials=10000` |
| 关闭的算法开关 | `skip_features=false`、`if_use_group_ba=false`、`if_use_distribute_3dpoints=false`。YAML 中的组 BA 和点均匀化子参数在这两个开关关闭时保持休眠。 |
| 质量配置缺项时的 LCCOptions 值 | `min_num_images_hdr=10`、`match_min_num_inliers_hdr=100`、`match_min_num_inliers_hdr_to_map=30`、`min_num_image_regist_group=10`、`min_inlier_ratio_regist_group=0.60`。这些是原生选项值，界面的照片数量规则见第 1 节。 |

### 地面项目的质量档

补拍依附普通扫描项目，质量文件为 `quality_N.yaml.enc`。四档同时启用回环，`loop_detection_max_num_features_hdr=5120`、`max_num_features=3000`、`max_num_iterations=100`、`max_cluster_size=-1`、`max_each_cluster_iteration=5`、`max_whole_cluster_iteration=2`。

| 键 | 0 PREVIEW | 1 LOW | 2 NORMAL | 3 HIGH |
| --- | ---: | ---: | ---: | ---: |
| `out_fps` / `frame_step` | 1 / 24 | 1 / 24 | 2 / 12 | 3 / 8 |
| `max_num_features_hdr` | 6000 | 12000 | 12000 | 12000 |
| `overlap_hdr` | 5 | 5 | 5 | 5 |
| `loop_detection_num_images_hdr` | 50 | 100 | 100 | 100 |
| `loop_detection_period_hdr` | 2 | 1 | 1 | 1 |
| `gaussian.iteration` / `lod-iteration` | −16 / −2 | −24 / −3 | −24 / −3 | −24 / −3 |
| `gaussian.hd-iteration` / `device-hd-iteration` | 1 / 1 | 1 / 1 | 2 / 2 | 3 / 3 |
| `gaussian.max-image-size` | 1920 | 4608 | 4608 | 4608 |
| `gaussian.division-gpixels` | 24 | 24 | 24 | 24 |
| `gaussian.ply-point-initialize-opacity` | 0.1 | 0.1 | 0.1 | 0.1 |

## 3. 扫描和补拍地图的配准

`test_sfm_fusion.exe` 接收两路稀疏模型、SIFT 数据库、全局描述子库、扫描点云列表和控制点文件。启用增强时还收 SuperPoint 库及匹配模型。主要参数名为 `--sfm_sparse_paths`、`--sfm_database_files`、`--retrieval_db_paths`、`--lidar_point_cloud_files`、`--control_point_files`、`--cp_prefix_names_file`、`--images_path`、`--sfm_fusion_config_file`、`--use_rig_camera`、`--use_lidar_constraint` 及 `--output_path`。稀疏模型、匹配库、描述子库和图像前缀按地图对应。

以米制地面图为基准，对补拍子图求 `X_ground = s R X_hd + t`。控制点回环或全局图像检索提供初值图对。本地描述子和几何验证把图对转换为 3D 对应，估计地图间相似变换。其后按重叠点、共视和图像匹配扩展跨地图观测，然后联合 BA。在 Sim(3) 下，补拍相机中心用同一个 `s,R,t` 变换，camera-to-world 旋转左乘 `R`。地面米制尺度随基准传入，高分图在自身 EXIF 无 GPS 时仍可参与。

| 阶段 | `sfm_fusion_config.yaml.enc` 出厂值 |
| --- | --- |
| 地图间检索 | MegaLoc，`retrival_topK=50`，同类／异类相似度阈值 0.20 / 0.20，候选过滤阈值 0.30 / 0.15 |
| 控制点和粗配准 | 控制点半径 10 m，空间回环距离 2 m。默认 3D 外点距 3.0 m，L2 Pro 0.2 m，K1 0.4 m。3D 内点占比 ≥0.20，图对数门限 3。 |
| 点及共视候选 | 体素 0.10 m，近邻半径 0.40 m，普通点距上限 30 m。可见点数 60、可见比例 0.10、共视点数 60。 |
| 图对验证 | 排名前 80，启用检索过滤，关闭额外空间邻近补候选。常规图对距离 30 m，同类／异类局部匹配内点门限 60 / 30。 |
| 地面绝对位姿先验 R/t | 默认 20 / 300，L2 Pro 100 / 600，AA 10 / 10 |
| 外部 Image 位姿与相对先验 R/t | Image 2 / 2，相对 40 / 40 |
| 三角化和特征 | 优化所有图像，加载时重三角化，全局 `anchored`，最后一次 BA 跳过补全／合并／重三角化。`kFeatDistriNbHD=512`，默认类别 128。 |
| BA 外层 | 第 1 组 1 轮，损失尺度 18 px，固定焦距、主点和畸变；第 2 组 2 轮，损失尺度 4 px，按设备分支开放内参。两组补全／合并的重投影门限均为 18 px。地图类型只含 0、1、2、3 时用 12 px，HD 地图类型 200 走 18 px。 |
| BA 求解与补轨迹 | 求解上限 100、线性求解上限 100，`function_tolerance=1e-4`、`gradient_tolerance=1.0`、`parameter_tolerance=0.0`。create/continue 三角化角误差 2°，补全传递层数 5，重三角化角误差 5°、最小比例 0.2。 |

共同求解旋转、平移、三维点和适用的内参时，每条二维观测的核心残差为 `π(K,D,R_w2c·X+t_w2c)−u`。融合阶段用鲁棒损失和地面位姿先验约束全局漂移。若该分支启用 LiDAR，扫描面给附加几何约束。共用工具中含 Drone 类型 100 时有关闭 LiDAR BA 的分支，高清任务携带扫描点云和对应参数。上述绝对位姿权重与 12 / 18 px 配置和空地工具共享，高清图像内参、候选窗口和训练权重由高清链路独立设置。

在融合稀疏目录检查 `report.yaml` 和实际注册帧名。应用在训练前读取补拍 SfM 报告和 `fusion/fusion_sfm_result/report.yaml` 中的 HDE 项。一个补拍子图能单独重建但没对齐时，先检查扫描照片是否有共同背景及桥接视角，再检查控制点标签和补拍目录绑定。输出稀疏模型中同时存在两路相机和跨前缀轨迹，才进入联合训练。

## 4. 补拍如何改变高斯训练

融合后的统一相机和观测进入去畸变、分区及训练。`DivideScene` 以每块 24 GPixels 档位分配图像，`ReconstructScene` 从分块后的同一数据集读取扫描和视觉数据。原生按路径前缀 `--hd-prefix` 识别外部补拍，另有 `--device-hd-suffix` 识别设备高清图。补拍相机能看到更细的纹理，其图像残差沿同一组高斯的渲染路径反传。扫描相机覆盖其余区域。流水线具备独立的 MVS 分支，调用 `DensifyPointCloud.exe` 生成 `scene_dense_<编号>.ply`。四个地面质量文件均未写 `densify` 或 `fusion` 段。这里的独立复现使用扫描种子与融合视觉点。

| 训练设置 | 普通扫描项／外部 HD／Device HD |
| --- | --- |
| 图像缩放 | 普通整体因子 1；外部与设备高清类别因子均为 **0.666667**，另受质量档最长边限制，最短边下限选项 160。 |
| 图像损失类别倍率 | 普通 1；外部 `hd-loss=5`；设备 `device-hd-loss=2`。 |
| 图像迭代类别倍率 | 外部与设备均为 **1 / 1 / 2 / 3**，对应质量档 0–3。命令行参数为 `--hd-iteration`、`--device-hd-iteration`。 |
| 迭代增量 | 训练器另打印 HD / DeviceHD 的 `image_iteration_increment=5 / 5`。它和质量倍率是两个配置字段。 |
| 图像损失与扫描项 | 同版历史扫描训练日志打印 `HUBER=0.8`、`SSIM=0.2`，`lidar_relative_weight=1`、`lidar_loss LOG=0.25`、位置相对权重 1。训练器报告开启外观、编码、外参、畸变及粗到细优化。 |

表中的损失和缩放为同版普通扫描任务的有效默认打印值，四份地面档位文件均未覆盖它们。缩放可经 `--hd-image-scale-factor`、`--device-hd-image-scale-factor` 覆盖。主训练循环直接使用的目标步数为 `iteration > 0 ? iteration : 19999 − iteration × NumImages()`，`NumImages()` 是进入该块的加载图像数。例如 NORMAL 的单块有 300 张图，目标为 27,199 步。分别保留训练器的类型倍率与总步数，避免把高清图倍率再次乘到全场的图像总数上。

独立实现可让普通图的抽样权重为 1、高清图的抽样权重为 NORMAL 的 2，按权重归一化后有放回抽样。对选中视图计算 `w_loss × (0.8 × Huber + 0.2 × (1 − SSIM))`。具体用归一化 RGB、Huber 转折点 0.1、每图有效 RGB 分量取平均和 11×11 高斯窗 SSIM（σ=1.5，`K1=0.01`，`K2=0.03`）。普通、外部 HD、设备 HD 的 `w_loss` 为 1、5、2。240 张普通图和 60 张外部 HD 图时，HD 约占 1/3 的步骤。采样和残差细节是定值的独立实现方案。原版的类别字段和有效值已核对，抽样队列、增量调度和 SSIM 内部归约的逐步等同缺少原版 HD 运行记录。第 5–6 节的 Spirula 试验使用程序自带的采样和损失。

## 5. 用 Spirula 重建真实数据

用 Creator Data 的 **同一套**图像、稀疏模型和掩膜。优先选择 `perspective`，它已去畸变，便于与普通相机共同匹配。扫描使用同一任务的 `map_remov.las`。若扫描与轨迹包含绝对坐标，先用至少三个共同实体核实 LAS offset 和稀疏模型处于同一米制坐标系。

1. 地面图按 `images/ground/cam_<id>/` 摆放，外部图按顺序放 `images/hd/`。不同补拍相机用不同目录和内参条目。从 Creator Data 复制匹配相对路径的掩膜，Spirula 约定 `0=忽略、255=保留`。
2. 创建一个空输出目录，执行 `colmap model_converter --input_path <地面 sparse 或 sparse/0> --output_path <空输出目录> --output_type TXT`。将 `images.txt` 中每张地面图的位姿行转为 `lidar/anchors.json`，按该行的 `CAMERA_ID` 在 `cameras.txt` 取内参。每图记录工作目录 `images/` 下的相对路径、绝对扫描文件路径、`c2w` 和相机参数。`c2w=[R_w2cᵀ | −R_w2cᵀ t_w2c]`，四元数按 COLMAP 的 `qw qx qy qz`。锚用至少三个相距足够的站位，现场优先全量。补拍图没有扫描位姿，留给 SfM 注册。
3. 生成 `cameras-manifest.json`。把每个镜头放进根对象的 `cameras` 数组，条目格式为 `{"prefix":"ground/cam_1","model":"pinhole","params":[fx,fy,cx,cy]}`。地面透视图采用其 `cameras.txt` 的内参。HD 取相机实测内参，常规透视畸变用 `opencv` 加 `[fx,fy,cx,cy,k1,k2,p1,p2]`。使用原像素尺度。[LiDAR 数据布局](lidar-alignment.md)

锚点格式示例。`camera.model=1` 是 COLMAP 的 PINHOLE，示例取 1920×1080 的透视出图。下一张图按同样结构加入 `anchors` 数组，填它自己的位姿。

```json
{
  "frame": "scan",
  "anchors": [{
    "name": "ground/cam_1/0001.jpg",
    "scan": "D:/hd-reproduction/scan.las",
    "c2w": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 1.5]],
    "camera": {"model": 1, "width": 1920, "height": 1080, "params": [1100, 1100, 960, 540]}
  }]
}
```

在仓库根目录运行。Vulkan 构建使用 `build_develop.bat -DSS_BACKEND=vulkan`。下列命令用镜头已标定、约百图的现场预设，小图集可将预筛选改为 `--pairs exhaustive`。

```powershell
$spirula = (Resolve-Path ./build_vulkan/spirula.exe).Path
$work = 'D:/hd-reproduction'
$scan = "$work/scan.las"
$maskArgs = @()
if (Test-Path "$work/masks") { $maskArgs = @('--masks', "$work/masks") }
& $spirula sfm auto "$work/images" -o $work --quality high --data-type individual `
  --manifest "$work/cameras-manifest.json" @maskArgs --pairs prefilter `
  --prefilter-neighbors 64 --prefilter-sequential --overlap 12 --metric-gps none `
  --max-image-size 3200 --max-features 12000 --ratio 0.8 --min-inliers 15 --max-error 3
if ($LASTEXITCODE) { throw 'SfM failed' }
& $spirula lidar $work --cloud $scan --mode auto --points 500000 --track-cap 12
if ($LASTEXITCODE) { throw 'LiDAR alignment failed' }
& $spirula train 3dgs --data $work --num-iterations 30000 --max-steps 30000 `
  --max-resolution 4608 --cap-max 7000000 --sh-degree 0 --depth-supervision-weight 0 `
  --disable-viewer 1 --output-dir-prefix "$work/train-output"
if ($LASTEXITCODE) { throw 'Training failed' }
```

这一流程联合匹配两类图像，然后用地面锚点拟合 Sim(3)，再点到面 ICP，供同一个高斯训练器使用。小场景验收设为补拍注册率 ≥90%、中值重投影误差 ≤1.5 px、扫描表面拟合中值 ≤5 cm，且至少三个分散位置有跨组对应。若注册率高而扫描对齐失败，检查焦距、镜头组、EXIF 旋转、`c2w` 方向和公用坐标。若生成训练数据集时图像数下降，读取 LiDAR 日志的离面图像数及 `sparse/0/lidar_alignment.json`，修复几何再训练。尖锐边缘做同位姿视觉对照，统计采用相同留出视角。训练使用 SH0 是本复现的设置，生产渲染可用同一命令将 `--sh-degree` 设为 3。

需要已知位姿起步时，现有 `spirula sfm survey` 可用地面 COLMAP 外参和内参直接三角化，再为新照片做 PnP 和扫描面 BA。该入口从含 `survey` 的当前源码构建，已验证的测试使用上面的 `auto` 路径。大场景可用 `spirula partition split <dataset> --method lcc --gpixels 24 --voxel-size 0.4 --overlap 4 -o partition.json`，后两个数是 Spirula 分区的显式复现值。[已知位姿流程](lidar-alignment.md) · [分区训练](scene-partition.md)

## 6. 可复制的合成验证和 A/B 对照

测试使用 RTX 4070 和仓库的 Vulkan 构建。生成一个带纹理的五平面场景和 74,572 个米制扫描点。8 张模拟扫描照片为 640×480，24 张更近的补拍照片为 1280×960。只把 8 个地面位姿交给 LiDAR 对齐，补拍位姿从图像求解。五平面的深度变化和相机焦距的 2 倍比例都是已知真值。

将以下代码保存为 `fixture.py`。它是独立的测试数据生成器，使用 Python 的 NumPy 和 OpenCV。

```python
import json
from pathlib import Path
import sys

import cv2
import numpy as np

root = Path(sys.argv[1]).resolve()
rng = np.random.default_rng(110)
planes = [(-3.4, -2.9, 3.4, 2.9, 0), (-1.1, -.85, .25, .9, -.65),
          (.75, .15, 2.35, 1.9, -.38), (-2, -1.65, -1, -.45, -.48),
          (.4, -1.65, 1.1, -.5, -.8)]
textures = []
for x0, y0, x1, y1, _ in planes:
    w, h = (max(300, round(d * 500)) for d in (x1-x0, y1-y0))
    tex = rng.integers(145, 220, size=(h, w, 3), dtype=np.uint8)
    for _ in range(w*h//1300):
        x, y = (int(v) for v in rng.integers([0, 0], [w, h]))
        c = tuple(int(v) for v in rng.integers(15, 230, 3))
        cv2.circle(tex, (x, y), int(rng.integers(5, 20)), c, -1, cv2.LINE_AA)
    textures.append(tex)

scan = root / 'scan.ply'
anchors, truth = [], {}
ground = [(-1.8,-.55), (-1.2,-.55), (-.55,-.25), (.25,-.25),
          (.85,.2), (1.5,.65), (1.5,.9), (.6,.9)]
for group, w, h, f, centers in [
    ('ground/cam0', 640, 480, 590., [(x,y,-3.1) for x,y in ground]),
    ('hd', 1280, 960, 1180., [(x,y,-2.45) for y in np.linspace(-.55,.55,4)
                           for x in np.linspace(-.95,.55,6)])]:
    k = np.array([[f,0,w/2], [0,f,h/2], [0,0,1]])
    for i, center in enumerate(centers):
        name = f'{group}/{i:03}.jpg'
        truth[name] = list(center)
        image = np.full((h,w,3), 160, np.uint8)
        for (x0,y0,x1,y1,z), tex in sorted(zip(planes,textures), key=lambda v: -v[0][-1]):
            xyz = np.array([[x0,y0,z],[x1,y0,z],[x1,y1,z],[x0,y1,z]]) - center
            p = xyz @ k.T
            th, tw = tex.shape[:2]
            corners = np.float32([[0,0],[tw-1,0],[tw-1,th-1],[0,th-1]])
            warp = cv2.getPerspectiveTransform(corners, (p[:,:2]/p[:,2:]).astype(np.float32))
            cv2.warpPerspective(tex, warp, (w,h), dst=image, borderMode=cv2.BORDER_TRANSPARENT)
        path = root / 'images' / name
        path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(path), image, [cv2.IMWRITE_JPEG_QUALITY, 96])
        if group.startswith('ground'):
            x,y,z = center
            anchors.append(dict(name=name, scan=str(scan),
                                c2w=[[1,0,0,x],[0,1,0,y],[0,0,1,z]],
                                camera=dict(model=1,width=w,height=h,params=[f,f,w/2,h/2])))

points = [(x,y,z) for x0,y0,x1,y1,z in planes for x in np.arange(x0,x1,.025)
          for y in np.arange(y0,y1,.025)]
with scan.open('w') as out:
    out.write(f'ply\nformat ascii 1.0\nelement vertex {len(points)}\nproperty float x\n'
              'property float y\nproperty float z\nproperty uchar red\nproperty uchar green\n'
              'property uchar blue\nend_header\n')
    for p in points:
        print(*p, 160, 160, 160, file=out)
(root/'lidar').mkdir(exist_ok=True)
(root/'lidar/anchors.json').write_text(json.dumps(dict(frame='scan', anchors=anchors)))
(root/'truth.json').write_text(json.dumps(truth))
```

将下段保存为 `split.py`。它用同一份融合稀疏模型生成两套训练数据。固定 `004, 009, 014, 019` 四张 HD 为留出组，被移除的图像同时从点的观测列表删除。两组共用对齐后的相机内参、所有三维种子坐标和颜色，留出图参与公共位姿恢复。这隔离了高清 RGB 监督的作用，评估比较使用训练时没见过的四张 RGB。

```python
from pathlib import Path
import shutil
import struct
import sys

root = Path(sys.argv[1]).resolve()
src = root/'sparse/0'
data = (src/'images.bin').read_bytes()
count, = struct.unpack_from('<Q', data)
rows = []
offset = 8
for _ in range(count):
    name_start = offset+64
    name_end = data.index(0, name_start)
    name = data[name_start:name_end].decode()
    n, = struct.unpack_from('<Q', data, name_end+1)
    end = name_end+9+24*n
    rows.append((name,data[offset:name_start],data[name_end+1:end]))
    offset = end
assert offset == len(data)
points = (src/'points3D.bin').read_bytes()
point_count, = struct.unpack_from('<Q', points)

for mode in ['ground-only','with-hd']:
    work = root.parent/mode
    sparse = work/'sparse/0'
    sparse.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(src/'cameras.bin',sparse/'cameras.bin')
    written = []
    image_ids = set()
    for name,head,tail in rows:
        hd = name.startswith('hd/')
        test = hd and int(Path(name).stem) in (4, 9, 14, 19)
        if hd and not test and mode == 'ground-only':
            continue
        path = Path(name)
        renamed = (path.parent/(('eval_' if test else 'train_')+path.name)).as_posix()
        dest = work/'images'/renamed
        dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(root/'images'/name,dest)
        written.append(head+renamed.encode()+b'\0'+tail)
        image_ids.add(struct.unpack_from('<i',head)[0])
    (sparse/'images.bin').write_bytes(struct.pack('<Q',len(written))+b''.join(written))
    offset = 8
    with (sparse/'points3D.bin').open('wb') as out:
        out.write(points[:8])
        for _ in range(point_count):
            track_size, = struct.unpack_from('<Q',points,offset+43)
            start = offset+51
            end = start+8*track_size
            track = [item for item in struct.iter_unpack('<ii',points[start:end])
                     if item[0] in image_ids]
            out.write(points[offset:offset+43]+struct.pack('<Q',len(track)))
            for item in track:
                out.write(struct.pack('<ii',*item))
            offset = end
    assert offset == len(points)
```

以下命令从仓库根目录执行，新建一套测试数据。将两个辅助脚本放在当前执行目录，或在命令中传它们的完整路径。测试环境为 Python 3.12.12，所用依赖可用 `python -m pip install numpy==2.5.0 opencv-python==4.13.0.92` 安装。两组固定相同的训练迭代、三维种子、SH、点数上限和训练器默认采样。

```powershell
$spirula = (Resolve-Path ./build_vulkan/spirula.exe).Path
$root = Join-Path (Get-Location) 'outputs/hd-doc-test'
$work = Join-Path $root 'fixture'
python ./fixture.py $work
if ($LASTEXITCODE) { throw 'Fixture creation failed' }
'{"cameras":[{"prefix":"ground/cam0","model":"pinhole","params":[590,590,320,240]},{"prefix":"hd","model":"pinhole","params":[1180,1180,640,480]}]}' |
  Set-Content -Encoding ascii "$work/cameras-manifest.json"
& $spirula sfm auto "$work/images" -o $work --quality high --data-type individual `
  --manifest "$work/cameras-manifest.json" --pairs exhaustive --metric-gps none `
  --max-image-size 1280 --max-features 6000 --ratio 0.8 --min-inliers 15 --max-error 3
if ($LASTEXITCODE) { throw 'SfM failed' }
& $spirula lidar $work --cloud "$work/scan.ply" --mode auto --points 100000 --track-cap 12
if ($LASTEXITCODE) { throw 'LiDAR alignment failed' }
python ./split.py $work
if ($LASTEXITCODE) { throw 'Split creation failed' }
foreach ($mode in @('ground-only', 'with-hd')) {
  $data = Join-Path $root $mode
  & $spirula train 3dgs --data $data --num-iterations 3000 --max-steps 3000 `
    --cap-max 100000 --sh-degree 0 --depth-supervision-weight 0 --disable-viewer 1 `
    --eval-mode filename --eval-lpips 0 --save-eval-images 1 --output-dir-prefix "$data/train-output"
  if ($LASTEXITCODE) { throw "Training failed for $mode" }
}
```

原始全图试跑有 32/32 张注册，单个稀疏模型共 26,707 点，重投影误差中值 0.070 px。扫描对齐保留 8/8 张锚图，表面拟合中值 0.188 mm，生成 32 张深度图。训练种子含 74,572 个扫描点和 14,821 个视觉点，32 张联合训练 3000 步生成一份 100,000 高斯的 `splat.ply`。

| 4 张共用 HD 留出图 | 扫描图训练，8 张 | 扫描及补拍图训练，28 张 |
| --- | ---: | ---: |
| PSNR | 15.72 dB | 25.57 dB |
| SSIM | 0.4790 | 0.6875 |
| 色彩对齐后 PSNR | 20.23 dB | 28.07 dB |
| 色彩对齐后 SSIM | 0.5121 | 0.6876 |

训练数据、`metrics.json` 和评估图均由上述命令生成。实拍的收益受原有扫描清晰度、补拍覆盖、相机和纹理影响，本表衡量给定合成场景的收益。首次对同一夹具自由估计内参的对照也曾注册 32 张，中值重投影仍为 0.070 px，但地面焦距从真值 590 px 漂到约 769 px。扫描对齐阶段把全部图像剔除。两组内参显式填入后才得到上述几何和训练结果。

## 7. 核对安装版本和证据

表中的地址均为相对所列 PE 镜像基址的 RVA。

| 安装产物 | 证据位置 |
| --- | --- |
| `LccStudio.exe` | `ExecuteSfmTaskByIndex` 在 `0xD7DDD5` 调用 `processHDSfm=0xD757A0`，特征／全局描述子／序列匹配／增强／增量调用分别在 `0xD75CA7 / 0xD75F20 / 0xD7618A / 0xD764A3 / 0xD766D4`。控制点前缀生成 `0xD808E0`。融合参数组装 `0xD8C820`，补拍报告读取 `0xB2C400`，HDE 融合报告读取 `0xDA062D`，MVS 调度 `0xD7A280`，训练前缀组装 `0xD804E0 / 0xD81740`。 |
| `test_sfm.exe` | LCCOptions 缺项常量 `0xB3245–0xB33AB`，四个配准键绑定 `0xB463B–0xB4786`。`HD_2` 读取 `0xBCA4E / 0xBCA7D`，增量分支 `0x40A54`，报告创建 `0x40CCD`。PE 资源身份核验 REA `ev_0fb251aadf05f396b740a2b6479d12763e527980c0ba136e9dd746e11d305ad5`。 |
| `test_sfm_fusion.exe` | 配置读取 `0x82900`，地图对齐 `0x1155B0`，未对齐 HD 报告及类型判断 `0x117171–0x1171C3`，地面与 HD 控制回环 `0x327FD0`，BA 构造 `0xE8810`，首轮阈值选择 `0xE5CD0`，普通类型表 `0x613110`。 |
| `ReconstructScene.exe` | 输入类别及尺寸配置 `0x360D0 / 0x38810`，类别权重 `0x37640 / 0x3A460`，自动步数 `0x27ADF–0x27AF2`。同版历史扫描日志的 `image_type_scale_factor`、`image_loss_multiplier`、`image_iteration_multiplier`、`image_iteration_increment` 核对第 4 节。 |

| 文件 | SHA-256 |
| --- | --- |
| `LccStudio.exe` | `882489fd64eb8606a73067dcd37a625ab2aa0b41cdd3ea09553f5a0eed3b70d5` |
| `test_sfm.exe` | `b87882da6d3fbc06d34cc9dc0cd0b3ed36fd1e0a14d504b1195636ef6f9923a1` |
| `test_sfm_fusion.exe` | `64ebee2f970dbb35d82caf96511d1c6b31dad6fad739b1398b7bf1b6d0ee314e` |
| `ReconstructScene.exe` | `642daf7f23578e149e2609d91f694e91b78333fa9973252fd01d2182ba721a31` |
| `device_hde.yaml.enc` | `c440149e12beebd05e16f7f22499092a2379a999612010a877e65391b98c5f55` |
| `sfm_config.yaml.enc` | `1d6da1e4319c21d65da2c32cd8c334e5ace577005e76a583b9e2cd8b971f4691` |
| `match_enhancer_config.yaml.enc` | `07984159b285f186144c4816b922308c5efef8f180ee7031d0080f565b73c795` |
| `sfm_fusion_config.yaml.enc` | `95399626ba0061f3417a82144d09e053bda575cb6b9aec4ae27bf06329732529` |
| `quality_0.yaml.enc` | `5b8d686abc7636de744f8aedfdfc6783ceaf7302b374594e08c5939826d38932` |
| `quality_1.yaml.enc` | `4a0c273046aac5a0166d4e4d02ec5a6e6ac465d8afd45a14e69c3bbf307cc332` |
| `quality_2.yaml.enc` | `3d46dd584c816ffb6cf2e9f1d11dabb166c1daa1b7db2710b0fe77abcb32a86f` |
| `quality_3.yaml.enc` | `4a967de9b0142a40d3f0934cfc627ff8e0ddc71ef770a702c5f884d8dcb82ccd` |
