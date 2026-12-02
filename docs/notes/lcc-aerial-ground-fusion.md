# LCC Studio 2.7 空地融合逆向与复现

LCC Studio 先为地面扫描和无人机照片各自产生相机及稀疏地图，再在训练前统一坐标、建立跨地图观测，并做联合捆绑调整（BA）。地面 LiDAR、两路照片及融合后的相机进入同一重建工程。无 RTK 时，起降照片把地面低视角与高空航线连起来，控制点和跨图三维对应约束尺度、旋转和平移。

对应 Windows Universal `2.7.0.019`，Build 插件 `0.17.0.5-vulkan`。已从同一安装包恢复融合、SfM 与无人机质量档配置，并用程序调用和配置读取逻辑核对。本文注明出厂配置、二进制缺项回退值与独立复现的实测值。本机缺少同场景的原始 `.xbin` 和无人机照片，LCC 流程以发布版静态证据为依据。Spirula 的合成场景从原图跑到了单份高斯 PLY。

## 1. 从原始数据到统一 3DGS

| 阶段 | 处理和输出 | 本版证据 |
| --- | --- | --- |
| 地面 | 解包原始采集，处理 LiDAR/IMU 轨迹和点云。从扫描器轨迹和标定得到地面相机初值。动态移除后提取局部及全局描述子，做顺序匹配、可选的匹配增强、初始位姿、视觉 PGO 和全局优化。输出带米制位姿的地面稀疏图及点云。 | 主程序 `processLixelSfm`，RVA `0xD71D60`，特征、检索、匹配和优化构造器调用在 `0xD73A80–0xD74B59`。 |
| 空中 | 读取原始照片及可用位置元数据，提取局部特征，按有效 GNSS 分支转换坐标，提取 MegaLoc 全局描述子，做顺序匹配及可选增强，执行无人机全局 SfM。记录起降目录与控制点的绑定。 | `processDroneSfm`，RVA `0xD76CA0`，`0xD7718A` 特征、`0xD77480` 坐标转换、`0xD77C6C` 描述子、`0xD77E60` 顺序匹配、`0xD783E0` 全局 SfM、`0xD78582` 控制点前缀。 |
| 稀疏图融合 | 读各自的地图及数据库，初始对齐，找跨图对应，精化地图变换，合并观测图，联合 BA 并保存。 | 主程序 `processSfmFusion` → `BuildTestSfmFusionNewArgs`，RVA `0xD7A156` → `0xD8C820`。`test_sfm_fusion.exe` 文件偏移 `0x612860–0x612BC9` 记录阶段名。 |
| 图像与训练 | 训练使用融合坐标中的照片与点云。鱼眼可展开为透视图，稀疏观测与掩膜随之变换。分区后每个空间块可同时包含空中和地面图像。训练器可以用路径前缀给无人机照片单独设缩放、损失和抽样倍率。 | 主程序 `BuildDivideSceneArgs` / `BuildReconstructSceneArgs`，RVA `0xD8EF60` / `0xD8F320`。对应 `DivideScene.exe` 和 `ReconstructScene.exe`。 |

无人机 SfM 的输入和融合阶段的输入是两份不同的接口。主程序向 `test_sfm_fusion` 传地图、SIFT 数据库、检索库、地面点云及控制点数据，另外传共享图像目录、控制点到图像前缀的 YAML、融合配置、是否应用 rig 和 LiDAR 约束、输出路径、分块上限以及设备标定注册表。配置启用匹配增强时，还传 SuperPoint 数据库与 LightGlue 模型。 `sfm_config.yaml.enc` 给单图 SfM，`sfm_fusion_config.yaml.enc` 给融合。`globalopt/map_fusion_config.yaml.enc` 属于地面全局优化工具的配置族。

### 有 RTK 和无 RTK 的区别

| 组合 | LCC 2.7 的输入和流程 |
| --- | --- |
| L 系列地面 RTK + 无人机 RTK | 两边使用相同水平坐标系和高度基准，保留原始元数据，启用无人机 RTK。融合工具在两份地图都已使用 RTK 时跳过它们的初始图像检索回环。后续跨图匹配和联合优化继续运行。 |
| P1 地面连接点 + 无人机 RTK | P1 控制点固定地面采集与起降组的关系。用每个连接点对应的起降照片建立视觉约束，有效的空中 RTK 仍可锚定绝对位置。 |
| P1 地面连接点 + 无人机无 RTK | 关闭无人机 RTK。把 P1 上标成空地融合类型的点与起降目录逐个绑定，通过视觉和地面米制地图求相对变换。绝对坐标需要另有外部控制。 |

主程序的 RTK 预检使用 EXIF GPS 与 DJI XMP，另有 CRS 的图像、侧车及 RTCM 检测。DJI `RtkFlag` 的 `50` 被识别为 Fix，`34` 为 Float，`16` 为 Single，`0` 为无解。预检把定位转为本地 ENU 后检测去重位置及二维最小面积有向包围盒。二进制 `aggregateDroneRTKResult` 检查总图数至少 100（`0xB0C9E6`）、有效定位数至少占 80%（`0xB0CA21–0xB0CA48`）、唯一位置至少 3 个（`0xB0C824`）和非退化包围盒长边至少 10 m（`0xB0CAA1–0xB0CAAD`）。`14.142135623730951` m 是另一个提前通过检查的直径下界，和正式的 10 m 长边判据分属不同分支。任务保存有效 GNSS 决策，并据此选 `drone_quality_N.yaml.enc` 或 `drone_quality_no_gnss_N.yaml.enc`。界面上勾了 RTK 也应核对预检结果。参见 [LCC 2.7 空地融合手册](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/01-lcc-studio/v2.7.0/09-%E7%A9%BA%E5%9C%B0%E8%9E%8D%E5%90%88.html)。

### 粗对齐、三维匹配和 BA

1. `MapAlignment::alignMaps`（RVA `0x1155B0`）依次设基准地图，建立控制点回环和先验边，按全局描述子检索跨图图像并添加回环，向基准地图传播初值，再用 ICP 精化。控制点是带位置和方向的采集记录。`AerialControlPointsLoop`（`0x327FD0`）限地面与无人机或高清补拍地图配对，按共享标签从图像前缀绑定找到起降组。在控制点周围按 `kControlPointLoopRange=10.0` 建附近图像组，经检索产生候选对（`0x3255CE`、`0x326A30`）。匹配使用局部图像中的共同景物。设备和无人机的相机中心各自仍是不同观测。
2. `MatchImages`（RVA `0x1459D0`）将稀疏点体素抽样，在另一张地图中查找近邻，由这些点的图像观测形成跨图共视候选。图对按共视计数和排序筛选，再经过相机距离、已存在图对排除、MegaLoc 检索筛选，最后执行跨图二维特征匹配（`0x143CD0`）。SuperPoint/LightGlue 是另一路增强输入。XGRIDS 的公开实施例还描述了从二维观测构造稳健的三维轨迹描述子，并按描述子距离筛点对。2.7 出厂配置将 `kPoint3dMatchMaxNum` 和 `kSiftDescriptorMaxDist` 标为未使用，活动路径由三维共视候选引导二维验证。
3. `0x159410` 的 ICP 求解器在跨图匹配前后各有一处调用（`0x1162FA`、`0x88096`）。运行边由控制点、先验和检索匹配建立。原生求解中有带独立尺度变量的点对应和位姿先验。融合后合并或重三角化匹配轨迹，重新优化相机与稀疏点。空地 BA 用相机旋转/平移先验、相对位姿先验和 BA 前后重投影筛选。全局 BA 可在结尾用 Sim(3) 将结果重新贴回初始参考位姿系（`0x2503C0` → `0x24BA40`）。BA 入口 `0x8B7A0`，Ceres 2.2.0 字面量位于文件偏移 `0x680750`。

粗变换从已验证图对的轨迹提取三维对应。`0x158EC0` 至少要求 3 对，用 LO-RANSAC 和 Umeyama 型最小二乘相似变换，参数 `max_error=6.0`、最小内点率 `0.10`、置信度 `0.99`、动态试验倍率 `3.0`、最小/最大试验次数 `0 / size_t_max`。`0x11978E–0x119851` 根据地图的 RTK 标志或设备类型判定米制状态。两张图均为米制时固定尺度为 1，否则同时估计尺度。粗对齐后按机型距离门限和 `0.20` 的比例筛选内点。尺度 ICP 至少需要 10 对有效对应，每对点的权重为 1，以机型距离门限作为 Huber 尺度，求解器为 `DENSE_NORMAL_CHOLESKY` + `DOGLEG`，最多 200 次，16 线程（`0x1571D2–0x1571E9`、`0x15757B`、`0x157644–0x157668`）。

专利实施例将起降控制组先验写成距离矩阵 `D_G(i,j)=‖G_i−G_j‖` 与 `D_A(i,j)=‖A_i−A_j‖`，用控制组距离关系和局部视觉关系初始定尺度与坐标，进一步约束联合 BA。其目标包含各相机的像素重投影残差、跨图三维点距离、空地变换先验。二进制确认了上述阶段和对应参数入口，实施例里的每个残差写法仍应按专利来源理解。参见 [XGRIDS 空地数据融合专利 CN121353554A](https://eureka.patsnap.com/patent/CN121353554A)。

对实现者，统一变换用 `X_G = s R X_A + t`，其中 `R∈SO(3)`、`s>0`。空中 COLMAP 的 `q,t` 是 world-to-camera。先取相机中心 `C_A = −R_w2c,Aᵀ t_A`，将相机中心变换到 `C_G = sRC_A+t`，取得新朝向 `R_c2w,G = R R_c2w,A`，最后写回 `R_w2c,G = R_c2w,Gᵀ` 和 `t_G = −R_w2c,G C_G`。三维点和相机必须应用同一个相似变换。对于 ENU，先按坐标系及椭球高规则将各定位转为双精度 ECEF，再以同一个测区原点投影到 ENU，确保几何距离和门限都用米。

## 2. LCC 2.7 原软件复现

### 采集预设

小型试验采用一段地面扫描和同一台无人机的 **150–300 张**原始 JPG，地面与空中选同一天同光照条件。正常航线和低空起降连接图像沿同一视觉链覆盖。表中给出可用的固定试验值。

| 设置 | 试验值 |
| --- | --- |
| 地面 + 空中 | 有 RTK 用 L2 Pro + DJI M4E，双方 WGS84 同高程基准并保持 Fix。无 RTK 用 PortalCam P1 + M4E，P1 写空地融合类型控制点，界面关无人机 RTK。 |
| 航线 | 单焦距，倾斜拍摄约 45°，航向和旁向重叠均 85%，GSD 小于 1 cm。测区许可且可安全实现时设 `30 m` 航高，速度 `3 m/s`，每个起降组拍至 `35 m`。 |
| 起降位置 | 四角和中心各一个；大场景把间距保持在 `50–100 m`。选有独特固定纹理和清晰立面的地方，地面路线逐点经过并环绕拍摄。 |
| 起降连续照片 | 从 `1.5 m` 左右开始，镜头朝地面设备所拍的主体，逐渐转入和航线重叠的俯视角，组内邻图重叠 `≥85%`。一个连接点从三个以上方向补足覆盖。 |
| 导入约束 | 同分辨率且高于 `1024×768` 的 JPG/JPEG，Windows 任务总计不超过 1 万张、10 段地面、200 min。2.7 手册明确排除 L3。 |

固定值用于复现实验，场地的飞行条件决定可用航高。[XGRIDS 空地采集及起降衔接指南](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/06-best-practices/03-%E7%A9%BA%E5%9C%B0%E8%9E%8D%E5%90%88%E6%93%8D%E4%BD%9C%E6%96%B9%E6%B3%95.html) · [P1 控制点及目录结构](https://docs.xgrids.com/zh-cn/06-lixel-cybercolor/04-capture-guide/12-%E6%8E%A7%E5%88%B6%E7%82%B9.html)

### 建立任务与保全输出

1. 在支持 Creator Data 的 LCC Studio 专业版中打开「设置 → 高级 → Creator Data」。保持原始地面工程的 `project_data/` 与 `.xbin` 在一起，P1 的 `control_points.csv` 和 `photo/` 随工程保留。
2. 「马上生成 → 空地融合」。添加地面工程和含航线照片及起降照片的无人机根目录。P1 对每个控制点再选择它自己的起降子目录。比如 `drone/flight/`、`drone/link_01/`、`drone/link_02/` 均在 `drone/` 下，主输入选 `drone/`，逐点输入选 `link_01/` 等。保留文件 EXIF/XMP、侧车和相机朝向。
3. 固定一个小场景对照任务的输出设置为**标准**、最大高斯点数 **1200 万/块**、跨平台优化**开启**、曝光优化**关闭**，其他界面设置保留该版默认。无人机 RTK 按前表开启或关闭。启用 Creator Data 后运行到结束。记录任务页面实际显示的质量、点数和 RTK 预检结论。
4. 保全 `output/developer_data/{raw,perspective}/{images,masks,sparse}`、`map_remov.las`、`poses.csv`、`high_frequency_poses.csv`（若导出）与单份 LCC/PLY。两个 pose CSV 对应 10 Hz 和 200 Hz 的设备 IMU 轨迹，`timestamp,tx,ty,tz,qw,qx,qy,qz`，位置单位米，`q` 为 IMU 到世界。训练或外部复现用各自 `sparse/` 的相机外参。两套相机和点云以同一 LAS 偏移约定核对；RTK 场景从 LAS 头计算坐标后，再依据导出的本地 frame 检查是否应减头部 offset，全文的配准检验能发现重复加减偏移。

官方预览工具也能核查位置输入。调用 `plugins/inspection/resources/public/pose-20260920/extract_preview_poses.exe --lixel_paths <工程目录> --drone_path <照片目录> --out_dir <可写目录>`。`--skip_fix_rtk` 和 `--step_time` 采用数值输入，本机空目录试验用 `0` 和 `0.5`。通过标准输入传换行可跨过工具末尾的暂停。`merge.csv` 需要实际有数据行才算有轨迹，空目录也可能返回退出码 `0`。该工具的输出用于检查 RTK 覆盖和坐标系。原软件训练阶段走另一个可执行文件。参见 [Creator Data 与坐标约定](https://docs.xgrids.com/en-us/06-lixel-cybercolor/01-lcc-studio/v2.7.0/06-model-reconstruction.html)。

### 融合工具参数入口

| `test_sfm_fusion.exe` 参数 | 对应数据 |
| --- | --- |
| `--sfm_sparse_paths`, `--sfm_database_files`, `--retrieval_db_paths` | 每份 SfM 稀疏地图、局部特征数据库、图像检索数据库，按地图顺序。 |
| `--sfm_enhancement_database_files`, `--enhancement_matcher_model_path`, `--superpoint_min_inliers` | 匹配增强使用的 SuperPoint 数据库、LightGlue 模型以及内点门限。 |
| `--control_point_files`, `--cp_prefix_names_file`, `--lidar_point_cloud_files` | 各段控制点、控制点与图像目录的前缀绑定、LiDAR 点云。 |
| `--images_path`, `--output_path`, `--use_rig_camera`, `--use_lidar_constraint`, `--save_color` | 图像/输出目录和 rig、雷达约束及着色开关。 |
| `--sfm_fusion_config_file`, `--lixel_register_file`, `--max_cluster_size`, `--progress_file` | 融合配置、设备标定、分块上限及进度输出。 |

直接运行本机 `test_sfm_fusion.exe --help` 和 `test_sfm.exe --help` 均提前退出。按前述 GUI 任务入口启动可重用该版本原始配置。参数排列由主程序 RVA `0xD8C820` 的构造器与原生工具字符串相互验证。构造器固定 `--use_rig_camera 1`，`--use_lidar_constraint` 根据任务设 `0` 或 `1`，`--max_cluster_size` 根据分支传 `-1` 或 `10000`。最后的融合结果进入 `fusion_sfm_result`，供训练前检查。

## 3. LCC 2.7 出厂参数

### 地面与无人机的独立重建

地面以机型标定及扫描器位姿开始。`lixel_register.yaml.enc` 提供设备注册与标定对应关系，设备参数随扫描仪选择。L2 Pro 历史实跑的地面优化按外参、rig 相对位姿、焦距和 LiDAR 约束逐步放开，初段重投影尺度 12 px，后段 4 px。该记录是地面阶段的交叉验证，下面的融合 BA 用独立参数。

`device_drone.yaml.enc` 设 `FULL_OPENCV` 并允许优化 `k4/k5/k6`，`single_camera=false`、`single_camera_per_folder=false`、`use_rig_group=false`，地图类型为 `drone`。单路检索使用 MegaLoc，`retrival_topK=1000`，相似度 ≥ `0.30`，保留 `75`。`BuildTestGlobalSfmArgs`（`0xD8D800`）为 `test_sfm` 传 `--database_path`、`--image_path`、`--output_path`、`--map_config_file`、`--config_file`、`--config_file_device`、`--sfm_config_file`、`--keep_max_reconstruction 1`、`--gnss_file`、`--save_color` 和 `--epsg_code`。未传 GNSS 文件时用字符串 `0`。无人机增量 SfM 的 `sfm_config.yaml.enc` 包含 `SKY_1`，其初始化要求 100 内点、4 px 最大误差、16° 最小三角化角。注册最小内点率 0.25，RTK 辅助注册距离限 2 m，首次检查。普通三角化/过滤最小角均 2°，最多 500 次试验，局部 BA 上限 12 次。`SKY_1` 属于同包中的增量分支。主流程的全局入口同时接收下表的 SfM 质量参数。

| `drone_quality_N.yaml.enc` | N=0 | N=1 | N=2 | N=3 |
| --- | ---: | ---: | ---: | ---: |
| `max_num_features` 常规 | 3000 | 3000 | 3000 | 3000 |
| `max_num_features_sky` 空中 | 6000 | 10000 | 10000 | 10000 |
| `max_num_features_hdr` 高清 | 6000 | 12000 | 12000 | 12000 |
| `overlap` / `overlap_sky` / `overlap_hdr` / `overlap_video` | 10 / 10 / 5 / 10 | 15 / 10 / 5 / 10 | 15 / 10 / 5 / 10 | 15 / 10 / 5 / 10 |
| `loop_detection_num_images` / `_sky` / `_hdr` / `_video` | 50 / 30 / 50 / 60 | 100 / 60 / 100 / 60 | 100 / 60 / 100 / 60 | 100 / 60 / 100 / 60 |
| `loop_detection_period` / `_sky` / `_hdr` / `_video` | 2 / 2 / 2 / 1 | 2 / 1 / 1 / 1 | 2 / 1 / 1 / 1 | 2 / 1 / 1 / 1 |
| `gaussian.iteration` / `lod-iteration` | −24 / −3 | −48 / −6 | −48 / −6 | −48 / −6 |
| `gaussian.drone-iteration` / `drone-loss` | 1 / 1.0 | 1 / 1.0 | 2 / 1.0 | 3 / 1.0 |
| `gaussian.max-image-size` | 1920 | 4608 | 4608 | 4608 |

各档启用回环，回环特征上限均为 5120，SfM BA 上限 100，`max_cluster_size=-1`，分组 BA 每组 5、整体 2。表中 `overlap` 表示顺序匹配候选跨度，采集时的百分比是另一项。各档的 `no_gnss` 文件仅移除质量配置里的 `sfm.force_rtk` 并增加 `gaussian.estimate-visual-scale=40.0`。原生帮助将 `40.0` 解释为纯视觉模式按平均深度估计训练场景尺度的倍率。它位于 `DivideScene`/`ReconstructScene` 分支，地图间 Sim(3) 单独估计。设备配置中仍存在 `force_rtk=true`，主程序通过有效 GNSS 分支控制坐标转换及选档。用户侧以 RTK 开关和预检结果为准。

`match_enhancer_config.yaml.enc` 给出增强候选门限。SIFT 几何内点少于 30 才纳入弱匹配候选，LightGlue 验证至少 30 内点，SuperPoint 最长边 1024、至多 2048 特征，处理块 1225。顺序增强跨度 5，启用 rig 分组、跳过强 SIFT 对。额外检索图对默认关闭，其预设为 MegaLoc topK 50、每图 50 对、相似度 0.38。`max_enhance_pairs=0`。增强配置还设定提特征、重建 SuperPoint 库和执行匹配均开启。

### 空地地图融合

以下值来自同版 **`sfm_fusion_config.yaml.enc`**。配置读取入口 RVA `0x82900`。距离按米制地图的单位理解，BA 重投影误差为像素，描述子相似度和残差倍率无量纲。地面原始地图跨段对齐使用的 `globalopt/map_fusion_config.yaml.enc` 单独设搜索半径 0.4 m、6 个邻居、重叠比例 0.3、50 次 ICP。该配置属于地面地图处理，不能代替本表的空地视觉融合参数。

| 阶段 | 配置键和值 |
| --- | --- |
| 初始图像检索 | `model_name=MegaLoc`, `retrival_topK=50`。`similarity_threshold_homogeneous / heterogeneous=0.20 / 0.20`。候选图筛选 `homogeneous_image_filter_threshold / heterogeneous_image_filter_threshold=0.30 / 0.15`。 |
| 粗配准筛选 | `kOutlierPoint3dDistanceThreshold=3.0`，`_L2pro=0.2`、`_K1=0.4`。`kInlierPoints3dRatioThreshold=0.20`，`kImageMatchNumThreshold=3`，`kControlPointLoopRange=10.0`，`kSpatialLoopDistanceThreshold=2.0`。 |
| 3D 重叠与共视 | `kPoint3dDownSampleVoxelSize=0.10`，`kPoint3dSearchKnnRadius=0.40`，`kPoint3dDistThreshold / kDronePoint3dDistThreshold=30 / 300`，`kVisiblePoint3DNumThreshold=60`、`kVisiblePoint3DRatioThreshold=0.10`、`kCovision3DNumThreshold=60`。配置把 `kPoint3dMatchMaxNum=0` 和 `kSiftDescriptorMaxDist=0.8` 标为未使用。 |
| 图对排序和验证 | `kImageMatchScoreTopK=80`，`kEnableMatchImagesRetrievalFilter=true`。`kLoopImagesMaxDist / kLoopImagesMaxDistBtwDroneGround=30 / 80`，`kFeatureMatchNumThresholdBtwSameTypeImage / kFeatureMatchNumThresholdBtwDifferentTypeImage=60 / 30`。额外空间邻近补候选 `kEnableMatchImagesSpatialNeighborDetection=false`，保留参数普通/空地半径 `10 / 20`、每图最多 `50`。 |
| 绝对位姿先验 R/t | `kPriorRotationWeight / kPriorTranslationWeight` 默认 `20 / 300`，后缀 `_L2pro=100 / 600`、`_Drone=10 / 10`、`_AA=10 / 10`、`_Image=2 / 2`。 |
| 相对位姿与 BA | `kPriorRelativeRotationWeight / kPriorRelativeTranslationWeight=40 / 40`，`kBAMaxReprojectError / kBAMaxReprojectErrorHigh=12 / 18`。`kOptimizeAllImages=true`，读图重三角化 `kEnableLoadMapRetriangulation=true`，`kGlobalBATriangulationMode=anchored`，`kGlobalBASkipFinalCompleteMergeRetriangulate=true`。 |
| 规模和特征 | `kMaxNumMaps=1000`，`kMaxNumImages=100000000`。`kFeatDistriNbHD/SKY/Video/Defalut=512/128/128/128`。`bLixelFusion=false`。 |

缺项路径的常量会产生明显差异。`retrival_topK` 回退 100，`kSpatialLoopDistanceThreshold` 回退 6，`kDronePoint3dDistThreshold` 回退 100，`kPriorRelativeTranslationWeight` 回退 100。用安装包重放或独立实现时应显式使用表里的出厂值。

融合 BA 的阶段参数在原生 `0xE8810` 构造，打印器为 `0x323860`。第一组做 1 个外层轮次，外参可变，焦距、主点、额外畸变固定，启用绝对先验，符合类型条件时加相对先验。空地任务的损失尺度和合并/补全重投影门限均为 `18` px。仅含地图类型 `0–3` 时该值改为 `12`。第二组做 2 个外层轮次，损失尺度 `4`，合并/补全门限仍为 `18` px，焦距、主点及额外畸变按设备规则放开，外参仍可变。求解上限为 100 次，线性求解上限 100，`function_tolerance=1e-4`、`gradient_tolerance=1.0`、`parameter_tolerance=0.0`。三角化的 create/continue 角误差均 `2°`，complete 最大传递层数 `5`，重三角化角误差 `5°`、最小比例 `0.2`。最后一次 BA 后按 `kGlobalBASkipFinalCompleteMergeRetriangulate=true` 跳过补全、合并及重三角化。

`0x8B885–0x8B8EE` 遇到类型 `100`（Drone）会关闭融合 BA 的 LiDAR 约束。仅地面等符合条件的融合任务可追加 1 轮 LiDAR BA。空地任务的点云仍参与地面地图生成及后续几何流程，`--use_lidar_constraint=1` 也受融合工具内部的 Drone 判断约束。

### 训练、分区与稠密点

无人机各档均配置 `division-gpixels=21`、`division-voxel-size=0.4`、`division-overlap=4.0`、`division-use-environment-for-drone=true`。`DivideScene.exe` 的 GPixels 预算针对每块，空中视角可参与可见性和环境点分区，随后 `ReconstructScene.exe` 按分区训练。`drone-iteration` 是抽样倍率，`drone-loss` 是图像损失倍率。训练器的自动目标步数为 `19999 + (−iteration) × N`，其中 `N` 为该训练块加载的图像数（含鱼眼展开后的实际训练条目）。`iteration > 0` 时使用指定正值。例子中质量 N=1、一个块 300 张训练图时，预设计算为 `34399` 步。公式证据为 `ReconstructScene.exe` RVA `0x27ADF–0x27AF2`。任务另传的 CLI 值可以覆盖 YAML。

同一质量文件的 `densify`/`fusion` 节是**稠密点云**设置。`BuildDensifyPointCloudArgs` 构造器 `0xD8EB00` 为独立工具传质量文件。启用该阶段时，最小三角化角 1.5°，角度百分位 75，邻图最多 12、每视图最多 20 万有效像素、GPU batch 2、PatchMatch 级数 1、散斑 100、深度差阈值 0.01、像素采样步长 1。`cascade_debug_coarse_only=false`、`cascade_use_depth_range=false`、`same_camera_only=false`。深度先验类型 `prior_sensor_type=0`，`prior_sigma_base=0.005`、`prior_alpha=0.01`、`prior_cost_scale=2`、`prior_range_sigma_k=3`。

稠密融合至少 4 视图一致、相对深度差 0.006、法线差 45°、每点最多 32 个视图。GPU 可见性开，深度阈值 0.005，batch 1 亿，occupancy 开，阈值 0.1，`occ_min_hits=0`、`occ_depth_abs=-1`、`occ_depth_k=1`、`occ_max_dist=-1`。`fuse_color=false`、`save_visibility=false`、`truncate_max_depth=true`、`enable_spill=true`。分块配置每块 20 GB、相邻复制上限 4、目标像素比例 0.2、清理中间文件开启。导出网格的配置是 `mesh-voxel-size=0.2`、`mesh-sdf-trunc=1.2`、`mesh-max-depth=300`、`mesh-threshold=10`。独立复现可直接使用已融合的 SfM 稀疏点与 LiDAR 种子，下面的实测采用该路径。

### 版本证据索引

| 对象 | SHA-256 |
| --- | --- |
| `LccStudio.exe` | `882489fd64eb8606a73067dcd37a625ab2aa0b41cdd3ea09553f5a0eed3b70d5` |
| `test_sfm_fusion.exe` | `64ebee2f970dbb35d82caf96511d1c6b31dad6fad739b1398b7bf1b6d0ee314e` |
| `test_sfm.exe` | `b87882da6d3fbc06d34cc9dc0cd0b3ed36fd1e0a14d504b1195636ef6f9923a1` |
| `sfm_fusion_config.yaml.enc` | `95399626ba0061f3417a82144d09e053bda575cb6b9aec4ae27bf06329732529` |
| `sfm_fusion_config.yaml`（原生读取逻辑恢复） | `eecbc8f447683b8d2e8a92623fd0a5807f6171c3751c6d1059104d79134a038d` |
| `drone_quality_1.yaml.enc` / `drone_quality_no_gnss_1.yaml.enc` | `825234d46ef3559c527bcb07b53e346b7da3b30091cde382a73f6f5f061c72e9` / `638a69339252a3005d26f6a0ee10098d4ca66c656cf17734da58aaff3b999517` |
| `ReconstructScene.exe` / `GaussianReconstruct.dll` | `642daf7f23578e149e2609d91f694e91b78333fa9973252fd01d2182ba721a31` / `3eee5f41f9b06c07a07618ee340b8244d5473cab38402b409232e731db3f7ed9` |

预览插件 REA 证据 `ev_91addbf459e54bdcca425314c92b97b394dc99fe570633187d747d643511ecaf` 指向 `app.asar` 中 `dist/main/FileLoad/PoseTask.js`。它调用独立预览 EXE 并用 `merge.csv` 决定轨迹展示，找不到对应轨迹时回退到地面工程的 `project_data/poses.csv`。

## 4. Spirula 可运行复现

该方案从 Creator Data 和同场景无人机原图开始，用 [现有 LiDAR 对齐](lidar-alignment.md) 建立地面米制参照。针对当前可用的 Vulkan EXE，这条路径是 **联合视觉 SfM → 以地面相机锚定 Sim(3) → ICP → 扫描种子与照片 → 联合训练**。它复现单坐标系单模型的结果。LCC 的独立空中 SfM、跨图三维点描述子图和原生融合 BA 有各自的实现。

### 整理图像和米制锚点

选 `developer_data/raw` 的图像和稀疏模型，或者一起选 `perspective` 的图像与稀疏模型。照片按训练分组放到 `images/ground/`、`images/drone/`，`drone/` 应包括所有升降与航线照片。保持相对名唯一。示例中 `ground/cam0` 与 `ground/cam1` 是镜头文件夹。若原始数据按 `map_0/camera_0` 排列，按实际相对名改命令内两条相机选择器。把地面扫描复制到工作目录作为 `scan.las`，原始工程可保留用于校验。

`colmap model_converter --input_path <地面 sparse 或 sparse/0> --output_path <已创建空目录> --output_type TXT` 可得到地面 `cameras.txt`、`images.txt`。每张地面照片由 `images.txt` 的位姿行和下一行观测组成，观测行可以为空。使用位姿行的 `CAMERA_ID` 查 `cameras.txt`，把其 `width`、`height`、模型及参数填进锚点。位姿转成 OpenCV camera-to-world 的 3×4 `[R_w2cᵀ | −R_w2cᵀt_w2c]`，单位米。`name` 必须和工作目录下的相对路径一致。

以下是 `lidar/anchors.json` 的一条格式示例，生产数据由地面 COLMAP 逐张填写。常用相机模型 ID 为 `1` PINHOLE、`4` OPENCV、`5` OPENCV_FISHEYE、`10` THIN_PRISM_FISHEYE。使用该导出自身的图像尺寸及内参。

```json
{
  "frame": "scan",
  "anchors": [
    {
      "name": "ground/cam0/frame001.jpg",
      "scan": "D:/fusion/scan.las",
      "c2w": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 1.5]],
      "camera": {"model": 5, "width": 4000, "height": 3000,
                 "params": [1100, 1100, 2000, 1500, 0, 0, 0, 0]}
    }
  ]
}
```

真实场景至少取 3 个分散的有效站位，并优先写入所有带地面位姿的照片。无人机照片不给地面锚点。掩膜可从 Creator Data 转入对应相对路径，以 `0=忽略、255=保留` 统一格式。启用前抽查地面人物标记，并检查同相机同尺寸。

### 运行与验收

在仓库根目录运行。已有本地构建时可直接用 `build_vulkan/spirula.exe`，需要构建时用 `build_develop.bat -DSS_BACKEND=vulkan`。SfM 用 Vulkan；已生成的 COLMAP 训练数据也可由 CUDA 训练。以下参数是大于合成夹具的现场试验起值。

```powershell
$spirula = (Resolve-Path ./build_vulkan/spirula.exe).Path
$work = 'D:/fusion'
$scan = "$work/scan.las"
$cameraArgs = @('--camera-model', 'ground/cam0=opencv-fisheye', '--camera-model', 'ground/cam1=opencv-fisheye')
if (Test-Path "$work/cameras-manifest.json") { $cameraArgs = @('--manifest', "$work/cameras-manifest.json") }
$maskArgs = @()
if (Test-Path "$work/masks") { $maskArgs = @('--masks', "$work/masks") }
& $spirula sfm auto "$work/images" -o $work --quality high --data-type individual `
  --camera-model opencv @cameraArgs @maskArgs `
  --pairs prefilter --prefilter-neighbors 64 --overlap 12 --prefilter-sequential `
  --metric-gps none --max-image-size 3200 --max-features 8192 --ratio 0.8 --min-inliers 15 --max-error 3
if ($LASTEXITCODE) { throw 'SfM failed' }
& $spirula lidar $work --cloud $scan --mode auto --points 500000 --track-cap 12
if ($LASTEXITCODE) { throw 'LiDAR alignment failed' }
& $spirula train 3dgs --data $work --num-iterations 30000 --cap-max 7000000 `
  --sh-degree 0 --depth-supervision-weight 0 --disable-viewer 1 --output-dir-prefix "$work/train-output"
if ($LASTEXITCODE) { throw 'Training failed' }
```

透视版导出用与 `cameras.txt` 相应的 `pinhole` 或 `opencv` 选择器，也可用第 5 节生成的精确内参清单。小图集（几百张以内）如果候选图检索漏掉起降衔接，把整段 `--pairs prefilter --prefilter-neighbors 64 --overlap 12 --prefilter-sequential` 改成 `--pairs exhaustive`。上面的 `--metric-gps none` 同时适用于已有地面米制坐标的对照试验。要使用航拍 RTK，先将照片坐标转换到 LAS 的米制 frame，再生成每行 `image_name X Y Z` 的文本，加 `--metric-positions FILE --metric-max-error 0.10 --metric-max-error-frac 0`。如果相机锚点与 LAS 都已在绝对米制坐标，直接保留 `--mode auto` 也可继承该坐标。检查 `sparse/0/lidar_alignment.json` 的米制变换。位置先验只能定位已有连通模型。空地缺少视觉重叠时，它不会自行补出跨图轨迹。

`spirula lidar` 用相机方向一致性 ≤3° 筛锚点，位置容差 `max(0.05 m, 0.02 × 锚点跨度)`，以点对求尺度和平移，再用点到面 ICP 精化。保留扫描没覆盖处的视觉稀疏点，以免屋顶随点云裁剪丢失。每个扫描种子保留最多 12 个可见图像观测，深度图最长边 1600 px，种子可见性深度容差为 `0.03z + 0.05 m`。给预设明确设置 `--depth-supervision-weight 0`，验证目标是坐标、种子和联合照片训练。`--num-iterations` 是停止步数，`--max-steps` 是学习率调度长度。

按中间结果验收，再关注渲染。

| 检查点 | 现场对照阈值与处理 |
| --- | --- |
| 稀疏注册 | 在 `sparse/0` 中确认两路相机都在，目标为关键起降组都有注册相机且总无人机注册率 ≥90%。跨图观测应分散于至少三个起降组。若只剩分离图，修复桥接数据或补匹配后再训练。 |
| 米制对齐 | 查看 `sparse/0/lidar_alignment.json` 的尺度、变换、`residual_m` 及锚点内点。小场景扫描中值目标 ≤0.05 m，重投影中值目标 ≤1.5 px。以至少三个未参与配准的共视实体检查，空地模型差值目标 ≤0.10 m。阈值属于此复现实验。 |
| 高斯 | 同一 `splat.ply` 能同时从高空渲染出屋顶、从地面渲染出立面。沿起降路径复查有无双层立面、尺度跳变、透明带和接缝。取地面及空中各一组留出图，分开计算误差，避免训练帧 PSNR 掩盖接缝。 |

若从源码使用 `spirula sfm survey`，可用已有地面米制相机做直接注册。已知位姿先三角化，再用 PnP 注册无人机，然后视觉和扫描面联合 BA。当前源码缺省相机中心先验 5 cm、扫描面搜索半径 0.25 m、LiDAR 面残差倍率 20 px/m。首轮视觉 BA `2×100`、12 px 损失/筛选，最终标定 BA `3×100`、4 px，rig 中间段 `2×100`、4 px 损失及 12 px 筛选。这个变体主动在最终 BA 启用扫描面，实验使用前述合成验证过的 `auto` 路径。准备第 5 节脚本的输入，使用包含 `survey` 的新构建执行以下命令。见 [地面已知位姿和详细照片联合 BA](lidar-alignment.md)。

```powershell
$survey = "$work/survey"
& $spirula sfm survey --images "$work/images" --output $survey `
  --poses "$work/ground-poses.txt" . 0 1 0 2 3 4 1 5 6 7 `
  --intrinsics "$work/intrinsics.txt" --flat drone --scan $scan --plane-ba @maskArgs
if ($LASTEXITCODE) { throw 'Survey failed' }
& $spirula lidar $survey --cloud $scan --mode keep --points 500000 --track-cap 12
if ($LASTEXITCODE) { throw 'LiDAR seed generation failed' }
```

`--poses` 的列号为零基，表示文件无表头、位姿是 world-to-camera，列顺序是 `name qw qx qy qz tx ty tz`。训练时把 `--data` 指向 `$survey`。

大场景用当前源码构建后，可在统一坐标的结果上运行 `spirula partition split <dataset> --method lcc --gpixels 21 --voxel-size 0.4 --overlap 4 -o partition.json`。每块使用同一份数据并传 `--partition partition.json --partition-part <从 0 开始的块号>`。分块完成后运行 `spirula partition merge partition.json --runs <各块输出的父目录> -o merged.ply`，按核心所有权合并。可见性应包括融合后屋顶等扫描盲区，因而默认使用联合数据集的种子。本机用于合成试验的 EXE 早于该分区方法。见 [分区训练与合并](scene-partition.md)。

### 合成试验实测

Vulkan 构建在 RTX 4070 上，固定种子合成了 8 张地面图、7 张空中图、5 张带纹理的不同高度平面及同一坐标系中的扫描点。只给地面相机锚点。使用 640×480 图像、590 px 焦距、穷举匹配、最长边 640、4096 特征、`ratio=0.8`、`min-inliers=15`、`max-error=3`。训练 3000 步、上限 10 万、SH0、无图像深度损失。

| 指标 | 测量值 |
| --- | --- |
| 注册 / 视觉几何 | 15/15（地面 8、空中 7），共 1 个模型，重投影中值 0.073 px，均值 0.128 px，10,011 个稀疏点。 |
| 扫描对齐 | 8/8 地面锚点，点到面中值 0.000926 m，生成 15 张深度图。 |
| 相机中心真值 | 地面 8 张 RMSE 1.094 mm，空中 7 张 RMSE 2.812 mm。 |
| 融合数据 | 74,572 扫描种子、1,050 个扫描空白处的 SfM 点、276,928 个观测。 |
| 训练 | 3000 步，15.494 s，单份 `splat.ply` 含 100,000 高斯。最后采样训练帧 PSNR 29.18 dB。 |

按第 5 节提取脚本并重新执行，得到相同的 15/15 注册、0.073 px 中值、种子与观测计数，训练 14.288 s 后再次输出 100,000 高斯。该次最后采样训练帧为 28.06 dB。

## 5. 可复制的数据准备和测试命令

### 真实数据准备脚本

将下方代码保存为 `stage-xgrids.py`。它按相机 ID 分组、生成精确相机清单与锚点，用硬链接或复制摆放照片，不修改输入。空中照片按相对路径排序并统一放在 `drone/`，适用于单一航拍相机。启用原始掩膜时需要 Pillow，脚本按 XGRIDS 的白色无效掩膜约定翻转。只使用 Python 标准库即可准备无掩膜数据。

```powershell
$export = 'D:/capture/output/developer_data/raw'
$textModel = 'D:/fusion-text-model'
$drone = 'D:/capture/drone'
$scan = (Resolve-Path 'D:/capture/output/developer_data/map_remov.las').Path
$work = 'D:/fusion'
New-Item -ItemType Directory -Path $textModel | Out-Null
colmap model_converter --input_path "$export/sparse" --output_path $textModel --output_type TXT
if ($LASTEXITCODE) { throw 'COLMAP export failed' }
python stage-xgrids.py $export $textModel $drone $scan $work
if ($LASTEXITCODE) { throw 'Dataset staging failed' }
```

存在 `sparse/0` 时将 `--input_path` 改为 `"$export/sparse/0"`。脚本需要新的工作目录。执行第 4 节命令时把 `$scan` 保留为 Creator Data 的绝对点云路径。选择 `survey` 路径时，脚本生成的 `ground-poses.txt` 和 `intrinsics.txt` 可直接作为输入，这时给 `survey` 与 `lidar` 使用原工作目录中相同的掩膜及扫描坐标。

<details>
<summary>stage-xgrids.py</summary>

```python
"""Stage a metric XGRIDS COLMAP export and a UAV JPG folder for Spirula."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil

MODELS = {
    "SIMPLE_PINHOLE": (0, "simple-pinhole"),
    "PINHOLE": (1, "pinhole"),
    "SIMPLE_RADIAL": (2, "radial"),
    "RADIAL": (3, "radial"),
    "OPENCV": (4, "opencv"),
    "OPENCV_FISHEYE": (5, "opencv-fisheye"),
    "FULL_OPENCV": (6, "full-opencv"),
    "THIN_PRISM_FISHEYE": (10, "thin-prism-fisheye"),
}

def link_or_copy(src, dst):
    dst.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)

def camera_to_world(q, t):
    length = math.sqrt(sum(v * v for v in q))
    w, x, y, z = (v / length for v in q)
    rot = [
        [1 - 2*(y*y+z*z), 2*(x*y+z*w), 2*(x*z-y*w)],
        [2*(x*y-z*w), 1 - 2*(x*x+z*z), 2*(y*z+x*w)],
        [2*(x*z+y*w), 2*(y*z-x*w), 1 - 2*(x*x+y*y)],
    ]
    return [row + [-sum(a*b for a, b in zip(row, t))] for row in rot]

def camera_rows(file):
    cameras = {}
    for line in file.read_text(encoding="utf-8-sig").splitlines():
        if line.strip() and not line.lstrip().startswith("#"):
            key, name, w, h, *params = line.split()
            cameras[int(key)] = name, int(w), int(h), [float(v) for v in params]
    return cameras

def images_rows(file):
    with file.open(encoding="utf-8-sig") as stream:
        for line in stream:
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            image_id, *values, camera_id, name = line.strip().split(maxsplit=9)
            next(stream, None)
            yield int(image_id), int(camera_id), name.replace(os.sep, "/"), values

def find_mask(root, name):
    if root is None:
        return None
    path = root / name
    choices = [Path(str(path) + ".png"), path.with_suffix(".png"),
               path.parent / (path.stem + "_mask.png")]
    return next((p for p in choices if p.is_file()), None)

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("export", type=Path, help="raw or perspective directory with images/")
parser.add_argument("text_model", type=Path, help="COLMAP text model directory")
parser.add_argument("drone", type=Path, help="all UAV JPGs including takeoff/landing images")
parser.add_argument("scan", type=Path, help="LAS, LAZ or PLY in the camera model frame")
parser.add_argument("output", type=Path)
parser.add_argument("--ground-masks", type=Path, help="source masks; white means discard")
args = parser.parse_args()

cameras = camera_rows(args.text_model / "cameras.txt")
images = list(images_rows(args.text_model / "images.txt"))
ground_folders = {camera_id for _, camera_id, _, _ in images}
drones = sorted(p for p in args.drone.rglob("*")
                if p.is_file() and p.suffix.lower() in (".jpg", ".jpeg"))
if len(images) < 3 or not drones or not args.scan.is_file():
    raise ValueError("Need at least three ground poses, UAV images and an existing scan")
for key in ground_folders:
    if cameras[key][0] not in MODELS:
        raise ValueError(f"Unsupported camera model: {cameras[key][0]}")
for _, _, name, _ in images:
    if not (args.export / "images" / name).is_file():
        raise ValueError(f"Missing ground image: {name}")
args.output.mkdir(parents=True, exist_ok=False)
mask_root = args.ground_masks
if mask_root is None and (args.export / "masks").is_dir():
    mask_root = args.export / "masks"
if mask_root is not None:
    from PIL import Image, ImageOps
anchors, poses, flags, intrinsics, manifest_cameras = [], [], [], [], []
for key in sorted(ground_folders):
    name, _, _, params = cameras[key]
    folder = f"ground/cam_{key}"
    flags += ["--camera-model", folder + "=" + MODELS[name][1]]
    survey_name = "RADIAL" if name == "SIMPLE_RADIAL" else name
    survey_params = params + [0.] if name == "SIMPLE_RADIAL" else params
    intrinsics.append(" ".join([folder, survey_name, *(str(p) for p in survey_params)]))
    manifest_cameras.append(dict(prefix=folder, model=MODELS[name][1], params=survey_params))
for image_id, camera_id, name, w2c in images:
    source = args.export / "images" / name
    rel = f"ground/cam_{camera_id}/{image_id:08d}{source.suffix.lower()}"
    link_or_copy(source, args.output / "images" / rel)
    mask = find_mask(mask_root, name)
    if mask:
        mask_file = args.output / "masks" / (rel + ".png")
        mask_file.parent.mkdir(parents=True, exist_ok=True)
        with Image.open(mask) as pixels:
            ImageOps.invert(pixels.convert("L")).save(mask_file)
    poses.append(" ".join([rel, *w2c]))
    q_t = [float(v) for v in w2c]
    model, w, h, params = cameras[camera_id]
    anchors.append(dict(name=rel, scan=str(args.scan.resolve()), c2w=camera_to_world(q_t[:4], q_t[4:]),
                        camera=dict(model=MODELS[model][0], width=w, height=h, params=params)))
for k, source in enumerate(drones):
    target = args.output / "images" / "drone" / f"{k:08d}{source.suffix.lower()}"
    link_or_copy(source, target)
for name, lines in [("ground-poses.txt", poses), ("intrinsics.txt", intrinsics),
                    ("camera-flags.txt", flags)]:
    (args.output / name).write_text("\n".join(lines) + "\n", encoding="utf-8")
(args.output / "cameras-manifest.json").write_text(
    json.dumps(dict(cameras=manifest_cameras), indent=2) + "\n", encoding="utf-8")
(args.output / "lidar").mkdir()
(args.output / "lidar" / "anchors.json").write_text(
    json.dumps(dict(frame="scan", anchors=anchors)), encoding="utf-8")
print(f"{len(anchors)} ground poses, {len(drones)} UAV images")
```

</details>

### 从零生成合成输入

将下方代码保存为 `make-images.py`。需要 Python 3、NumPy 和 OpenCV，依赖只用于生成测试图像。找不到真实 `.xbin` 配对数据时，可以用这套数据验证 Spirula 从 SfM 到 PLY 的命令和坐标约定。

```powershell
$spirula = (Resolve-Path ./build_vulkan/spirula.exe).Path
$work = 'D:/fusion-smoke'
python make-images.py $work
if ($LASTEXITCODE) { throw 'Fixture generation failed' }
& $spirula sfm auto "$work/images" -o $work --quality high --data-type individual `
  --camera-model pinhole --focal 590 --pairs exhaustive --max-image-size 640 `
  --max-features 4096 --ratio 0.8 --min-inliers 15 --max-error 3 --metric-gps none --lang en
if ($LASTEXITCODE) { throw 'SfM failed' }
& $spirula lidar $work --cloud "$work/scan.ply" --mode auto --points 500000 --track-cap 12 --lang en
if ($LASTEXITCODE) { throw 'LiDAR alignment failed' }
& $spirula train 3dgs --data $work --num-iterations 3000 --cap-max 100000 `
  --sh-degree 0 --depth-supervision-weight 0 --disable-viewer 1 --output-dir-prefix "$work/train-output" --lang en
if ($LASTEXITCODE) { throw 'Training failed' }
```

结果位于 `train-output/<运行名>/step-000003000.ckpt/splat.ply`。合成输入为可控几何，低误差用于验证尺度、相机中心和文件转换。

<details>
<summary>make-images.py</summary>

```python
import cv2
import json
import math
import numpy as np
from pathlib import Path
import sys

root = Path(sys.argv[1]).resolve()
W, H, f = 640, 480, 590.
rng = np.random.default_rng(110)
K = np.array([[f,0.,W/2],[0.,f,H/2],[0.,0.,1.]])
color = (160,160,130)
planes = [
    (-3.4, -2.9, 3.4, 2.9, 0.),
    (-1.1, -.85, .25, .9, -.65),
    (.75, .15, 2.35, 1.9, -.38),
    (-2.0, -1.65, -1.0, -.45, -.48),
    (.4, -1.65, 1.1, -.5, -.80),
]
def planeTexture(plane):
    x0,y0,x1,y1,_ = plane
    w,h = max(300,round((x1-x0)*250)), max(300, round((y1-y0)*250))
    tex = rng.integers(145, 220, size=(h,w,3), dtype=np.uint8)
    for i in range(round(w*h/700)):
        xx,yy = (int(j) for j in rng.integers([0,0], [w,h]))
        c = tuple(int(j) for j in rng.integers(15,230,size=3))
        size = int(rng.integers(3,13))
        if i%2:
            cv2.circle(tex,(xx,yy),size,c,-1,cv2.LINE_AA)
            cv2.circle(tex,(xx,yy),size+2,(33,141,235),1,cv2.LINE_AA)
        else:
            cv2.rectangle(tex,(xx-size,yy-size),(xx+size,yy+size),c,-1,cv2.LINE_AA)
    return tex

texture = [planeTexture(p) for p in planes]
views = [
    ("ground/cam0/001.jpg", (-1.8,-.55,-2.55)),
    ("ground/cam0/002.jpg", (-1.2,-.55,-2.55)),
    ("ground/cam0/003.jpg", (-.55,-.25,-2.55)),
    ("ground/cam0/004.jpg", (.25,-.25,-2.55)),
    ("ground/cam0/005.jpg", (.85,.2,-2.55)),
    ("ground/cam0/006.jpg", (1.5,.65,-2.55)),
    ("ground/cam0/007.jpg", (1.5,.9,-2.55)),
    ("ground/cam0/008.jpg", (.6,.9,-2.55)),
    ("drone/001.jpg", (-1.3,-.7,-3.1)),
    ("drone/002.jpg", (-1.1,-.6,-3.8)),
    ("drone/003.jpg", (-.7,-.4,-4.4)),
    ("drone/004.jpg", (.0,-.2,-5.2)),
    ("drone/005.jpg", (.8,.4,-5.4)),
    ("drone/006.jpg", (-.2,.5,-5.8)),
    ("drone/007.jpg", (-.4,-.15,-5.9)),
]
def project(c, x0,y0,x1,y1,z):
    xyz = np.array([[x0,y0,z],[x1,y0,z],[x1,y1,z],[x0,y1,z]]) - c
    projected = xyz @ K.T
    return (projected[:,:2] / projected[:,2:]).astype(np.float32)
for name, c in views:
    image = np.zeros((H,W,3), dtype=np.uint8)
    image[:] = color
    for (plane, tex) in sorted(zip(planes,texture),key=lambda item: -item[0][-1]):
        h, w = tex.shape[:2]
        src = np.array([[0,0],[w-1,0],[w-1,h-1],[0,h-1]], np.float32)
        trans = cv2.getPerspectiveTransform(src, project(c, *plane))
        cv2.warpPerspective(tex, trans, (W,H), dst=image,borderMode=cv2.BORDER_TRANSPARENT)
    file = root / 'images' / name
    file.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(file),image,[cv2.IMWRITE_JPEG_QUALITY, 96])

scan = root / "scan.ply"
lidar_points = []
for x0,y0,x1,y1,z in planes:
    for y in np.arange(y0, y1, .025):
        for x in np.arange(x0, x1, .025):
            lidar_points.append((x,y,z))
with scan.open("w") as file:
    file.write(f"ply\nformat ascii 1.0\nelement vertex {len(lidar_points)}\nproperty float x\n"
               "property float y\nproperty float z\nproperty uchar red\n"
               "property uchar green\nproperty uchar blue\nend_header\n")
    for pt in lidar_points:
        print(*pt, *color, file=file)
anchors = [
    dict(name=name, scan=str(scan.resolve()),
         c2w=[[1,0,0,centre[0]],[0,1,0,centre[1]],[0,0,1,centre[2]]],
         camera=dict(model=1,width=W,height=H,params=[f,f,W/2,H/2]))
    for name, centre in views if name.startswith('ground/')
]
(root / "lidar").mkdir()
(root / "lidar" / "anchors.json").write_text(json.dumps(dict(frame="scan", anchors=anchors)))
```

</details>
