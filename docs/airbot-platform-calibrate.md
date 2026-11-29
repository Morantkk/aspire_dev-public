# AIRBOT 双臂平台：三相机自动标定

一块 ChArUco 板平放在桌上，全程不动，不用尺子量任何东西。跑一遍得到：

| 结果 | 用途 |
| --- | --- |
| top 相机在世界坐标系里的位姿 | 安装进标定包，物体定位用它 |
| 右臂底座相对左臂的位置 | 写回机器人模型和 `station.yaml` |
| 桌面高度（模型的 z = 0 对上真实桌面） | 写回机器人模型和 `station.yaml` |
| 左、右腕部相机相对第 6 轴的位姿 | 只保存在 `tabletop.json`，运行时目前不用 |

世界坐标系以**左臂底座**为准：x 朝桌子远端，y 朝左，z 朝上，z = 0 在桌面。

方法说明见 [calibration/README.md](../src/cap_harness/yam_real/calibration/README.md)，
完整的 bring-up 流程见 [airbot-bringup.md](airbot-bringup.md) 的 Stage 9。

## 准备

- 标定板：9×7 格，方格 45 mm，marker 33 mm，字典 `DICT_5X5_1000`，板厚 8 mm。
  换板子时，下面命令里的 5 个板子参数和 `--board-thickness` 都要跟着改。
- 板子**图案朝上平放**，中心放在两臂底座连线**前方约 40 cm 的正中间**，长边朝左右方向。
  不用量：偏 6 cm 以内、转 15° 以内，所有位姿都能看到大部分板子。
- 两臂之间的桌面上**不要放别的东西**。程序只知道机械臂、腕部相机和桌面，不会避开其他物体。
- 标定过程中**板子不能动**；人在机械臂旁边，急停在手边。

## 指令

每条需要一直运行的命令各开一个终端。所有命令都在仓库根目录下执行。

```bash
cd ~/projects/aspire_dev

# ---------- 终端 A：硬件驱动（厂商运行时，每条臂一个 Docker 容器） ----------
# 机械臂上电初始化时可能会动一下。
# 成功时最后会打印每条臂的序列号，例如：
#   can1 -> /PZ51C02530000713   （左臂）
#   can0 -> /PZ31C02510000459   （右臂）
# can0 / can1 的编号重启后可能对调，没有关系：左右是按序列号认的。
pixi run -e ros2 vendor-up

# ---------- 终端 B、C：两个 arm server（上层程序和厂商运行时之间的桥） ----------
# 各自出现 "serving :11333"（左）和 "serving :11334"（右）就是启动好了。
# 启动时机械臂应该保持不动。
pixi run -e ros2 arm-server left  --station airbot-bench --config-root stations
pixi run -e ros2 arm-server right --station airbot-bench --config-root stations

# ---------- 终端 D：标定 ----------
# 机械臂要在零位附近（每个关节离零位 0.2 rad 以内）。刚上电时停的位置就符合，
# 不用先回零；标定程序第一步会自己走到零位，最后也回到零位。
# 如果机械臂不在零位附近，程序会拒绝运行，这时先回零（见下面"回零位"）。
# system2 必须是停着的：标定要独占三台相机。
#
# --output-dir      必须是一个还不存在的新目录；已存在时换个名字，例如 tabletop-1201。
# --confirm-motion  确认允许机械臂运动，不加会直接拒绝。
#
# 三种运行方式，区别只在最后的选项：
#   （不加）       全自动，先左臂后右臂，中间不停。约 4–5 分钟。
#   --together     全自动，双臂同时动。约 2.5 分钟。
#   --step         半自动，每次运动前等你按回车。可以和 --together 一起用。

# 默认，无需按下enter，先左后右
pixi run calibrate tabletop --station airbot-bench --config-root stations \
  --squares-x 9 --squares-y 7 --square-length 0.045 --marker-length 0.033 \
  --dictionary DICT_5X5_1000 \
  --output-dir outputs/calibration/tabletop-auto --confirm-motion

# 默认，无需按下enter，双臂同时
pixi run calibrate tabletop --station airbot-bench --config-root stations \
  --squares-x 9 --squares-y 7 --square-length 0.045 --marker-length 0.033 \
  --dictionary DICT_5X5_1000 \
  --output-dir outputs/calibration/tabletop-together --confirm-motion --together
```

上面的用时是按轨迹长度估算的，还没有在真机上计时。

回零位（只在机械臂不在零位附近时需要）：

```bash
pixi run system2 --station airbot-bench --station-config-root stations --allow-motion   # 终端 D
pixi run mcp-call cap_program_go_home                                                   # 终端 E
# 看到 "home_verified": true 后，在终端 D 按 Ctrl+C 停掉 system2。
```

## 运行过程

1. 打开三台相机，top 相机先看板子，打印 `[fixed] board seen: N corners`。
   这一步如果报 `the fixed camera does not see the board`，机械臂还没有动过，
   挪一下板子、换一个输出目录重新运行即可。
2. 打印 `checking the trajectory in the model ...`：在模型里把整条轨迹检查一遍
   （关节限位、离桌面 5 cm、两臂相距 12 cm 以上，腕部相机也算在内）。
   通不过就直接报错，机械臂一步都不会动。`--together` 时这一步要十秒左右。
3. 机械臂先走到零位，再走到第 1 个位姿：从零位抬起、转向中间、夹爪朝下看板子。
   这是幅度最大的一个动作，大约 7–8 秒。
   如果腕部相机在第 1 个位姿看不到板子，机械臂会自己回到零位，然后报错提示板子该放在哪。
4. 依次走完 21 个位姿，每个停稳后拍一张，打印 `[left] pose k/21: N corners, x px`。
   每个位姿都对准板子中心，正常应该看到 40 个以上的角点。
5. 回到零位。不加 `--together` 时，接着右臂重复第 3–5 步。
6. 求解并打印结果。

每拍完一个位姿，数据就写进输出目录的 `samples.json`。中途出错或者按 `Ctrl+C`，
机械臂会停在当前位置并保持住，已经拍到的数据不会丢。

## 标定之后：写回模型，安装相机标定

```bash
# 1. 把实测的两臂底座位置和桌面高度写回机器人模型和工作台配置，
#    再用保存的数据重新求解一遍作为验证。--board-thickness 是板厚，单位米。
#    --tabletop 是上一步的输出目录；--output-dir 同样必须是新目录。
pixi run bringup apply-tabletop --station airbot-bench --config-root stations \
  --tabletop outputs/calibration/tabletop --board-thickness 0.008 \
  --output-dir outputs/calibration/tabletop-applied

# 2. 仓库自带的示例配置 airbot-example 和工作台共用同一个模型文件，要同步，
#    否则 test-airbot 会失败。
pixi run bringup apply-tabletop --station airbot-example \
  --tabletop outputs/calibration/tabletop --board-thickness 0.008 \
  --output-dir /tmp/tabletop-example

# 3. 安装 top 相机的标定（用第 1 步重新求解出来的那份）。
pixi run bringup install-calibration --station airbot-bench --config-root stations \
  --calibration outputs/calibration/tabletop-applied/calibration.json

# 4. 确认模型和配置一致。
pixi run test-airbot
```

应该依次看到 `APPLY-TABLETOP PASS`（两次）、`INSTALL-CALIBRATION PASS`、`20 passed`。
之后重新启动 system2，新的模型和标定才会生效。

## 怎么看结果

标定命令最后打印的内容，也保存在输出目录的 `tabletop.json` 里：

| 字段 | 含义 | 合格标准 | 2026-11-29 的结果（旧的 15 点轨迹） |
| --- | --- | --- | --- |
| `wrist_left` / `wrist_right` 那两行 | 腕部手眼求解的残差和有效位姿数 | ≤ 10 mm、≤ 3°，至少 12 个位姿（超出会直接报错） | 2.56 mm / 0.39°，1.93 mm / 0.36°，各 15 个 |
| `arm_base_distance_m` | 两臂底座中心的距离 | 和实际大致相符 | 0.789 m |
| `right_base_shift_mm` | 右臂底座和模型里的位置差多少 | 写回模型之前多大都可以；写回之后应接近 0 | 写回前 (−29.8, +12.0, +2.2) |
| `board_height_m` | 板面在世界坐标系里的高度 | 写回之后应等于板厚 | 写回前 0.0263，写回后 0.0080 |
| `board_tilt_deg` | 板面相对世界水平面的倾斜 | 1° 左右以内；这一项不会被修正 | 1.08° |

模型已经按 2026-11-29 的结果写回过。所以再标定一次时，`right_base_shift_mm` 应该只有几毫米，
`board_height_m` 应该在 8 mm 附近：这两个数就是两次标定之间的重复性。

输出目录里还有：`samples.json`（原始数据，可以离线重新求解）、`calibration.json`
（top 相机，给 `install-calibration` 用）、`fixed.png` 和 `left-XX.png` / `right-XX.png`
（每个位姿拍到的图）。

离线重新求解，不需要硬件：

```bash
pixi run calibrate solve outputs/calibration/tabletop/samples.json --output-dir <新目录>
```

2026-11-29 那次标定的数据和结果保存在 `bringup-reports/calibration/20261129-tabletop/`。

## 固定轨迹

两条臂各走固定的 21 个关节位姿，保存在
[airbot_tabletop_poses.py](../src/cap_harness/yam_real/calibration/airbot_tabletop_poses.py)。
每次标定走的都是同一条轨迹，和板子摆在哪无关。

每个位姿都让腕部相机对准桌面上同一个点（底座连线前方 0.40 m 的正中间），区别在于：

- 从哪个方向看：向自己这一侧倾斜 20°–50°，沿桌面前后方向倾斜 −36°–+12°；
- 绕相机光轴自转 −45°、0° 或 +45°；
- 相机离这个点 0.34 m 或 0.42 m。

两条臂的轨迹左右对称，各自始终待在自己这一侧。向自己一侧倾斜小于 20° 的视角没有用：
那样两条臂同时走到同一个视角时会在板子上方碰到一起。

这条轨迹在模型里的指标（2026-11-29 生成）：

| 指标 | 数值 |
| --- | --- |
| 姿态变化（绕三个轴的均方根转角） | 37.6°、20.7°、13.6°（旧的 15 点是 20.6°、7.7°、6.6°） |
| 板子放正时每个位姿能看到的角点 | 46–48 个（共 48 个） |
| 板子偏 6 cm、转 15° 时最少能看到的角点 | 36 个 |
| 双臂同时动时两臂最近的距离 | 15.6 cm |
| 机械臂最低点离桌面 | 7.8 cm |
| 夹爪和腕部相机离自己前臂最近的距离 | 5.6 cm（程序不检查自碰撞，这是对这条轨迹单独量的） |
| 0.2 rad/s 下每条臂的运动时间 | 84 秒 |

轨迹不是手写的，由
[scripts/airbot/design_tabletop_poses.py](../scripts/airbot/design_tabletop_poses.py) 生成：
用机器人模型和实测的腕部相机安装位置，对每个候选视角求关节角，只保留两条臂都能到达、
离桌面够高、能看到板子的视角，从中挑出姿态变化最大的 21 个，再排成运动距离最短的顺序。
换了相机支架、两臂间距变化较大、或者想改对准点时，重新生成：

```bash
pixi run python scripts/airbot/design_tabletop_poses.py \
  --station airbot-bench --config-root stations \
  --calibration bringup-reports/calibration/20261129-tabletop
```

## 用的方法

1. 每条臂的腕部相机做手眼标定（AX=XB），用 OpenCV 的 `calibrateHandEye`。
   Tsai、Park、Horaud、Andreff、Daniilidis 五种解法都算，选残差最小的一种；
   五种的结果都保存在 `tabletop.json` 的 `all_methods` 里，可以互相对照。
2. 手眼解出来之后，每个位姿都能算出"板子在这条臂坐标系里的位置"，所有位姿取平均。
3. 两条臂看的是同一块板，两边一比就得到右臂底座相对左臂的位置。
4. top 相机看板子一次（PnP，15 帧取平均），接上第 2 步的结果，得到它在世界坐标系里的位姿。

相机内参用 RealSense 的出厂值，不标定。角点少于 12 个的画面不用：
几个角点排成一行时算出来的板子位姿会差得很远，一张这样的图就会带偏整个求解。

## 后续改进：AX=ZB 和联合优化（还没有实现）

现在的求解是"分步闭式解，再串联"：每一步的误差直接传给下一步，没有哪一步回头修正前面的误差。
有两项改进可以做，都**不需要重新采集数据**，可以直接在保存下来的数据上离线比较。

**AX=ZB（`cv2.calibrateRobotWorldHandEye`，Shah 和 Li 两种解法）**

- 现在：先解出"相机 → 第 6 轴"（X），再对各个位姿取平均得到"板子 → 底座"（Z）。
- AX=ZB 把 X 和 Z **同时解出来**，正好对应"板子固定不动"这个设置。
- 做法：在 `core.py` 的 `solve_hand_eye` 里把这两种解法加进候选，和现有五种一起比残差。
  本仓库用的 OpenCV 4.11 里有这个函数。
- 工作量小，输入数据和现在完全一样（`samples.json`）。

**联合优化（以重投影误差为目标的整体平差）**

- 把所有未知量放进同一个优化问题：左、右腕部相机的安装位姿，板子的位姿，右臂底座，
  top 相机，一共 5 个位姿、30 个参数。
- 目标：让**所有图像里所有角点**的重投影误差（像素）最小。用上面闭式解的结果做初值，
  用 `scipy.optimize.least_squares` 求解，加鲁棒损失（Huber）压低坏帧的影响。
- 需要的数据：每张图里每个角点的像素坐标和编号。现在 `samples.json` 只存了每张图算出来的
  板子位姿，没有存角点；但每个位姿的原图都保存了（`left-XX.png` 等），可以离线重新检测。
- 可选的扩展：把每条臂 6 个关节的零位偏差也放进去一起优化。这针对的是系统误差
  （比如现在桌面在左臂看来倾斜 1.08°），是闭式解完全处理不了的部分。
- 怎么判断有没有变好：不能只看拟合误差。留出一部分位姿不参与求解，看它们的重投影误差；
  再看左右两条臂各自推出的板子位置差多少。

方法的出处和参考文献见 `camera-cookbook/recipes/bimanual-charuco-calibration.md`
的"方法对比与评估"一节。

## 精度和已知限制

2026-11-29 用旧的 15 点轨迹在真机上完整跑过一次。**现在的 21 点固定轨迹和双臂同时运动
还没有在真机上跑过**，只在模型里检查过、在仿真里测试过。

- **旧轨迹的重复性**（用那一次的数据做重采样估计，只反映随机误差）：top 相机位置 95% 在
  7 mm 以内、朝向 1.3° 以内；右臂底座位置 95% 在 11 mm 以内。
- **新旧轨迹对比**（仿真，加入和真机残差相当的噪声，各 150 次）：top 相机位置误差的
  95% 分位从 4.1 mm 降到 2.8 mm，朝向从 0.56° 降到 0.30°，右臂底座从 7.7 mm 降到 3.5 mm。
  仿真只包含随机误差，真机上的数值会更大，要看的是新轨迹大约好一倍这个比例。
- **系统误差没有量化**：结果依赖机器人模型和关节零位。桌面在左臂看来倾斜 1.08°，
  说明左臂底座安装或者机械臂受重力下垂带来了约 1° 的偏差，离板子越远影响越大。
- **安全检查的范围**：运动前在模型里检查整条轨迹，包括腕部相机。但**线缆、标定板、
  桌上其他物体都不在模型里**，也不检查机械臂和自己相撞（这条固定轨迹单独量过，见上表）。
  第一次在真机上跑新轨迹、以及第一次用 `--together`，请有人在旁边看着，手放在急停上。
- **双臂同时运动**时，另一条臂会出现在腕部相机的画面里，挡住板子的一部分，
  看到的角点会比单臂时少一些。
- **腕部相机的外参没有接入运行时**，目前只有 top 相机参与定位。
- **top 相机的深度不准**：D405 的工作距离是 7–50 cm，top 相机离桌面中央约 76 cm，
  实测深度偏近约 9 mm，噪声也大，定位出来的高度会偏高约 1 cm。
- **模型文件是共用的**：`apply-tabletop` 改的是仓库里的模型文件，所有 AIRBOT 配置
  共用它。同一份代码不能同时给两个几何不同的工作台用。
- **曝光**：标定程序会同时打开深度流，D405 的自动曝光才会工作。如果之前用
  `camera-cookbook` 的 `rs_tuner.py` 把曝光改成了手动，设置会保留到相机断电，
  标定前先确认自动曝光是开着的。

想进一步提高精度，按效果从大到小：板子换 2–3 个位置各标一次取平均；
实现上一节的 AX=ZB 和联合优化。
