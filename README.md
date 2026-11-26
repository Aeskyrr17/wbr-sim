# WBR 控制器仿真

使用 MuJoCo 和 mjviser 运行轮腿机器人。机器人和默认 RMUC2027 赛场沿用 `wbr_rl_sim` 的资源，碰撞过滤保留 MJCF 的设置。物理步长、重力、积分器和求解器选项以场景 MJCF 为准；平地模式使用机器人 MJCF 的选项，未指定时使用 MuJoCo 默认值。场景装配、MuJoCo 步进、控制器和控制线程均为 C++；Python 只负责 mjviser 浏览器界面和命令传递。

## 构建

需要 C++17 编译器、CMake、Ninja、Python 和 `requirements.txt` 中的依赖。本机可直接使用 Micromamba 的 `wbr` 环境；以下示例在 Windows PowerShell、MinGW 和 Ninja 下运行：

```powershell
micromamba activate D:\Apps\micromamba\envs\wbr
# 如果之前设置过指向 Python 3.14 依赖的 PYTHONPATH，在当前终端清除它
Remove-Item Env:PYTHONPATH -ErrorAction SilentlyContinue
# 环境中缺少依赖时才需要执行：python -m pip install -r requirements.txt
$wbrMujoco = python -c "from pathlib import Path; import mujoco; print(Path(mujoco.__file__).parent.as_posix())"
cmake -S . -B build/cmake -G Ninja -DCMAKE_BUILD_TYPE=Release "-DMUJOCO_ROOT=$wbrMujoco"
cmake --build build/cmake
```

Python 环境中的 MuJoCo 必须与 C++ 构建使用的版本一致。CMake 默认从当前 Python 环境定位 MuJoCo，已有构建目录会缓存路径；切换环境时使用上面的 `MUJOCO_ROOT` 显式更新缓存。Windows 的 Python wheel 没有 MSVC 导入库；使用 MSVC 时需提供包含相应导入库的 MuJoCo SDK。重新打开终端后需要再次激活 `wbr` 环境。

## 运行

```powershell
# 默认 RMUC2027 场地，打开输出的 http://127.0.0.1:8080
python -m sim.run

# 平地；适合先检查控制效果
python -m sim.run --flat

# 查看从 MJCF 读取的物理参数
./build/cmake/wbr_headless.exe --flat --model-info

# 纯 C++ 无界面仿真；当前 MJCF 的 5000 步是 10 秒
./build/cmake/wbr_headless.exe --flat --steps 5000 --require-balance

# 0.1 rad 初始俯仰，或运行固件原始起身流程
./build/cmake/wbr_headless.exe --flat --steps 5000 --pitch 0.1 --require-balance
./build/cmake/wbr_headless.exe --flat --steps 5000 --firmware-start

# 平地小陀螺：默认正向 8 rad/s，负值为反向
./build/cmake/wbr_headless.exe --flat --steps 2500 --spin --require-balance
./build/cmake/wbr_headless.exe --flat --steps 2500 --spin --yaw -8 --require-balance

ctest --test-dir build/cmake --output-on-failure

# 浏览器键盘、跳跃和小陀螺开关的端到端检查
python tests/test_controls_browser.py
```

GUI 和无界面程序支持 `--robot`、`--arena`、`--flat`、`--spawn X Y Z`、`--steps`、`--pitch` 和 `--firmware-start`。浏览器还支持 `--host`、`--port`、`--frame-rate-hz`、`--spin-rate` 和 `--library`；无界面程序支持 `--velocity`（m/s）、`--yaw`（rad/s）、`--leg-length`（m）、`--spin` 和 `--model-info`。不带 `--flat` 时默认赛场较大，首次加载需要更长时间。通过 `--host 0.0.0.0` 监听其他地址时，能够访问端口的客户端可以操作机器人。

浏览器里可用滑块控制速度、转向和腿长，也可用 W/S 前后、A/D 转向、Q/E/F 切换腿长、V 切换旋转、空格跳跃、C 上坡模式、X 停止、P 暂停、R 复位、Enter 切换电机。键盘释放、失焦、连接断开或心跳超时会清除键盘运动指令。上坡和飞行按钮接入了固件状态机，尚未针对当前模型完成性能标定。

按 V 或勾选 `Spin mode` 后，小陀螺会持续旋转；再按 V、取消勾选、按 X 或点击 `Stop motion` 退出。`Spin rate (rad/s)` 控制旋转速度和方向，默认 +8，负值反向，设为 0 则不旋转；也可以用 `python -m sim.run --flat --spin-rate -8` 设置初值。小陀螺目标独立于普通的 `Yaw` 转向滑块，启停时按加速度限制逐渐改变角速度。无界面程序中 `--spin` 默认使用 +8 rad/s，显式传入 `--yaw` 可更改目标。实际角速度受模型的摩擦和电机力矩限制。

空格或 `Jump` 按钮触发跳跃：状态先显示 `PREPARE`，待两轮接地、车身和腿长合适后进入 `JUMP`。状态中的 `wheels=--` 表示两轮均未与环境接触，`wheels=LR` 表示两轮接地。小陀螺中触发跳跃时会先减速，落地后若旋转开关仍开启则恢复旋转；X 或 `Stop motion` 可以取消尚未起跳的请求。

## 控制器移植与模型差异

`src/wbr_control/controller` 保存控制器、状态机及里程计，`src/wbr_control/utils` 保存数学、PID 和斜坡工具；两者分别使用 `include` 和 `src` 目录。从 `wbr_2026` 移植的嵌入式数学函数替换为 `<cmath>`，不再依赖 STM32、CMSIS 或原固件目录。`control_thread` 是独立 C++ 线程，每个物理步同步提交一次反馈并等待对应输出。输入和输出的电机正方向在 `src/simulation.cpp` 转换；里程计使用模型的 IMU 和轮速，姿态使用 MuJoCo 的理想姿态。UI 命令直接以速度、角速度和腿长输入，不包含实机遥控器和云台跟随的信号处理。

mjviser 是 Python 库，因此浏览器界面需要 Python 运行时。目前由 `sim/run.py` 调用 C++ 动态库推进仿真；C++ 也可以通过启动 Python 子进程、嵌入 Python 或进程间通信来调度 mjviser。

控制器从编译后的 MJCF 读取连杆尺寸、关节参考位置和方向、轮碰撞网格半径、轮和受支撑部分的质量、重力、物理步长及电机的齿比与控制/力矩限制。弹簧补偿使用 MJCF 的安装点和固定的 **430 N**；仿真中弹簧本身仍按 MJCF 的执行器定义产生力。静态支撑前馈采用“非轮质量 × 重力 ÷ 2”的近似。腿长范围和默认值分别来自 `compressed_15cm`、`home`、`extended_35cm` 关键帧，而非关键帧名称中的数值。当前模型对应约 0.1425–0.3468 m、初始约 0.2323 m，轮半径约 0.058 m。

MJCF 没有定义 LQR 增益、腿长 PID 或状态机阈值，它们仍使用 2026 固件参数；LQR 拟合腿长仍限制在其固件设定的 0.16–0.35 m 范围。跳跃保留固件的伸腿力和 LQR，并增加基于 MJCF 腿长范围的起跳准备；仿真利用轮地接触判断腾空和落地，落地后暂时保持安全腿长再恢复指令。改变模型质量或几何后，这些增益不一定仍然合适。云台由简单的仿真 PD 保持。默认以模型直立的 home 关键帧直接进入 NORMAL；`--firmware-start` 则从原始 RELAX 状态进入完整起身流程。

模型参数提取目前要求现有机器人命名、共面的 Y 轴铰链、现有身体层级，以及每侧由两个指定 site 直连的气弹簧腱；不支持额外的被动腱弹簧或腱级力限制。不符合这些假设时会报错，避免静默使用不匹配的参数。轮半径对碰撞网格取相对轮轴的最大径向距离。

机器人 MJCF 通过 `<contact><exclude>` 排除了腿部并联连杆间重叠网格的内部自碰撞，环境碰撞检测保持不变；`nonwheel_contact_steps` 只统计非轮部与外部环境的接触。现有增益还不能保证速度和位置精度：一次平地测试中，0.3 m/s 指令运行 5 秒后估计速度约为 0.59 m/s；静止姿态也会产生明显位置偏移。复杂地形中的跳跃、重新起身等动作仍需重新验证和标定。
