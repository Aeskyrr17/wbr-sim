# wbr_control

WBR 的唯一控制器工程。控制器源码位于本项目的 `src/controller/`，
`wbr_control` executable 通过
`robot_sdk::low_state`、`robot_sdk::keyboard_state` 和
`robot_sdk::low_command` 与设备交互；MuJoCo/eCAL 只出现在 transport
adapter，不进入控制算法接口。

控制器只依赖 `robot_sdk`；MuJoCo 工程不参与控制器构建。桌面运行时使用
SDK 的 eCAL transport，嵌入式运行时替换为嵌入式 backend。

目录职责：

```text
include/wbr_control/         控制器全部公开头文件
include/wbr_control/controller/ WBR 控制算法接口
src/controller/              WBR 控制算法实现
src/app/                     进程入口和生命周期
src/config/                  控制参数解析
src/control/                 SDK 状态到 WBR 控制算法的执行桥接
src/input/                   原始键盘到 WBR 输入的映射
src/transport/               SDK 桌面通信 transport
config/robots/               控制器自己的配置
```

构建后直接运行：

```bash
./build/wbr_control -c config/robots/wbr.yaml
```

启动后会在本地 `2000` 到 `2010` 端口中选择一个端口启动实时观测页面，终端会打印实际地址：

```text
visualizer: http://localhost:2000
```

浏览器打开该地址即可查看姿态、命令/里程计、腿部几何、气弹簧/接触力、虚拟力矩和电机力矩曲线。
