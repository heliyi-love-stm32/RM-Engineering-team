# 河南科技大学鼎行双创战队电控组基础开发库

本项目为河南科技大学鼎行双创战队电控组基础开发库，用于开发达妙动力MC02开发板。
更多代码内容参看[代码文档(html)](doc/html/index.html)

## 27 重装底盘专用分支

本分支启动四个应用任务。Chassis 负责麦轮行驶、手动上岛和下岛支撑，Remoter 接收 DBUS，IMU_TempCtrl 使用板载 BMI088 解算航向，IMU_Task 读取外置 IMU 的俯仰反馈。遥控失联或右拨杆后挡时，四轮与履带输出零电流，双腿输出零力矩。停止挡不能保持承重。

详见[底盘模块说明](source/task/Chassis_Task/chassis.md)、[行驶参数](source/task/Chassis_Task/chassis_config.h)和[上岛参数](source/task/Chassis_Task/rising_config.h)。

### 可视化 Workbench

克隆仓库后，用浏览器打开 [workbench/index.html](workbench/index.html)，也可[下载离线 ZIP](workbench/chassis-workbench.zip) 解压后打开。工作台支持控制流程、四轮解算、拨杆与保护、CAN 映射、双 IMU、历史行驶回放和上下岛操作流程。回放使用历史采样，页面不连接或控制单片机。下岛支撑采用固定目标角，支点与收腿时机需实车确认。

在完整仓库内可跳转 VS Code 查看源码。更新源码后运行 `python workbench/build.py` 或双击 `workbench/update.cmd` 重新生成页面和压缩包。可传入与 [replay.csv](workbench/replay.csv) 同列名的 CSV 替换回放。控制逻辑变化后需同步核对流程说明和模拟公式。

CMakeLists.txt 显式列出启用的任务源文件。裁判系统、看门狗和独立调试任务暂时停用。旧看门狗、裁判键盘和 UI 仍依赖已移除的底盘接口，重新启用前需适配当前轮组控制接口。engineer_documents 下的整机方案仅供历史参考。

## 系统配置
主要系统配置参数参见[[config.h](source/config.h)]

## 模块文档

### BSP层 (硬件抽象层)

- [蜂鸣器部分](source/bsp/buzzer/buzzer_bsp.md)
- [CAN通讯部分](source/bsp/can/can_api.md)
- [DWT部分](source/bsp/dwt/dwt_bsp.md)
- [UART通讯部分](source/bsp/uart/uart_api.md)
- [BMI088 IMU部分](source/bsp/BMI088/BMI088.md)
- [CRC模块](source/bsp/crc/CRC模块说明.md)
- [键盘模块](source/bsp/keyboard/键盘模块说明.md)

### 模块层

#### 计算机模块
- [计算机系统](source/module/computer/computer_sys.md)

#### 控制模块
- [控制系统](source/module/control/control_module.md)
- [电源控制](source/module/control/PowerControl/PowerControl.md)

#### 其他模块
- [IMU模块](source/module/IMU/IMU_module.md)
- [大疆电机控制](source/module/motor/motor_Dji/motor_DJI.md)
- [达妙电机控制](source/module/motor/motor_DM/motor_DM.md)
- [滤波器](source/module/filter/filter_module.md)
- [裁判系统](source/module/refereeSys/refereeSys_module.md)
- [超级电容](source/module/superCap/XidiNewise/super_str.md)

## 有关代码规范

见[代码规范](code_style.md)