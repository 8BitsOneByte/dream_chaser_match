# STM32F407VE 比赛固件

**使用 Keil MDK5 打开完整工程**。在 GitHub 点 **Code → Download ZIP**，解压整个仓库，打开 [firmware/sources.uvprojx](firmware/sources.uvprojx)，选择 `MalusPi_Integrated` 并执行 **Rebuild**。工程使用 Arm Compiler 5、STM32F407VETx 和 Keil STM32F4xx_DFP 2.17.1。头文件目录、轨迹源文件和 MDK 启动汇编已列入工程。请保留仓库根目录的 [main.c](main.c)，工程内的 `firmware/Core/Src/main.c` 引用它。

**沿用自己的 Keil 工程**。下载本仓库的 [Core.zip](Core.zip)，解压后可直接在 `Core/Inc` 找到头文件，在 `Core/Src` 找到完整的 `main.c` 和配套源文件。此包适用于已有 STM32F407VE HAL 驱动和 MDK 启动文件的工程。

1. 在工程副本中用压缩包的 `Core` 替换原应用目录，保留原来的 `Drivers` 和 MDK 启动文件。
2. 在 **Options for Target → C/C++ → Include Paths** 中加入解压后的 `Core/Inc`。若工程文件在 `MDK-ARM/`，填 `../Core/Inc`。保留 HAL 和 CMSIS 的头文件路径。
3. 在工程文件组中编译包内 `Core/Src` 的全部 `.c`，每个文件只添加一次。旧项目中单独列出的 `app.c`、`app_serial.c`、`arm_servo.c`、`servo_pi.c` 和备用 `main.c` 应从编译列表中移除。执行 **Rebuild**。

轨迹接口在 [trajectory.h](firmware/Core/Inc/trajectory.h)，实现在 [trajectory.c](firmware/Core/Src/trajectory.c)。若链接时报 `Undefined symbol Trajectory_...`，检查 `trajectory.c` 是否加入当前 target。[连续走线串口协议](firmware/trajectory_protocol.md)

在 Linux 上可从仓库根目录执行 `python3 firmware/build.py` 进行 Arm GNU 交叉编译。更新固件源文件后，运行 `python3 firmware/package_core.py` 重新生成供队友下载的 `Core.zip`。需要对照电控组最初上传的拆分版本时，可查看[历史 Core.zip](https://github.com/8BitsOneByte/dream_chaser_match/blob/8aa037d5d41a100ded509709d033290ea33987ca/Core.zip)。
