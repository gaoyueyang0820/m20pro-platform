# 2026-12-16 平台修复与复核

本批针对停车、连接、定位、巡检和界面问题，保留现有 Python、静态网页、原厂导航、GOS 与 NOS 代理。文中编号对应本次工作区审查的 30 组问题。

**上线边界**　以下结论属于代码与离线验证。新版服务尚未部署到机器人。电脑端修改不能替代设备控制器、实体急停和现场监督。原厂导航默认由电脑请求停车，完全断联时无法保证送达。已配置的新 NOS 才可明确选择「NOS 驻机停车」。详细行为见[断联策略](disconnected-navigation.md)。

## 应先验证的控制行为

| 编号 | 修复后的行为 | 复核入口 |
| --- | --- | --- |
| 01 | 动作截止时四轮目标速度归零，继续续约也不延长动作。腿部只在会话有效期内保持目标。演示同步采用单调时钟 | [关节桥](../tests/test_joint_bridge_runtime.py)、[演示及会话](../tests/test_review_execution.py) |
| 02 | 取消成功只记录回执。原厂任务等待请求之后的导航空闲和实际静止速度。超时显示等待确认，不写完成历史 | [反馈与时序](../tests/test_review_execution.py)、[界面](../tests/test_navigation_status.cjs) |
| 03 | 电脑请求停车、NOS 驻机停车、GOS 机载停车有不同的能力、提示和启动条件。旧服务不自动降级 | [策略](../tests/test_navigation_disconnect.py)、[能力与冲突](../tests/test_disconnect_policy_ui.cjs) |
| 04 | 地图优化请求不再持有状态锁等待网络操作。换机取消旧队列，迟到回包不能写入新连接 | [并发回归](../tests/test_map_grid_safety.py) |

## 地图、导航与任务

| 编号 | 修复后的行为 | 复核入口 |
| --- | --- | --- |
| 05 | SDK 状态在写入时重新核对端点、链路、代次和会话 | [换机与延迟响应](../tests/test_review_execution.py) |
| 06 | 拒绝关节和 IMU 旧帧，停止、超时和重连会清除抬腿起点 | [关节时序](../tests/test_joint_bridge_runtime.py)、[执行流程](../tests/test_review_execution.py) |
| 07 | 栅格参数按完整标量解析，支持科学计数法，阈值异常直接拒绝 | [逐格一致性](../tests/test_map_grid_safety.py) |
| 08 | 缺图、超限与解析失败在启用前拦截，切换时再次核验版本。切换后同步异常单独报告 | [地图启用](../tests/test_map_activation_localization.py)、[同步](../tests/test_map_management_hub.py) |
| 09 | 按图名、栅格、文件内容和坐标系绑定路线。当前活动图与缓存不符时不得沿用旧目标 | [身份核验](../tests/test_map_grid_safety.py)、[恢复校验](../tests/test_review_execution.py) |
| 10 | 精细障碍边界必须与传感器格对应，错配时按原占用格保守处理 | [局部几何](../tests/test_obstacle_geometry.py) |
| 11 | 保留逐点请求、规划、实测与偏移。作业点不允许规划平移，停稳后重新核对位置和朝向 | [作业点](../tests/test_waypoint_evidence.py) |
| 12 | 原厂单点继续时使用当前位置，保留原目标。取消后的迟到结果不得重启 | [暂停和恢复](../tests/test_review_execution.py)、[撤销](../tests/test_navigation_intent_runtime.py) |
| 13 | 观察是否接近目标、改善朝向或走入新区域。循环往返不刷新进展，单航点有独立时限 | [进展监测](../m20/native_feedback.py)、[合成测试](../tests/test_review_execution.py) |
| 14 | 仅接受新鲜、目标匹配、时间有效的业务结果。较新的运行或暂停状态压过陈旧完成包 | [原厂回包](../tests/test_navigation_lifecycle.py) |
| 15 | NOS 分开记录回执和停车事实。失去回执可重新核对，有限重试只针对所属任务。进程重启丢弃旧连接回执 | [驻机时序](../tests/test_navigation_disconnect.py) |
| 16 | 到点统计失败保留当前点，显式重试成功后才推进，晚到结果不能重复记账 | [首点、终点与超时](../tests/test_review_execution.py) |

## 操作、识别与交付

| 编号 | 修复后的行为 | 复核入口 |
| --- | --- | --- |
| 17 | 预览、保存和执行使用同一航点朝向。自动为 null，指定零度为数字 0 | [路线操作](../tests/test_navigation_ui.cjs) |
| 18 | 同标签页切换保留名称、执行器、暂停、采集与全部点位。连接或地图版本改变时重新核对。运行、暂停和等待停车期间，行程摘要取自当前任务，编辑草稿不会改变任务提示 | [浏览器回归](../tests/ui/drive_console.cjs) |
| 19 | 失效状态和急停不再显示就绪，迟到速度请求按客户端序号拒绝。软急停提供明确的站立入口，硬急停只提示现场核对。概览复用已加载的三维模型，换机后仍核对状态有效期 | [浏览器回归](../tests/ui/drive_console.cjs)、[顺序测试](../tests/test_review_execution.py) |
| 20 | 识别、选人、跟随与统计核对同一帧的单调时钟、来源和代次 | [感知时钟](../tests/test_vision_freshness.py) |
| 21 | 独立索引保留取消、失败和重启后的采集记录。首条记录落盘并发查询不会被误判为文件丢失 | [采集索引](../tests/test_collection_index.py) |
| 22 | 驻机任务保留过渡点类型，普通过渡点不会因任务点暂停选项而意外停靠。采集仍需停稳 | [驻机规格](../tests/test_navigation_disconnect.py)、[GOS](../tests/test_waypoint_evidence.py) |
| 23 | 预览允许容错，识别按解码诊断、帧序和关键帧恢复判定可用性。没有逐帧质量证据时不用于感知 | [合成 HEVC 与损坏样本](../tests/test_ffmpeg_capture.py) |
| 24 | 断联选项有冲突时阻止保存和执行，提供明确的修改动作，不提交隐藏旧值。旧路线列表与编辑、执行使用同一套策略规则 | [策略 UI](../tests/test_disconnect_policy_ui.cjs) |
| 25 | 更新旧路线保留未提供的选项，地图上边界与右边界按半开区间处理 | [保存与边界](../tests/test_review_execution.py) |
| 26 | Windows 非便携和便携演示都使用独立目录和默认端口。训练产物跟随工作区 | [平台模拟与启动器](../tests/test_training_runtime.py) |
| 27 | 训练线程和进程创建失败释放执行槽，记录终态。中断重开只恢复记录 | [训练生命周期](../tests/test_training_runtime.py) |
| 28 | 窄屏地图管理改单列，地图工具与选点区分开，模块标签在小屏完整呈现，修复表单标签和过小文字。模型与点云移出视口后暂停绘制，滚回时更新。浅色点云的标题、操作提示和按钮保持可读 | [实际 DOM](../tests/ui/drive_console.cjs) |
| 29 | 严格回放识别两种旧格式，分别处理证据缺失、损坏与哈希变化。便携检查包含视频参数与新增回归 | [证据适配](../tests/test_offline_evidence.py)、[验证层级](verification.md) |
| 30 | 同步交付 [Wi-Fi 状态模块](../m20/drive_network.py)、[就绪检查](../platform_web/readiness.js)、[概览提示](../platform_web/next_step.js) 及本批新增模块与测试。源码包保留 4 个 macOS 启动器的执行权限，按清单收录配置、模型和媒体样本 | [打包入口](../tools/build_delivery.py)、[交付测试](../tests/test_delivery_boundary.py)、[UI 加载顺序](../platform_web/index.html) |

## 验证口径

- macOS arm64 平台环境使用 Python 3.9.6、NumPy 1.26.4、OpenCV 4.11.0 和 Node 22。便携组在临时目录重建原生感知库，运行 989 个 Python 方法和 216 个 Node 用例。另用 Python 3.12.14、NumPy 2.2.6、OpenCV 4.11.0.86 的独立环境完整复跑同一组，两次都通过。
- 严格组通过系统禁网沙箱核验 7 份来源，执行 390 个 Python 方法、82 个 JS 用例与 6 项回放检查。未写入新基线。便携与严格用例有重叠。
- 补测覆盖公开样图、合成视频、工作区生命周期和回环服务。11 个 HTTP / UDP 测试仅允许本机地址，测试进程将 UDP 临时绑定收窄到回环。全部 Python 方法按 ID 去重后，1,197 项通过，2 个 Windows OpenSSH 专用方法在 Mac 跳过。
- Chromium 在 12 个页面和 6 种窗口尺寸上检查布局，另有 19 组拦截请求与合成状态场景。独立演示后端另测实际保存、执行、暂停、恢复、结束和刷新，确认两个航点、终点 90° 和一条历史。概览另测 6 轮模拟急停切换和状态过期，未放宽 2 秒时限。另测三维模型和点云的 10 项交互，以及 3 轮平台状态中断、恢复和窗口缩窄后的页签切换。
- 全局规划复核 5 张合成图和 1 张本地录制栅格，路径均通过机身采样。局部运动学的转弯、门洞、绕墙、新障碍和倒退五种场景均到达，未检测到碰撞。连续探索模拟覆盖率为 98.11%。这些实验不替代原厂规划、复杂地面或实机制动测试。

## 部署与回退

各组件须按任务范围更新。NOS 负责地图核验与驻机停车，GOS 负责机载轨迹和作业，SDK 代理负责独立关节时限及反馈，工作站代理负责训练任务生命周期。电脑端更新不会自动改变机器人服务。需要启用地图或使用新驻机策略时，先通过能力查询确认服务版本。旧服务上的原厂普通路径仍须明确其电脑断联边界。

本次未连接机器人、运行现场相机、部署代理、切换真机地图或执行 GPU 训练。现有地图、采样记录、校准和服务配置保留。恢复旧代码时应保留新产生的采集与工作区数据，不能把旧程序对新字段的忽略当作已确认兼容。
