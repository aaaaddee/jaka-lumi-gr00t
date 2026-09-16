# 仓库维护说明

[返回首页](../README.md)

## 文件归属

- ROS 包保留 `core / hardware / interfaces / services / simulation` 分层；colcon 可递归发现这些包，无需把所有包移到同一级。
- 新接口放入 `interfaces`，业务编排放入 `core`，设备通信放入 `hardware`。与实验流程相关的脚本和参数应留在对应包中。
- 可复用运行说明放入 `docs/`；首页只保留项目定位、入口和必要限制。
- 数据、日志、缓存和本机环境由 `.gitignore` 排除；用于复现的少量配置应另存入包内 `config/`，不要只存在被忽略的数据目录中。
- `src/OrbbecSDK_ROS2` 按随附第三方源码管理，保留其 LICENSE / NOTICE；不是已配置好的 Git submodule。

## 本次整理

1. 重写 README，使目录、后端默认值、功能完成程度与源码一致。
2. 补充运行指南、忽略规则和编辑器基础格式约定。
3. 将定制 MoveIt launch 工具从根目录移入 `jaka_lumi_moveit_config` Python 模块，随 ROS 包安装，取消依赖手工替换系统文件的方式。
4. 将构建输出、编辑器配置和 Python 缓存从 Git 索引中移除，保留本地内容。
5. 修正 MoveIt `use_sim_time` 参数被硬编码覆盖的问题，默认系统时间，Isaac 模式显式启用仿真时间。
6. 保留原接口、学习与 VLA 笔记作为历史上下文；其中旧路径和实验参数以当前 README / 源码为准。

## Git 跟踪与历史

`.gitignore` 不会自动移除已经跟踪的文件。本次清理产生的大量 staged deletion 是**取消版本跟踪**，不表示磁盘上的构建产物被删除。提交前可查看：

```bash
git diff --cached --stat
git diff --stat
git status --short
```

历史提交仍可能包含编译产物或大文件，因此 `.git/` 体积不会因本次清理立即缩小。如果希望自己的新 GitHub 仓库只保留整理后的源码，可从审核后的文件快照建立新仓库；不要直接复制旧 `.git/`、数据目录或构建目录。本次未重写历史、未创建提交、未推送远端。

## 发布前尚需确认

- 自有代码采用什么许可证；不要把包内的 `TODO` 或第三方许可当作整仓库统一授权。
- JAKA SDK 二进制、机器人模型等资源是否允许公开再分发。
- 源码和历史笔记中的设备地址、序列号及现场信息是否适合公开。
- 第三方依赖、SDK 架构与所需 USD 资源是否齐全。

当前尚未形成全新机器上的完整集成验证。后续适合逐步补齐：本体 HTTP 地址参数化、包依赖声明、平台 SDK 配置、可复现的仿真环境与硬件联调记录。

## 本次验证范围

- 在独立临时构建目录成功构建 `jaka_lumi_description`、`jaka_lumi_moveit_config`、`jaka_lumi_agv_server`、`jaka_lumi_task_orchestrator`。
- 安装后的 `demo.launch.py --show-args` 可加载本地 Python 模块并列出启动参数。
- 在独立 ROS domain 中执行首页 AGV mock 导航与 `station_demo` dry-run，两者均返回 `SUCCEEDED`。
- 检查了修改的 Python 语法、包 XML、新增文档本地链接。
- 未运行真机动作、RViz GUI、Isaac Sim 或 VLA 完整采集/推理流程。
