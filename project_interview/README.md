# project_interview（PuzzleBot 面试实操区）

这里是 **简历项目深挖 + 伪代码 + 流程图** 的主战场。日常默写、纠偏沉淀优先用各条 `dig_session.ipynb`；长 md 只备份。

学习材料放在 **`study` 分支**，避免动 `main`。

| 路径 | 对应简历 | 要点 |
|---|---|---|
| `00_面试准备标准_L1-L4.md` | 总标准 | L1–L4、挖题顺序、错题总表 |
| `01_monocular_vo_pipeline/` | 第 1 条 | Zhang 标定、FAST+LK、E+RANSAC、跟丢重检 |
| `02_kitti_indoor_validation/` | 第 2 条 | KITTI 漂移/噪声、inlier、尺度歧义、室内难例 |
| `03_rgbd_capture_ros2_docker/` | 第 3 条 | Nano+D435i 采集、转 ROS 2 bag、Humble Docker + RTAB-Map |
| `04_rtabmap_maps_jetson_limits/` | 第 4 条 | 44/26 nodes 地图；2GB 无法 live SLAM → host 建图 |
| `答疑与扩展_02-03/` | 02+03 整理 | 对话答疑定稿 + LLM/VLM/VLA/具身扩展（回看用） |
| `每日语言抽问约定.md` | 中/英口述 | 学完后抽问→纠偏→重说；弱项清单 |

## 每个 ipynb 怎么用

1. 先读「标准口述 / 纠偏」  
2. 在「我的复述」用自己的话重写  
3. **先写 I/O 伪代码**（输入 / 输出 / 3～5 步），再补流程图  
4. 做 L3 自测  
5. 勾选次日复习  

## 伪代码硬规则

```text
输入: …（从上游谁来）
输出: …（交给下游谁）
步骤: 1…2…3…（3～5 步）
```

细则见 `00_面试准备标准_L1-L4.md` 第 5 节。方法见 `LEARNING_PLAYBOOK_可迁移.md`。
