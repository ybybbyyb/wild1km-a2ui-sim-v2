## Ashara 迈阿密道路重建

仅在处理 Argoverse 1 序列 `64724064`、迈阿密三路融合或对应 A2UI 场景时，先读 [重建与验收规范](docs/miami/SPEC.md)。[执行提示词](docs/miami/PROMPT.md) 可用于新任务。其他场景和日常前端改动不适用。

三路分别为 MVS、受 MVS 约束的 2DGS、对齐后的 Apple SHARP。核验每路运行、产物及融合贡献。LiDAR 投色和双目筛选不能单独证明三路融合。保留五分钟灰度场景 `ashara_drive`，将迈阿密单独接入。
