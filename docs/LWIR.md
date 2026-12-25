# 热红外只读接口

在左侧「实时传感器流接入」填写桥接地址并连接。默认不连接设备。相机可独立推送下列 JSON，也可将同样的 `lwir` 对象放进 `hercules_cosysairsim_v1` 的 `sensors.lwir`。

```json
{
  "schema": "lwir_frame_v1",
  "hardware_output_enabled": false,
  "frame_id": 12,
  "lwir": {
    "timestamp_ns": 500000000,
    "width": 640,
    "height": 512,
    "encoding": "png16",
    "min_temp_c": 8.5,
    "max_temp_c": 37.2,
    "uri": "camera://thermal/12"
  }
}
```

- 独立包无需位姿、点云或 GNSS。它只更新帧信息，不切换定位源，不暂停导航。同步帧沿用原有时间同步检查，默认允许 50 ms 偏差。
- 帧号是非负整数。时间单位为纳秒，宽高为正整数，温度范围由发送端提供，单位为摄氏度。编码支持 `png16`、`float32`、`png`、`jpeg`、`ktx2` 和 `url`。仅 `url` 编码要求提供 `uri`。
- 用 `engine.liveClient.getLatestLwirFrame()` 获取最近有效帧的只读元数据和可选图像引用。断开后返回 `null`。前端不自动访问该引用、不解码像素、不下发控制命令。
- 右侧「热红外 LWIR」显示最近帧信息。左侧「注入单帧自检」使用本地同步回放包，会切入自检模式。视口的模拟热成像着色与接收机数据相互独立。
