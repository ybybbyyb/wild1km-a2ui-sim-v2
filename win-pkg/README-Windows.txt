WildIsaac x TRON1B - A2UI Terminal v2 (Windows x64 Portable)
============================================================

一、快速启动
1. 请先将整个压缩包完整解压到一个本地目录（不要在压缩包内直接双击）。
2. 双击运行 A2UI-Terminal.exe，即可打开独立桌面端窗口。
   - 程序内置本地零依赖服务（默认监听 http://127.0.0.1:5174，若端口被占用会自动切换空闲端口）。
   - 关闭所有窗口后，内置本地服务会自动退出，不会残留后台进程。
   - 无需额外安装 Node.js 或其他运行环境。

二、配置大模型 API Key（用于 RSI LLM 演化）
方式 A（推荐）：直接在右侧面板中填入会话级 API Key，或切换为离线 Mock 演练模式。
方式 B：在与 A2UI-Terminal.exe 同级目录新建一个名为 .env 的文本文件，写入例如：
  GEMINI_API_KEY=你的密钥
  OPENAI_API_KEY=你的密钥
保存后重新打开 A2UI-Terminal.exe 即可自动读取。

三、局域网共享访问（可选）
在命令行执行：
  start-a2ui.bat --lan
或指定端口：
  start-a2ui.bat --lan 5174
启动后会监听 0.0.0.0，同局域网其他设备可通过 http://<本机IP>:5174 访问（需在 Windows 防火墙放行对应端口）。

四、常用快捷键
- F5 / Ctrl+R：刷新页面
- F12 / Ctrl+Shift+I：打开/关闭开发者工具（DevTools）

五、注意事项
- 如弹出 Windows Defender SmartScreen 提示，因未进行商业代码签名，可点击“更多信息” -> “仍要运行”。
- 请勿单独移动 A2UI-Terminal.exe，必须保留整个解压后的文件夹及 resources 目录。
