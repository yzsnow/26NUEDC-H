# 26NUEDC-H 车载平衡滚球数字孪生台

为开源仓库 [yzsnow/26NUEDC-H](https://github.com/yzsnow/26NUEDC-H)（2026 全国大学生电子设计竞赛 H 题黑龙江省一等奖）构建的 **1:1 实时物理数字孪生 + 可视化 PID / 惯性前馈调参台**。

零外部依赖、纯离线运行，直接双击 `index.html` 即可打开，也可直接放进 [yzsnow.github.io](https://github.com/yzsnow/yzsnow.github.io) 的 `public/lab/26nuedc-h.html` 嵌入博客文章。

## 复刻内容

| 模块 | 对应源码 | 复刻能力 |
| --- | --- | --- |
| 滚动球力学与观测器 | `maixcam2/带前馈通信/_sim_task3.py`、`ball_position.py` | 5/7 滚动惯量、连杆比、机械零偏、静摩擦死区（含 WD-40 预设）、25fps/噪声/掉帧/离群、`AdaptiveAlphaBetaFilter` |
| 三级级联稳球控制器 | `maixcam2/带前馈通信/cascade.py` | 位置外环 + 制动限速、高速差分球速、加速度超前阻尼、75% 软限位与卡球监测、单环 PD 静差对比 |
| TASK3 双段开环与自标定 | `maixcam2/带前馈通信/task3_ctrl.py`、`task3_config.py` | 32 帧配平滑窗、`0.5°` 收缩死区、反对称梯形闭式解、中位取样重算第二段、`OL move1/move2` 一键采纳 |
| 50Hz 惯性前馈协议 | `maixcam2/带前馈通信/inertia_feedforward.py` | 32 字节小端序 `A5 5A` 帧、真实 CRC16-Modbus（`0xA001`）、静止零偏学习、超时平滑释出 |
| 底盘与 5832mm 跑道 | `m0g3507小车底盘/App/vehicle_config.h` | T4 `1500mm` 五次 S 曲线加减速与软停、T5/6 `5832mm` 环形跑道 30s 稳球循迹、8 路灰度 `A` 点横线停车 |

## 文件结构

- `engine.js` — 物理仿真、控制器、UART1 协议与无头基准实验内核（纯 ES Module）
- `app_ui.js` — 交互画布渲染器与现代无障碍 UI 组件
- `test_engine.mjs` — 8 项回归单元测试（验证符号、CRC16、TASK3、前馈收益、`SAFE_LOST`）
- `build.mjs` — 零依赖单文件打包脚本
- `index.html` — 打包完成的离线单文件网页版（内置明/暗主题切换）

## 常用命令

```bash
node test_engine.mjs   # 运行 8 项物理与控制内核验证
node build.mjs         # 重新构建 index.html 与 dist/artifact_preview.html
```

## 嵌入博客（`yzsnow.github.io`）

将 `index.html` 复制到 `public/lab/26nuedc-h.html`，然后在 `src/content/posts/26nuedc-h.md` 中加入链接或 `<iframe>` 即可：

```html
<iframe src="/lab/26nuedc-h.html" style="width:100%;height:920px;border:0;border-radius:14px;" loading="lazy"></iframe>
```
