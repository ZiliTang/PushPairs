# PushPairs · 同一个局面，换一个目标

[English](README.md) · [下载交互回放](https://github.com/ZiliTang/PushPairs/raw/refs/heads/main/docs/index.html?download=1) · [评分与策略接口](docs/protocol.md) · [逐局结果](results/reference.csv)

机器人只能推，不能抓。两边开局完全相同，虚线框指定的交付位置不同。三件物体在窄道里没法互相超越，机器人得先把整列推出去，在外面分开暂存，再从最深处开始装回去。看看它左右两次先送回哪一件。

![同一局面两次换序](docs/shuffle.gif)

**PushPairs** 是一个二维刚体推动基准。九组任务共 1,596 对、3,192 局，对应 1,436 个不同的物理初态。每对测试只改目标。两次都完成，才算解决这一对。程序能看到完整的物理状态，也知道动力学参数。运行不需要显卡或大模型。

## 先看，再跑

下载 [docs/index.html](docs/index.html)，本地浏览器打开即可。七组回放支持拖动、调速和逐局切换，包含一组原版失败对照和一组未能完成的多物体任务。每一帧来自仿真记录，动画加速播放。

运行策略需要 Linux x86-64、Python 3.11、支持 C++17 的 g++ 和 GNU patch。在项目根目录执行以下命令。

```bash
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python build.py
python benchmark.py --suite reorder --id shuffle3-005 --save runs/example
python benchmark.py --verify runs/example/*.json
python gallery.py runs/example/*.json --out runs/replay.html
```

打开生成的 `runs/replay.html` 就能看本次运行。更换 Python 环境后需要重新编译。想接入自己的程序，可以从 [example.py](example.py) 开始。每局创建一次 `Policy()`，输入 `act(obs)`，返回二维期望速度。

```bash
python benchmark.py --suite basic --id open-000 --policy example.py
python benchmark.py --suite reorder --jobs 2 --out runs/reorder.csv
python benchmark.py --suite all --jobs 4 --out runs/all.csv
```

## Astra 自己开发了哪些办法？

GPT-6.3 Astra（high）经过三轮开发，写出了同一套跨任务求解程序。程序先根据几何关系寻找物体能通过的路线、朝向和机器人能站到的推位，再决定搬运次序。它在已知动力学下预演短距离推法，选出一段速度命令执行，之后依据新状态重新规划。Python 负责策略接口，C++17 负责规划和仿真试推。

![窄门转向](docs/slit.gif)

| 测试组 | 任务内容 | 两个目标都完成 | 逐局完成 |
|---|---|---:|---:|
| basic | 绕障、移开挡块、改变物体形状 | 299/300 | 599/600 |
| precision | 长条穿缝、精确入位、交换位置 | 239/240 | 478/480 |
| coordination | 排队、斜缝、交换 | 160/160 | 320/320 |
| layouts | 多次转弯和组合障碍 | 160/160 | 320/320 |
| polygons | 不规则多边形和自由布局 | 238/240 | 478/480 |
| passages | 通道让行 | 96/96 | 192/192 |
| reorder | 单行通道内换序 | 144/144 | 288/288 |
| mixed | 旁路、凹多边形、四件轮换 | 95/96 | 191/192 |
| blocked | 顺序正确但中间物体被挡住 | **80/160** | **160/320** |

以上是冻结的 Astra v8。每局策略限单核 10 秒 CPU 时间。程序会依据剩余计算预算调整试推次数，换机器复跑可能有差异。不同组的难度和构造方法不同，最后一组专门针对已发现的弱点。结果只适用于这里的全状态仿真，尚未与以往的机器人推动方法进行同条件比较。

## 顺序已经对了，为什么还要搬出来？

![左边原版超时，右边加了一条判断后重新摆放](docs/blocked.gif)

上图两边的目标相同。左边是作者原版。右边增加一条判断，如果通道内某件物体尚未到位，前后又都有物体挡住，就尝试原来的整列重搬流程。没有添加新的推动动作。

在 80 个新布局中，整列压紧的任务从 0/160 提高到 155/160，只推一端的任务仍为 160/160。这项[补充规则](astra/blocked.patch)与原作者程序分开计分。用下面两条命令可以对照。

```bash
python benchmark.py --suite blocked --id compress3-002 --policy astra
python benchmark.py --suite blocked --id compress3-002 --policy blocked
```

任务设计参考 PushingBots 和 Push Around，采用独立的单机器人模拟环境。项目代码和配套数据以 [MIT 协议](LICENSE)发布。第三方依赖保留各自许可证。
