# PushPairs · 一个 Python 程序，应对多种二维推动任务

**给定地图、要推的物体和各自的目标区域，机器人自己决定先推谁、在哪里腾出空间、怎样把物体转过窄口。** 下面 24 个场景运行的都是同一版程序。

[English](README.md) · [下载交互回放](https://github.com/ZiliTang/PushPairs/raw/refs/heads/main/docs/index.html?download=1) · [评分与策略接口](docs/protocol.md) · [逐局结果](results/reference.csv)

![同一程序的 24 局仿真。从左到右依次是物体重排、多目标运输、移开可动障碍、通过不同类型的窄道。](docs/grid.gif)

**绿色圆盘**是机器人，只能推，不能抓。每件彩色物体都要完整进入同色虚线区域。浅灰色物体可以推开，深色墙体固定不动。

[下载交互回放](https://github.com/ZiliTang/PushPairs/raw/refs/heads/main/docs/index.html?download=1)，用浏览器打开。展开 **Choose a scene from the README grid**，点选和上图位置相同的缩略图，就能并排看同一开局换两套目标后，机器人怎样改变推法。上图精选了 24 局成功记录，各自按进度加速到同时结束。回放器里左右两局共用仿真时钟，另有两组包含失败的对照。

## 四列动图，各看什么？

| 从左到右 | 观察重点 |
|---|---|
| **物体重排** | 通道太窄，物体没法互相超越。机器人先把整列推出去，在外面分开暂存，再换个顺序送回去。 |
| **多目标运输** | 最多四件物体要同时到位。先送进去的一件，可能堵住下一件的路。 |
| **可动障碍物环境下的运输** | 有时要挪开堵门的长条，有时要从一堆不规则物体中推开一条路。 |
| **多种窄通道** | 长条需要转到合适的角度才能过缝，还要应对斜门、错开的窄口和需要让行的狭道。 |

24 局都使用 GPT-6.3 Astra（high）开发的 **Astra v8**。[Python 策略](astra/policy.py)读取完整物理状态，调用 C++17 规划器，利用已知动力学在 CPU 上预演推法。程序看不到任务编号，运行时无需显卡、模型权重或 API 密钥。

## 运行示例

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

### 直接从 Python 调用

编译后，在项目根目录运行下面的代码。每次调用 `act`，输入当前场景的物理状态，输出机器人在两个方向上的期望速度，单位是米每秒。

```python
from benchmark import ROOT, load_policy, load_suite
from sim import World

task = next(s for s in load_suite("reorder") if s["id"] == "shuffle3-005")
scene = task["obs"][0]
world = World(scene)
robot = load_policy(ROOT / "build/astra/policy.py")()
for _ in range(scene["limit"]):
    if world.success():
        break
    vx, vy = robot.act(world.obs())
    world.step((vx, vy))
print(world.success())
```

把 `[0]` 换成 `[1]` 就能更换目标。也可以把 `scene` 换成自己定义的[场景字典](docs/protocol.md#interface)。地图给出边界和固定墙体，机器人给出初始位置和速度，每件物体给出形状、位姿、速度、质量和目标。目标可以是圆形或与坐标轴对齐的矩形。可动障碍物的目标填 `None`。

<details>
<summary>自己画一张地图，试着推开堵门的挡块</summary>

把上面示例中的 `task = ...` 和 `scene = ...` 两行替换成下面这段。两段墙之间有一个缺口，一块可移动的矩形挡住了路。机器人需要把另一块矩形送到右边的圆形区域。可以试着改变门宽、挡块的质量或目标位置。

```python
def box(x, y, half_w, half_h):
    return [[x-half_w, y-half_h], [x+half_w, y-half_h],
            [x+half_w, y+half_h], [x-half_w, y+half_h]]

scene = {
    "size": [6, 4], "step": 0, "limit": 300,
    "robot": [0.6, 2, 0, 0],
    "walls": [box(3, 0.7, 0.1, 0.7), box(3, 3.3, 0.1, 0.7)],
    "objects": [
        {"parts": [box(0, 0, 0.3, 0.2)], "mass": 1,
         "state": [1.5, 2, 0, 0, 0, 0],
         "goal": {"kind": "circle", "center": [5, 2.5], "radius": 0.6}},
        {"parts": [box(0, 0, 0.2, 0.4)], "mass": 1,
         "state": [3, 2, 0, 0, 0, 0], "goal": None}
    ]
}
```

</details>

## 为什么要成对测试？

PushPairs 包含九组任务，共 **1,596 对、3,192 局**，对应 1,436 个不同的物理初态。每对测试只改目标，程序每次从头开始。两次都成功，才算解决这一对。

![同一局面两次换序](docs/shuffle.gif)

上图看机器人先把哪一件送回通道。下图看同一根长条穿过窄门后，怎样转向两个不同的目标。

![窄门转向](docs/slit.gif)

### 参考成绩

下表为固定版本 Astra v8 的结果。最后一组专门检验程序在通道两端受阻时的表现。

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

每局策略限单核 10 秒 CPU 时间。程序会依据剩余计算预算调整试推次数，换机器复跑可能有差异。不同组的难度和构造方法不同。结果只适用于这里的全状态仿真，尚未与以往的机器人推动方法进行同条件比较。

## 顺序已经对了，为什么还要搬出来？

![左边原版超时，右边加了一条判断后重新摆放](docs/blocked.gif)

上图两边的目标相同。左边是作者原版。右边增加一条判断，如果通道内某件物体尚未到位，前后又都有物体挡住，就尝试原来的整列重搬流程。没有添加新的推动动作。

在 80 个新布局中，整列压紧的任务从 0/160 提高到 155/160，只推一端的任务仍为 160/160。这项[补充规则](astra/blocked.patch)与原作者程序分开计分。用下面两条命令可以对照。

```bash
python benchmark.py --suite blocked --id compress3-002 --policy astra
python benchmark.py --suite blocked --id compress3-002 --policy blocked
```

任务设计参考 PushingBots 和 Push Around，采用独立的单机器人模拟环境。项目代码和配套数据以 [MIT 协议](LICENSE)发布。第三方依赖保留各自许可证。
