软件开发指南

| 更新⽇期：     | 2026年06⽉15⽇ |     |
| -------------- | -------------- | --- |
| 版本号：V0.0.1 |                |     |
| 1 / 58         |                |     |

目录 1 本体监控协议 1.1 协议总则 1.1.1 协议层次 1.1.2 协议端⼝号 1.1.3 交互机制 1.1.4 应⽤协议数据单元 1.1.5 协议头部结构 1.1.6 ASDU结构 1.2 控制类ASDU消息集 1.2.1 ⼼跳指令 1.2.2 使⽤模式切换 1.2.3 运动状态转换 1.2.4 运动步态切换 1.2.5 运动控制（轴指令） 1.2.6 真实轴指令 1.2.7 ⾃定义灯语 1.2.8 运动SDK模式下发 1.3 状态类ASDU消息集 1.3.1 获取实时状态 1.3.1.1 基础状态上报 1.3.1.2 运控状态上报 1.3.1.3 设备状态上报 1.3.1.4 异常状态上报 1.4 巡检类ASDU消息集 1.4.1 初始化和重置定位 1.4.2 获取地图坐标系下的位置信息 1.4.3 获取导航状态 1.4.4 查询导航任务执⾏状态 1.5 通⽤协议接⼝调⽤状态响应ASDU消息集 2 ROS2话题 2 / 58

2.1 传感器驱动话题 2.2 运动相关话题 2.2.1 运动状态转换 2.2.2 运控步态切换 2.2.3 获取运动基本状态和步态 2.3 速度相关话题 2.3.1 获取或下发导航速度指令 2.4 ⾃主充电相关话题 2.5 聚合故障相关话题 附录1 UDP示例代码 本体监控协议 1 协议总则 1.1 本协议基于TCP或UDP协议（根据具体开发需要进⾏选择），适⽤于机器⼈本体与上位机 （外部板卡或系统）通信使⽤。 协议层次 1.1.1 本协议在OSI七层体系中所属位置以及协议栈数据结构，如下表所示： 本协议 应⽤层（第7层） 传输层（第4层） TCP/IP协议或UDP/IP协议 ⽹络层（第3层） 3 / 58

链路层（第2层） 以太⽹ 物理层（第1层） 注： 第5，第6层未⽤ 1.1.2 协议端⼝号 本协议使⽤时，机器⼈本体为TCP/UDP服务端，外部板卡或系统为TCP/UDP客户端。DTLS

| 服务端（UDP + 加密）地址与端⼝为                                                  |     |     | 10.21.33.103:30004                             | ，TLS 服务端（TCP + 加密） |
| --------------------------------------------------------------------------------- | --- | --- | ---------------------------------------------- | -------------------------- |
| 地址与端⼝为                                                                      |     |     | 。默认情况下，端⼝通信启⽤加密；⽤户可通过修改 |                            |
| 10.21.33.103:30003 r                                                              |     |     |                                                |                            |
| 配置⽂件关闭加密（需联系技术⽀持），且系统更新不会覆盖该配置⽂件。                |     |     |                                                |                            |
| obotserve                                                                         |     |     |                                                |                            |
| 1.1.3                                                                             |     |     |                                                |                            |
| 交互机制                                                                          |     |     |                                                |                            |
| 如下图所示，本协议主要使⽤请求/响应机制。上位机可主动向机器⼈本体发起数据或状态查 |     |     |                                                |                            |
| 询请求，机器⼈本体通过响应回复部分请求。                                          |     |     |                                                |                            |
| 应⽤协议数据单元                                                                  |     |     |                                                |                            |
| 1.1.4                                                                             |     |     |                                                |                            |

本协议APDU（应⽤协议数据单元）采⽤“协议头部+ASDU（应⽤服务数据单元）”结构，每 个APDU可以携带1个ASDU。 协议头部结构 1.1.5

协议头部⻓度固定16字节，内容如下表所示。

| 序号   | 内容     | ⻓度 值 | 备注 |     |
| ------ | -------- | ------- | ---- | --- |
|        | 同步字符 |         | 固定 |     |
| 1      |          | 1 0xeb  |      |     |
| 4 / 58 |          |         |      |     |

| 同步字符                                            |        | 固定                                   |
| --------------------------------------------------- | ------ | -------------------------------------- |
| 2                                                   | 1 0x91 |                                        |
| 同步字符                                            |        | 固定                                   |
| 3                                                   | 1 0xeb |                                        |
| 同步字符                                            |        | 固定                                   |
| 4                                                   | 1 0x90 |                                        |
| APDU中ASDU字节段的⻓度，采⽤⼩端字节序，低字节在    |        |                                        |
| ⻓度                                                |        |                                        |
| 5                                                   | 2      |                                        |
| ---                                                 | ---    | ---                                    |
| 前，ASDU最⼤⻓度限制为65535字节                     |        |                                        |
| 每帧报⽂的唯⼀标识，⽤于识别请求帧和响应帧的对应关  |        |                                        |
| 系，值由请求⽅控制，响应帧将采⽤相同值回复；        |        |                                        |
| 报⽂ID                                              |        |                                        |
| 6                                                   | 2      |                                        |
| ---                                                 | ---    | ---                                    |
| 从0开始递增，达到65535后重新从0开始；               |        |                                        |
| 采⽤⼩端字节序，低字节在前                          |        |                                        |
| ASDU数据格式类型判断位；                            |        |                                        |
| ASDU格式                                            |        | ASDU数据内容采⽤XML格式时，值为 0x00； |
| ------                                              | ---    | -------------------------              |
| 7                                                   | 1      |                                        |
| ASDU数据内容采⽤JSON格式时，值为 0x01               |        |                                        |
| 当前包编号                                          |        | 从0起始，顺序递增，最⼤255             |
| -------                                             | ------ | ---------------                        |
| 8                                                   | 1 0x00 |                                        |
| 9 协议版本号                                        | 1 0x01 | 固定                                   |
| 10 预留                                             | 5      | 预留5字节，暂填0                       |
| 结构                                                |        |                                        |
| 1.1.6                                               |        |                                        |
| ASDU                                                |        |                                        |
| 本协议ASDU数据内容采⽤JSON或XML格式组织（参考“1.1.5 |        |                                        |
| 协议头部结构”部分，需在协                           |        |                                        |
| 议头部中写明），包含以下通⽤字段：                  |        |                                        |
| 字段 含义                                           |        |                                        |
| Type 消息类型                                       |        |                                        |
| Command 消息命令码                                  |        |                                        |
| 报⽂发送时间，本地时区，格式：YYYY-MM-DD HH:MM:SS   |        |                                        |
| Time                                                |        |                                        |
| 消息所携带的参数项                                  |        |                                        |
| Items                                               |        |                                        |
| 5 / 58                                              |        |                                        |

【注意】推荐使⽤JSON格式，JSON格式下ASDU处理性能更快且数据结构更全⾯，⽀持更多消息类 型。 ⼀个JSON的ASDU案例如下： 复制代码 { "PatrolDevice": { "Type": 1002, "Command": 1, "Time": "2026-01-01 00:00:00", "Items": { } } } ⼀个XML的ASDU案例如下： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>1002</Type>
<Command>1</Command>
<Time>2026-01-01 00:00:00</Time>
<Items/>
</PatrolDevice>
控制类 消息集
1.2 ASDU
1.2.1 ⼼跳指令
⽤户可通过该请求向机器⼈发送⼼跳指令。
Type字段值 Command字段值 消息类型
6 / 58

0x0010 0064 0x0000 0005 ⼼跳指令 【注意】建议以不⼩于1Hz的频率发送该指令，机器⼈会向持续发送⼼跳指令的IP和端⼝上报实时状态 信息和异常状态信息，详⻅"1.3 状态类ASDU消息集"部分。 JSON格式请求： 复制代码 { "PatrolDevice": { "Type": 0x0010 0064, "Command": 0x0000 0005, "Time": "2026-01-01 00:00:00", "Items": { } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0064</Type>
<Command>0x0000 0005</Command>
<Time>2026-01-01 00:00:00</Time>
<Items/>
</PatrolDevice>
该请求消息中，Items字段不包含任何参数项。
1.2.2 使⽤模式切换
⽤户可通过该请求切换机器⼈使⽤模式，并参考“1.3 状态类ASDU消息集”部分中的反馈信息
判断是否执⾏成功。
Type字段值 Command字段值 消息类型
0x0010 0002 0x0050 0002 使⽤模式切换
JSON格式请求：
7 / 58

复制代码 { "PatrolDevice": { "Type": 0x0010 0002, "Command": 0x0050 0002, "Time": "2026-01-01 00:00:00", "Items": { "Mode": 0, //0——常规模式，1——导航模式 } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0002</Type>
<Command>0x0050 0002</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<Mode>0</Mode>
</Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
参数项 含义 数据类型 单位 参数值说明
常规模式 = 0
Mode 机器⼈使⽤模式 int / 导航模式 = 1
辅助模式 = 2
【注意】常规模式下⽀持执⾏轴指令（⻅“1.2.5 运动控制”部分），导航模式下⽀持执⾏导航任务。
1.2.3 运动状态转换
⽤户可通过该请求转换机器⼈运动状态，并参考“1.3 状态类ASDU消息集”部分中的反馈信息
判断是否执⾏成功。
8 / 58

Type字段值 Command字段值 消息类型 0x0010 0001 0x0020 0002 运动状态转换 JSON格式请求： 复制代码 { "PatrolDevice": { "Type": 0x0010 0001, "Command": 0x0020 0002, "Time": "2026-01-01 00:00:00", "Items": { "MotionParam": 0 //enum RobotMotionState } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0001</Type>
<Command>0x0020 0002</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<MotionParam>0</MotionParam>
</Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
参数项 含义 数据类型 单位 参数值说明
9 / 58

|                                                                    |     |     |     | 软急停状态 =   | -2    |
| ------------------------------------------------------------------ | --- | --- | --- | -------------- | ----- |
|                                                                    |     |     |     | 默认值 =       | 0     |
|                                                                    |     |     |     | 站⽴状态=      | 1     |
| 关节阻尼状态 =                                                     |     |     |     |                |       |
| 2                                                                  |     |     |     |                |       |
| 开机阻尼状态 =                                                     |     |     |     |                |       |
| 3                                                                  |     |     |     |                |       |
| MotionPara                                                         |     |     |     |                |       |
| 机器⼈运动状态 趴下状态=                                           |     |     |     |                |       |
|                                                                    |     | int | /   |                | 4     |
| ---                                                                | --- | --- | --- | ---            | ---   |
| m                                                                  |     |     |     |                |       |
|                                                                    |     |     |     | 标零状态 =     | 5     |
| ---                                                                | --- | --- | --- | ---------      | ----- |
|                                                                    |     |     |     | ⼩⻋移动状态 = | 16    |
|                                                                    |     |     |     | RL控制模式 =   | 17    |
|                                                                    |     |     |     | 阻尼趴下状态 = | 0x100 |
| 1                                                                  |     |     |     |                |       |
| 【注意】“空闲”与“软急停”状态仅⽀持查询，不⽀持通过此命令下发转换。 |     |     |     |                |       |
| 运动步态切换                                                       |     |     |     |                |       |
| 1.2.4                                                              |     |     |     |                |       |

⽤户可通过该请求切换机器⼈使⽤的步态，并参考“1.3 状态类ASDU消息集”部分中的反馈信 息判断是否执⾏成功。

| Type字段值     | Command字段值 |     |     | 消息类型 |     |
| -------------- | ------------- | --- | --- | -------- | --- |
| 运动步态切换   |               |     |     |          |     |
| 0x0010 0001    | 0x0030 0002   |     |     |          |     |
| -----------    | -----------   | --- | --- | ---      | --- |
| JSON格式请求： |               |     |     |          |     |
| 复制代码       |               |     |     |          |     |
| {              |               |     |     |          |     |

```
"PatrolDevice": {
    "Type": 0x0010 0001,
    "Command": 0x0030 0002,
    "Time": "2026-01-01 00:00:00",
    "Items": {
        "GaitParam": 4096,
        "ActionParam": 12288
    }
}
```

} XML格式请求： 10 / 58

复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0001</Type>
<Command>0x0030 0002</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<GaitParam>4096</GaitParam>
<ActionParam>12288</ActionParam>
</Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
参数项 含义 数据类型 单位 参数值说明
基础（标准运动模式） = 0x1001
楼梯（标准运动模式） = 0x1003
GaitParam 机器⼈运动步态 int /
平地（导航运动模式） = 0x3002
楼梯（导航运动模式） = 0x3003
【注意】不同运动模式下⽀持不同的步态，步态切换时会⾃动切换到对应的运动模式；运动模式切换
时，也会⾃动切换到对应的默认步态，运动模式请参考"1.2.3 运动状态转换"部分。
1.2.5 运动控制（轴指令）
⽤户可通过该请求控制机器⼈运动。
Type字段值 Command字段值 消息类型
0x0010 0001 0x0010 0002 运动控制
【注意】该指令仅⽀持在常规模式和辅助模式下执⾏。
JSON格式请求：
复制代码
{
11 / 58

"PatrolDevice": { "Type": 0x0010 0001, "Command": 0x0010 0002, "Time": "2026-01-01 00:00:00", "Items": { "X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0 } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0001</Type>
<Command>0x0010 0002</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<X>0.0</X>
<Y>0.0</Y>
<Z>0.0</Z>
<Roll>0.0</Roll>
<Pitch>0.0</Pitch>
<Yaw>0.0</Yaw>
</Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
参数 数据类
含义 单位 参数值说明
项 型
[-1,1] ([-1,1]之间的值表示当前指令速度相对于最⼤速度的
X 前后⽅向运动速度 float %
⽐例, 1、-1表示以最⼤速度前进、后退)
[-1,1] ([-1,1]之间的值表示当前指令速度相对于最⼤速度的
Y 左右⽅向运动速度 float %
⽐例, 1、-1表示以最⼤速度左移、右移)
12 / 58

[-1,1] ([-1,1]之间的值表示当前指令速度相对于最⼤速度的

| Z                                                                                        | ⾼度⽅向运动速度 | float | %   |     |
| ---------------------------------------------------------------------------------------- | ---------------- | ----- | --- | --- |
| ⽐例, 1、-1表示以最⼤速度向上、向下运动)                                                 |                  |       |     |     |
| [-1,1] ([-1,1]之间的值表示当前指令速度相对于最⼤速度的                                   |                  |       |     |     |
| Roll                                                                                     | 翻滚⻆           | float | %   |     |
| ----                                                                                     | ---              | ----- | --- | --- |
| ⽐例, 参数值的正负⽅向请参考右⼿坐标系确定)                                              |                  |       |     |     |
| [-1,1] ([-1,1]之间的值表示当前指令速度相对于最⼤速度的                                   |                  |       |     |     |
| 俯仰⻆                                                                                   |                  |       |     |     |
| Pitch                                                                                    |                  | float | %   |     |
| -----                                                                                    | ---              | ----- | --- | --- |
| ⽐例, 参数值的正负⽅向请参考右⼿坐标系确定)                                              |                  |       |     |     |
| [-1,1] ([-1,1]之间的值表示当前指令速度相对于最⼤速度的                                   |                  |       |     |     |
| 偏航⻆                                                                                   |                  |       |     |     |
| Yaw                                                                                      |                  | float | %   |     |
| ---                                                                                      | ---              | ----- | --- | --- |
| ⽐例, 参数值的正负⽅向请参考右⼿坐标系确定)                                              |                  |       |     |     |
| 【注意】仅在特殊步态下，六轴指令（X、Y、Z、Roll、Pitch、Yaw）全部有效；基础步态仅响应X、 |                  |       |     |     |
| Y、Yaw三个⾃由度。                                                                       |                  |       |     |     |
| 机器⼈的移动、旋转正⽅向请参考下图：                                                     |                  |       |     |     |
| 真实轴指令                                                                               |                  |       |     |     |
| 1.2.6                                                                                    |                  |       |     |     |

⽤户可通过该请求下发真实轴控制指令。

|                                                                | Type字段值  |     | Command字段值 | 消息类型   |
| -------------------------------------------------------------- | ----------- | --- | ------------- | ---------- |
|                                                                | 0x0010 0001 |     | 0x0011 0002   | 真实轴控制 |
| 【注意】本指令的参数项与“1.2.5                                 |             |     |               |            |
| 运动控制（轴指令）”相同。不同之处在于，App下发的数据会原样传递 |             |     |               |            |
| 给执⾏端，不会做额外的速度限制。                               |             |     |               |            |
| 【注意】本指令仅在导航模式下⽣效。                             |             |     |               |            |
| JSON格式请求：                                                 |             |     |               |            |
| 13 / 58                                                        |             |     |               |            |

复制代码 { "PatrolDevice": { "Type": 0x0010 0001, "Command": 0x0011 0002, "Time": "2026-01-01 00:00:00", "Items": { "X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0 } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0001</Type>
<Command>0x0011 0002</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<X>0.0</X>
<Y>0.0</Y>
<Z>0.0</Z>
<Roll>0.0</Roll>
<Pitch>0.0</Pitch>
<Yaw>0.0</Yaw>
</Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
参数项 含义 数据类型 单位
X 前后⽅向运动速度 float m/s
Y 左右⽅向运动速度 float m/s
Z ⾼度⽅向运动速度 float m/s
14 / 58

Roll 翻滚⻆ float raw/s Pitch 俯仰⻆ float raw/s Yaw 偏航⻆ float raw/s ⾃定义灯语 1.2.7 ⽤户可通过该请求分别设置头灯和尾灯的灯光模式、颜⾊以及占空⽐。 Type字段值 Command字段值 消息类型 0x0010 0005 0x0020 0002 机器⼈灯语 JSON格式请求： 复制代码 { "PatrolDevice": { "Type": 0x0010 0005, "Command": 0x0020 0002, "Time": "2026-01-01 00:00:00", "Items": { "CustomMode": true "Led" \[{ "Type": 0, "Color": [1], "Cycle": 1 },{ "Type": 0, "Color": [2], "Cycle": 1 }\] } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

15 / 58

<PatrolDevice>
    <Type>0x0010 0005</Type>
    <Command>0x0020 0002</Command>
    <Time>2026-01-01 00:00:00</Time>
    <Items>
        <CustomMode>true</CustomMode>
        <Led>
            <Type>0</Type>
            <Color>1</Color>
            <Cycle>1</Cycle>
        </Led>
        <Led>
            <Type>0</Type>
            <Color>2</Color>
            <Cycle>1</Cycle>
        </Led>
    </Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
| 参数项        |     | 含义   | 数据类型 | 单位  |            | 参数值说明 |       |
| ---------- | --- | ---- | ---- | --- | ---------- | ----- | ----- |
|            |     | ⾃定义灯 |      |     | 开启⾃定义模式 =  |       | true  |
| CustomMode |     |      | bool | /   |            |       |       |
|            |     | 语模式  |      |     | 关闭⾃定义模式 =  |       | false |
常亮 =
0
填充式流⽔灯 =
1
移动式流⽔灯 =
2
灯光模式
|     | Type |     | int | /   |     |           |     |
| --- | ---- | --- | --- | --- | --- | --------- | --- |
|     |      |     |     |     |     | 渐变式流⽔灯 =  | 3   |
|     |      |     |     |     |     | 呼吸灯 =     | 4   |
Led
| [0]：头 |     |     |     |     |     | 单⾊闪烁灯 =  | 5   |
| ----- | --- | --- | --- | --- | --- | -------- | --- |
灯
|     |     |     |     |     |     |     | ⿊⾊ =  0 |
| --- | --- | --- | --- | --- | --- | --- | ------- |
[1]：尾
|     |     |     |     |     |     |     | ⽩⾊ =  1 |
| --- | --- | --- | --- | --- | --- | --- | ------- |
灯
灯光颜⾊
|     | Color |     | array<int> | /   |     |     |         |
| --- | ----- | --- | ---------- | --- | --- | --- | ------- |
|     |       |     |            |     |     |     | 绿灯 =  2 |
|     |       |     |            |     |     |     | 蓝灯 =  3 |
只有在呼唤和闪烁下才会使⽤占空
占空⽐
|     | Cycle |     | int | s   |     |     |     |
| --- | ----- | --- | --- | --- | --- | --- | --- |
⽐
16 / 58

运动 模式下发 1.2.8 SDK ⽤户可通过该请求下发运动SDK模式参数，控制机器⼈进⼊SDK运动控制模式。 Type字段值 Command字段值 消息类型 0x0010 0005 0x0030 0002 运动SDK模式下发 JSON格式请求： 复制代码 { "PatrolDevice": { "Type": 0x0010 0005, "Command": 0x0030 0002, "Time": "2026-01-01 00:00:00", "Items": { "SDKEnable": true, "Frequency": 100 } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0005</Type>
<Command>0x0030 0002</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<SDKEnable>true</SDKEnable>
<Frequency>100</Frequency>
</Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
参数项 含义 数据类型 参数值说明
开启运动SDK模式 = true
SDKEnable SDK 模式使能 bool
关闭运动SDK模式 = false
17 / 58

Frequency 关节话题数据发出频率 int 取值范围：[1, 200]且能整除1000 状态类 消息集 1.3 ASDU 获取实时状态 1.3.1 机器⼈会向发送⼼跳指令（参考“1.2.1 ⼼跳指令”）的IP地址和端⼝主动上报状态信息。 1.3.1.1 基础状态上报 该消息集以2Hz的频率主动上报，⽤户可通过该上报获取机器⼈当前的基础状态信息。 Type字段值 Command字段值 消息类型 0x0010 0064 0x00f0 0000 获取机器⼈基础状态信息 JSON格式响应： 复制代码 { "PatrolDevice": { "Type": 0x0010 0064, "Command": 0x00f0 0000, "Time": "2026-01-01 00:00:00", "Items": { "BasicStatus": { "MotionState": 0, "Gait": 0, "HES": 0, "ControlUsageMode": 0, "PowerManagement": 0, "Sleep": false, "Model": "CD1", "Version": "STD", 18 / 58

"Charge":0 } } } } XML格式响应： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0064</Type>
<Command>0x00f0 0000</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<BasicStatus>
<MotionState>0</MotionState>
<Gait>0</Gait>
<HES>0</HES>
<ControlUsageMode>0</ControlUsageMode>
<PowerManagement>0</PowerManagement>
<Sleep>false</Sleep>
<Model>CA9C</Model>
<Version>STD</Version>
<Charge>0</Charge>
</BasicStatus>
</Items>
</PatrolDevice>
Items字段中的部分参数项含义如下：
数据类 单
参数项 含义 参数值说明
型 位
19 / 58

|                          |                |      |                       | 软急停状态 =   | -2    |
| ------------------------ | -------------- | ---- | --------------------- | -------------- | ----- |
| 默认值（运动未上报） = 0 |                |      |                       |                |       |
|                          |                |      |                       | 站⽴状态=      | 1     |
| ---                      | ---            | ---  | ---                   | ------         | ---   |
| 关节阻尼状态 =           |                |      |                       |                |       |
| 2                        |                |      |                       |                |       |
| 开机阻尼状态 =           |                |      |                       |                |       |
| 3                        |                |      |                       |                |       |
| MotionState              | 机器⼈运动状态 | int  | /                     |                |       |
| -----------              | -------        | ---  | ---                   | ---            | ---   |
| 趴下状态=                |                |      |                       |                |       |
| 4                        |                |      |                       |                |       |
|                          |                |      |                       | 标零状态 =     | 5     |
| ---                      | ---            | ---  | ------------          | ---------      | ----- |
|                          |                |      |                       | ⼩⻋移动状态 = | 16    |
|                          |                |      |                       | RL控制模式 =   | 17    |
|                          |                |      | 阻尼趴下状态 =        | 0x1001         |       |
|                          |                |      | 基础（标准运动模式）= |                | 0x100 |
| 1                        |                |      |                       |                |       |
|                          |                |      | ⾼台（标准运动模式）= |                | 0x100 |
| ---                      | ---            | ---  | ------------          | ---            | ----- |
| 2                        |                |      |                       |                |       |
| Gait                     | 机器⼈步态     | int  | /                     |                |       |
| ----                     | -----          | ---  | ------------          | ---            | ----- |
|                          |                |      | 平地（导航运动模式）= |                | 0x300 |
| 2                        |                |      |                       |                |       |
| 楼梯（导航运动模式）=    |                |      |                       |                |       |
| 0x300                    |                |      |                       |                |       |
| 3                        |                |      |                       |                |       |
| Hard emergency           |                |      |                       |                |       |
|                          |                |      |                       | 未触发 =       | 0     |
| ---                      | ---            | ---  | ---                   | ------         | ---   |
| stop，                   |                |      |                       |                |       |
| HES                      |                | int  | /                     |                |       |
| ---                      | ---            | ---  | ---                   | ------         | ---   |
|                          |                |      |                       | 已触发 =       | 1     |
| 硬急停状态               |                |      |                       |                |       |
|                          |                |      |                       | 常规模式 =     | 0     |
| ---                      | ---            | ---  | ---                   | -------        | ---   |
| ControlUsageMod          |                |      |                       |                |       |
|                          | 机器⼈使⽤模式 |      |                       | 导航模式 =     | 1     |
| ---                      | -------        | ---  | ---                   | -------        | ---   |
|                          |                | int  | /                     |                |       |
| e                        |                |      |                       |                |       |
| 辅助模式 =               |                |      |                       |                |       |
| 2                        |                |      |                       |                |       |
| 常规模式 =               |                |      |                       |                |       |
| PowerManagemen           |                |      |                       |                | 0     |
| --------------           | ------         | ---  | ---                   | --------       | ----  |
|                          | 电源管理模式   | int  | /                     |                |       |
| t                        |                |      |                       | 单电池模式 =   | 1     |
|                          |                |      |                       | 休眠 =         | true  |
| 是否休眠                 |                |      |                       |                |       |
| Sleep                    |                | bool | /                     |                |       |
| -----                    | ----           | ---- | ---                   | ------------   | ---   |
|                          |                |      |                       | ⾮休眠 = false |       |
| Model                    | 设备型号       | /    | /                     |                |       |
|                          |                |      |                       | 标准版 =       | STD   |
| 设备版本                 |                |      |                       |                |       |
| Version                  |                | /    | /                     |                |       |
| -------                  | ---            | ---  | ---                   | ---            | ---   |
| 增强版 =                 |                |      |                       |                |       |
| PRO                      |                |      |                       |                |       |
| 20 / 58                  |                |      |                       |                |       |

Charge 充电状态 int / 空闲 = 0x0000 前往电桩过程中 = 0x0001 充电中 = 0x0002 退出电桩过程中 = 0x0003 机器⼈异常 = 0x0004 在桩上，但未充电 = 0x0005 线充 = 0x0006 1.3.1.2 运控状态上报 该消息类型以10Hz的频率主动上报，⽤户可通过该消息类型的上报获取机器⼈当前的运动控 制状态信息。 Type字段值 Command字段值 消息类型 0x0010 0001 0x00f0 0000 获取机器⼈运控状态信息 JSON格式响应： 复制代码 { "PatrolDevice": { "Type": 0x0010 0001, "Command": 0x00f0 0000, "Time": "2026-01-01 00:00:00", "Items": { "MotionStatus": { "Body": { "Roll": 0, "Pitch": 0, "Yaw": 0, "OmegaZ": 0 }, "Leg": { "Roll": 0, "Pitch": 0, "Yaw": 0, "OmegaZ": 0 }, "LinearX": 0, 21 / 58

"LinearY": 0, "Height": 0, "Payload": 0, "RemainMile": 0 }, "MotorStatus": { "Joint": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] } } } } XML格式响应： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x00100001</Type>
<Command>0x00f00000</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<MotionStatus>
<Body>
<Roll>0</Roll>
<Pitch>0</Pitch>
<Yaw>0</Yaw>
<OmegaZ>0</OmegaZ>
</Body>
<Leg>
<Roll>0</Roll>
<Pitch>0</Pitch>
<Yaw>0</Yaw>
<OmegaZ>0</OmegaZ>
</Leg>
<LinearX>0</LinearX>
<LinearY>0</LinearY>
<Height>0</Height>
<Payload>0</Payload>
<RemainMile>0</RemainMile>
</MotionStatus>
<MotorStatus>
<Joint>0</Joint>
<Joint>0</Joint>
<Joint>0</Joint>
<Joint>0</Joint>
22 / 58

```
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
        <Joint>0</Joint>
    </MotorStatus>
</Items>
```

</PatrolDevice>
该响应消息中，Items字段包含MotionStatus和MotorStatus两组参数。
MotionStatus参数组反馈机器⼈整机的运动状态信息：
| 参数项 |     | 含义  | 数据类型 | 单位  |
| --- | --- | --- | ---- | --- |
Body.Roll
| Body.Pitch | 机器⼈身体的姿态⻆度 |     | float | rad |
| ---------- | ---------- | --- | ----- | --- |
Body.Yaw
| Body.OmegaZ | 身体Z⽅向⻆速度 |     | float | rad/s |
| ----------- | -------- | --- | ----- | ----- |
Leg.Roll
机器⼈腿部的姿态⻆度
| Leg.Pitch |     |     | float | rad |
| --------- | --- | --- | ----- | --- |
Leg.Yaw
腿部Z⽅向⻆速度
| Leg.OmegaZ      |                 |      | float | rad/s |
| --------------- | --------------- | ---- | ----- | ----- |
| LinearX/LinearY | 机器⼈当前X / Y⽅向线速度 |      | float | m/s   |
| Height          | 当前机身⾼度          |      | float | m     |
| Payload         |                 | 当前负载 | float | kg    |
| RemainMile      | 预测剩余⾥程          |      | float | km    |
MotorStatus[1]参数组反馈机器⼈各个关节的运动状态信息：
23 / 58

参数项 含义 数据类型 单位 Joint 机器⼈关节⻆度 array<float> rad [1] MotorStatus参数组中： ● Joint 为⻓度为 16 的数组，按顺序依次表示：LeftFrontHipX、LeftFrontHipY、 LeftFrontKnee、LeftFrontWheel、RightFrontHipX、RightFrontHipY、RightFrontKnee、 RightFrontWheel、LeftBackHipX、LeftBackHipY、LeftBackKnee、LeftBackWheel、 RightBackHipX、RightBackHipY、RightBackKnee、RightBackWheel关节的参数。 1.3.1.3 设备状态上报 该消息集以2Hz的频率主动上报，⽤户可通过该上报获取机器⼈当前的设备状态信息。 Type字段值 Command字段值 消息类型 0x0010 0002 0x00f0 0000 获取机器⼈设备状态信息 JSON格式响应: 复制代码 { "PatrolDevice": { "Type": 0x0010 0002, "Command": 0x00f0 0000, "Time": "2026-01-01 00:00:00", "Items": { "BatteryList": [{ "Voltage": 0.0, "BatteryLevel": 0.0, "battery_temperature": 0.0, "charge": false, "serial": "" }], "DeviceTemperature": { "Motor": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], "Driver": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, 24 / 58

"DevEnable": { "Lidar": 0, "Video": 0, }, "CPU": { "AOS": { "AvgUtil": 25, "CurFreqKhz": [ 1800000, 1800000, 1800000, 1800000, 2352000, 2352000, 2352000, 2352000 ], "GovPolicy": [ "performance", "performance", "performance", "performance", "performance", "performance", "performance", "performance" ], "HwMaxFreqKhz": [ 1800000, 1800000, 1800000, 1800000, 2352000, 2352000, 2352000, 2352000 ], "HwMinFreqKhz": \[ 408000, 408000, 408000, 408000, 408000, 408000, 408000, 25 / 58

408000 \], "PackageTemp": 40, "SocId": "CPU_103", "Temps": [ 45, 45, 43, 45, 45, 44, 44, 43 ], "Timestamp": { "Nanosec": 716490114, "Sec": 1775813219 }, "Util": [ 30, 39, 28, 37, 27, 9, 19, 11 ] }, "GOS": { // 同AOS结构，仅SocId存在差异 }, "NOS": { // 同AOS结构，仅SocId存在差异 } } } } XML格式响应： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x00100002</Type>
<Command>0x00f00000</Command>
26 / 58

<Time>2026-01-01 00:00:00</Time> <Items> <BatteryList> <BatteryItem> <Voltage>0.0</Voltage> <BatteryLevel>0.0</BatteryLevel> \<battery_temperature>0.0\</battery_temperature> <charge>false</charge> <serial></serial> </BatteryItem> </BatteryList> <DeviceTemperature> <Motor> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> </Motor> <Driver> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> <value>0</value> 27 / 58

<value>0</value> <value>0</value> </Driver> </DeviceTemperature> <DevEnable> <Lidar>0</Lidar> <Video>0</Video> </DevEnable> <CPU> <AOS> <AvgUtil>25</AvgUtil> <CurFreqKhz> <freq>1800000</freq> <freq>1800000</freq> <freq>1800000</freq> <freq>1800000</freq> <freq>2352000</freq> <freq>2352000</freq> <freq>2352000</freq> <freq>2352000</freq> </CurFreqKhz> <GovPolicy> <policy>performance</policy> <policy>performance</policy> <policy>performance</policy> <policy>performance</policy> <policy>performance</policy> <policy>performance</policy> <policy>performance</policy> <policy>performance</policy> </GovPolicy> <HwMaxFreqKhz> <freq>1800000</freq> <freq>1800000</freq> <freq>1800000</freq> <freq>1800000</freq> <freq>2352000</freq> <freq>2352000</freq> <freq>2352000</freq> <freq>2352000</freq> </HwMaxFreqKhz> <HwMinFreqKhz> <freq>408000</freq> <freq>408000</freq> <freq>408000</freq> 28 / 58

<freq>408000</freq> <freq>408000</freq> <freq>408000</freq> <freq>408000</freq> <freq>408000</freq> </HwMinFreqKhz> <PackageTemp>40</PackageTemp> <SocId>CPU_103</SocId> <Temps> <temp>45</temp> <temp>45</temp> <temp>43</temp> <temp>45</temp> <temp>45</temp> <temp>44</temp> <temp>44</temp> <temp>43</temp> </Temps> <Timestamp> <Nanosec>716490114</Nanosec> <Sec>1775813219</Sec> </Timestamp> <Util> <util>30</util> <util>39</util> <util>28</util> <util>37</util> <util>27</util> <util>9</util> <util>19</util> <util>11</util> </Util> </AOS> <GOS>

<!-- 同AOS结构，仅SocId存在差异 -->

</GOS>
<NOS>
<!-- 同AOS结构，仅SocId存在差异 -->
</NOS>
</CPU>
该响应消息中，Items字段包含BatteryList、DeviceTemperature、DevEnable和CPU四组参
数。
BatteryList[0] 参数组⽤于反馈电池的状态信息，该参数组中的每个参数项包含以下⼦项：
29 / 58

数据类

|                                                                             | 参数⼦项     |              | 含义               |          | 单位 |              | 参数值说明 |      |
| --------------------------------------------------------------------------- | ------------ | ------------ | ------------------ | -------- | ---- | ------------ | ---------- | ---- |
| 型                                                                          |              |              |                    |          |      |              |            |      |
| 电池电压                                                                    |              |              |                    |          |      |              |            |      |
|                                                                             | Voltage      |              |                    | float    | V    |              |            |      |
| ---                                                                         | -------      | ---          | ---                | -----    | ---  | ---          | ---        | ---  |
| 电池剩余电量百分                                                            |              |              |                    |          |      |              |            |      |
| 取值范围：[0, 100]                                                          |              |              |                    |          |      |              |            |      |
|                                                                             | BatteryLevel |              |                    | int      | %    |              |            |      |
| ---                                                                         | ------------ | ---          | ---                | ---      | ---  | ---          | ---        | ---  |
| ⽐                                                                          |              |              |                    |          |      |              |            |      |
| 电池温度                                                                    |              |              |                    |          |      |              |            |      |
| battery_temperature                                                         |              |              |                    | float    | ℃    |              |            |      |
| -------------------                                                         | ---          | ---          | ---                | -----    | ---  | ---          | ---        | ---  |
| 充电中 =                                                                    |              |              |                    |          |      |              |            |      |
| true                                                                        |              |              |                    |          |      |              |            |      |
|                                                                             | charge       | 电池充电状态 |                    | bool     | /    |              |            |      |
| ---                                                                         | ------       | ------       | ---                | ----     | ---  | ---          | ---        | ---  |
| 未在充电 =                                                                  |              |              |                    |          |      |              |            |      |
| false                                                                       |              |              |                    |          |      |              |            |      |
| 电池序列号                                                                  |              |              |                    |          |      |              |            |      |
|                                                                             | serial       |              |                    | string   | /    |              |            |      |
| ---                                                                         | ------       | ---          | ---                | ------   | ---  | ---          | ---        | ---  |
| DeviceTemperature 参数组⽤于反馈机器⼈各关节的电机温度及驱动器温度信息：    |              |              |                    |          |      |              |            |      |
|                                                                             | 参数项       |              |                    | 含义     |      | 数据类型     |            | 单位 |
| ---                                                                         | ---          | ---          | ---                | ---      | ---  | ----         | ---        | ---  |
| 电机温度列表                                                                |              |              |                    |          |      |              |            |      |
|                                                                             | Motor        |              |                    |          |      | array<float> |            | ℃    |
| ---                                                                         | ------       | ---          | ---------          | ---      | ---  | ------------ | ---        | ---  |
|                                                                             | Driver       |              | 电机驱动器温度列表 |          |      | array<float> |            | ℃    |
| DevEnable 参数组⽤于反馈雷达、相机等外设的使能状态以及电源控制状态：        |              |              |                    |          |      |              |            |      |
|                                                                             | 参数项       |              | 含义               | 数据类型 | 单位 |              | 参数值说明 |      |
| ---                                                                         | -----        | ------       | ---                | ----     | ---  | ---          | -----      | ---  |
|                                                                             |              |              |                    |          |      |              | 关闭 =     | 0    |
|                                                                             | Lidar        | 雷达使能状态 |                    | int      | /    |              | 开启 =     | 1    |
| 开启中 =                                                                    |              |              |                    |          |      |              |            |      |
| 2                                                                           |              |              |                    |          |      |              |            |      |
|                                                                             |              |              |                    |          |      |              | 关闭 =     | 0    |
| ---                                                                         | ---          | ---          | ---                | ---      | ---  | ---          | -----      | ---  |
| 相机开关                                                                    |              |              |                    |          |      |              |            |      |
|                                                                             | Video        |              |                    | int      | /    |              |            |      |
| ---                                                                         | -----        | ---          | ---                | ---      | ---  | ---          | -----      | ---  |
|                                                                             |              |              |                    |          |      |              | 开启 =     | 1    |
| CPU 参数组⽤于反馈运动主机（AOS）、导航主机（NOS）和通⽤主机（GOS）的处理器 |              |              |                    |          |      |              |            |      |
| 运⾏状态：                                                                  |              |              |                    |          |      |              |            |      |
| 数据类                                                                      |              |              |                    |          |      |              |            |      |
|                                                                             | 参数项       |              | 含义               |          | 单位 |              | 参数值说明 |      |
| ---                                                                         | ---          | ---          | ---                | ---      | ---  | ---          | -----      | ---  |
| 型                                                                          |              |              |                    |          |      |              |            |      |
| 30 / 58                                                                     |              |              |                    |          |      |              |            |      |

CPU_103 AOS =

| SocId                                                                                | SOC编号      |               | float    | /   | NOS =                  | CPU_104     |
| ------------------------------------------------------------------------------------ | ------------ | ------------- | -------- | --- | ---------------------- | ----------- |
|                                                                                      |              |               |          |     | GOS =                  | CPU_106     |
| AvgUtil                                                                              | 平均利⽤率   |               | int      | %   | 例如：54表示54%        |             |
|                                                                                      | 各核⼼利⽤率 |               |          |     | 例如：24表示24%        |             |
| Util                                                                                 |              |               | int[]    | %   |                        |             |
|                                                                                      | 封装温度     |               |          |     | 例如：40表示40°C       |             |
| PackageTemp                                                                          |              |               | int      | °C  |                        |             |
|                                                                                      | 各核⼼温度   |               |          |     | 例如：44表示44°C       |             |
| Temps                                                                                |              |               | int      | °C  |                        |             |
| 表示多核⼼的调度策略                                                                 |              |               |          |     |                        |             |
| 性能模式 =                                                                           |              |               |          |     |                        |             |
| GovPolicy                                                                            | 调度策略     |               | string[] | /   |                        | performance |
| ---------                                                                            | ----         | ---           | -------- | --- | ---                    | ----------- |
| 节能模式 =                                                                           |              |               |          |     |                        |             |
| powersave                                                                            |              |               |          |     |                        |             |
| CurFreqKhz                                                                           | 当前赫兹     |               | int[]    | Khz | 表示多核⼼的当前赫兹数 |             |
| ------------                                                                         | ----         | ---           | -----    | --- | -----------            | ---         |
| HwMaxFreqKhz                                                                         | 最⼤赫兹     |               | int[]    | Khz | 表示多核⼼的最⼤赫兹数 |             |
| HwMinFreqKhz                                                                         | 最⼩赫兹     |               | int[]    | Khz | 表示多核⼼的最⼩赫兹数 |             |
| 1.3.1.4                                                                              |              |               |          |     |                        |             |
| 异常状态上报                                                                         |              |               |          |     |                        |             |
| 该消息集以2Hz的频率主动上报，⽤户可通过该上报获取机器⼈当前的异常状态信息。          |              |               |          |     |                        |             |
| Type字段值                                                                           |              | Command字段值 |          |     | 消息类型               |             |
| -------                                                                              | ---          | ----------    | ---      | --- | ----                   | ---         |
| 获取异常状态信息                                                                     |              |               |          |     |                        |             |
| 0x0010 007f 0x00f0 0000                                                              |              |               |          |     |                        |             |
| 【注意】⼀般情况下，机器⼈会主动向发送⼼跳指令（参考"1.2.1                           |              |               |          |     |                        |             |
| ⼼跳指令"部分）的IP和端⼝以2Hz                                                       |              |               |          |     |                        |             |
| 的固定频率上报；当状态发⽣变更时（如异常发⽣或异常解除），机器⼈会额外进⾏⼀次上报。 |              |               |          |     |                        |             |
| JSON格式响应：                                                                       |              |               |          |     |                        |             |
| 复制代码                                                                             |              |               |          |     |                        |             |
| {                                                                                    |              |               |          |     |                        |             |

```
"PatrolDevice": {
    "Type": 0x0010 007f,
    "Command": 0x00f0 0000,
```

31 / 58

"Time": "2026-01-01 00:00:00", "Items": { "ErrorList": \[{ "Code": 32783, "Details": "", "Grouped": false, "Name": "joint_position_over_limit", "Resources": ["11", "13"], "Severities": [4, 4], "Source": ["rl_deploy", "rl_deploy"], "SourceIds": [11, 13], "Timestamp": { "Nanosec": 969825624, "Sec": 1774507557 }, "Type": 1 }, { "Code": 32789, "Details": "", "Grouped": false, "Name": "joint_data_update_error", "Resources": ["11", "1"], "Severities": [4, 4], "Source": ["rl_deploy", "rl_deploy"], "SourceIds": [11, 1], "Timestamp": { "Nanosec": 793819587, "Sec": 1774507546 }, "Type": 1 }\] } } } XML格式响应： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 007f</Type>
<Command>0x00f0 0000</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<ErrorList>
<Code>32783</Code>
32 / 58

<Details></Details>
<Grouped>false</Grouped>
<Name>joint_position_over_limit</Name>
<Resources>
<Resource>11</Resource>
<Resource>13</Resource>
</Resources>
<Severities>
<Severity>4</Severity>
<Severity>4</Severity>
</Severities>
<Source>
<SourceItem>rl_deploy</SourceItem>
<SourceItem>rl_deploy</SourceItem>
</Source>
<SourceIds>
<SourceId>11</SourceId>
<SourceId>13</SourceId>
</SourceIds>
<Timestamp>
<Nanosec>969825624</Nanosec>
<Sec>1774507557</Sec>
</Timestamp>
<Type>1</Type>
</ErrorList>
<ErrorList>
<Code>32789</Code>
<Details></Details>
<Grouped>false</Grouped>
<Name>joint_data_update_error</Name>
<Resources>
<Resource>11</Resource>
<Resource>1</Resource>
</Resources>
<Severities>
<Severity>4</Severity>
<Severity>4</Severity>
</Severities>
<Source>
<SourceItem>rl_deploy</SourceItem>
<SourceItem>rl_deploy</SourceItem>
</Source>
<SourceIds>
<SourceId>11</SourceId>
<SourceId>1</SourceId>
33 / 58

```
        </SourceIds>
        <Timestamp>
            <Nanosec>793819587</Nanosec>
            <Sec>1774507546</Sec>
        </Timestamp>
        <Type>1</Type>
    </ErrorList>
</Items>
```

⼀次响应可能包含多组ErrorList，每组ErrorList包含以下参数项：

| 参数项                                         |                    | 含义       | 类型     |                                              |                                    | 参数值说明 |     |
| ---------------------------------------------- | ------------------ | ---------- | -------- | -------------------------------------------- | ---------------------------------- | ---------- | --- |
| 同⼀类故障（如"关节超限"）拥有相同的编码，不同 |                    |            |          |                                              |                                    |            |     |
| 故障类型的唯⼀标识                             |                    |            |          |                                              |                                    |            |     |
| 类故障编码互不相同。完整映射关系请参⻅错误码   |                    |            |          |                                              |                                    |            |     |
| Code                                           |                    |            | int      |                                              |                                    |            |     |
| ----                                           | ---                | ---        | ---      | ---                                          | ---                                | ---        | --- |
| 符                                             |                    |            |          |                                              |                                    |            |     |
| 表                                             |                    |            |          |                                              |                                    |            |     |
| Details                                        | 故障补充说明       |            | string   |                                              |                                    |            |     |
| -------                                        | ------             | ---        | ------   | -----------------------                      | ---                                | ---        | --- |
|                                                |                    |            |          | 多资源组跟踪模式（同类故障可聚合多个部件）=  |                                    |            | t   |
| rue                                            |                    |            |          |                                              |                                    |            |     |
| Grouped                                        |                    | 合并模式   | bool     |                                              |                                    |            |     |
| -------                                        | ---                | ----       | ----     | ---                                          | ---                                | ---        | --- |
| 单资源独⽴跟踪模式（同类故障仅上报单个部件）=  |                    |            |          |                                              |                                    |            |     |
| false                                          |                    |            |          |                                              |                                    |            |     |
| Name                                           |                    | 故障名称   | string   |                                              |                                    |            |     |
| ----------                                     | ---------          | ----       | -------  | ------------------------                     | ---                                | --------   | --- |
| Resource                                       | 发⽣错误的部件位置 |            | string\[ | 例如：11表示第11个关节在⼼跳超时事件中显示故 |                                    |            |     |
| s                                              |                    | 信息       | \]       |                                              |                                    | 障模块     |     |
|                                                |                    |            |          |                                              |                                    | WARN =     | 3   |
| Severities                                     | 故障对应的严重等级 |            | int[]    |                                              |                                    | ERROR =    | 4   |
| 5                                              |                    |            |          |                                              |                                    |            |     |
| FATAL =                                        |                    |            |          |                                              |                                    |            |     |
| string\[                                       |                    |            |          |                                              |                                    |            |     |
| Source                                         | 故障来源模块标识   |            |          |                                              |                                    |            |     |
| ------                                         | --------           | ---        | ---      | ---                                          | ---                                | ---        | --- |
| \]                                             |                    |            |          |                                              |                                    |            |     |
| SourceIds                                      | 故障来源实例编号   |            | int[]    |                                              |                                    |            |     |
| ---------                                      | --------           | ---        | -----    | ---                                          | ---                                | ---        | --- |
| Timestam                                       |                    |            |          |                                              |                                    |            |     |
|                                                | 故障发⽣时间戳     |            | object   |                                              |                                    |            |     |
| ---                                            | -------            | ---        | ------   | ---                                          | ---                                | ---        | --- |
| p                                              |                    |            |          |                                              |                                    |            |     |
| +Nanosec                                       |                    | 纳秒级时间 | int      |                                              | 例如：969825624表示第969825624毫秒 |            |     |
| --------                                       | ---                | -----      | ---      | ---                                          | ---------------------------        | ---        | --- |
| +Sec                                           |                    | 秒级时间   | int      |                                              | 例如：1774507557表示第1774507557秒 |            |     |
| 34 / 58                                        |                    |            |          |                                              |                                    |            |     |

TYPE_START1（故障⾸次发⽣或严重等级发⽣变

| Type                           | 故障事件类型          | int        |        |                        | 化） = 1 |
| ------------------------------ | --------------------- | ---------- | ------ | ---------------------- | -------- |
| TYPE_STOP（故障已消除）= 2     |                       |            |        |                        |          |
| Code的值对应的含义如下表所示： |                       |            |        |                        |          |
| 参数值                         |                       | 含义       | 参数值 | 含义                   |          |
| ------                         | ------                | -----      | ------ | --------               | ---      |
| 0x8101                         |                       | 电池电量低 | 0x8005 | 驱动器电流过⼤         |          |
| 0x8102                         | 电池电压过低          |            | 0x8006 | 驱动器通信超时         |          |
|                                | 单体电池⽋压          |            |        | 驱动器状态错误         |          |
| 0x8104                         |                       |            | 0x8007 |                        |          |
|                                | 单体电池过压          |            |        | 驱动器运⾏异常         |          |
| 0x8105                         |                       |            | 0x8008 |                        |          |
|                                | 整组电池过压          |            |        | 关节持续⾼速运转       |          |
| 0x8106                         |                       |            | 0x800A |                        |          |
| 0x8107                         | 整组电池⽋压          |            | 0x8012 | 温感线断联             |          |
| 0x8108                         | 电池温度过⾼          |            | 0x8014 | 关节位置超限           |          |
| 0x8109                         | 电池温度过低          |            | 0x8016 | 关节数据⽆效           |          |
| 0x810A                         | 放电电流过⼤          |            | 0x8017 | 关节数据更新错误       |          |
|                                | 充电电流过⼤          |            |        | CPU温度过⾼            |          |
| 0x810D                         |                       |            | 0x8301 |                        |          |
|                                |                       | 输出短路   |        | CPU使⽤率过⾼          |          |
| 0x810E                         |                       |            | 0x8302 |                        |          |
|                                |                       | IC错误     |        | CPU主频过低            |          |
| 0x810F                         |                       |            | 0x8303 |                        |          |
| 可⽤内存过低                   |                       |            |        |                        |          |
| 0x8110                         |                       | MOS锁定    | 0x8304 |                        |          |
| ------                         | ------------          | -----      | ------ | -----------            | ---      |
| 0x8111                         | 数据采集失败          |            | 0x8306 | ⽂件系统使⽤率过⾼     |          |
| 0x8201                         | IMU发布超时/⽆更新    |            | 0x8308 | inode使⽤率过⾼        |          |
| 0x8202                         | IMU打开失败           |            | 0x9401 | 获取反光柱定位数据超时 |          |
|                                | IMU数据超时（关节级） |            |        | 反光柱定位算法开启失败 |          |
| 0x8203                         |                       |            | 0x9402 |                        |          |
|                                | IMU数据⽆效           |            |        | ⽆反光柱定位信息       |          |
| 0x8204                         |                       |            | 0x9403 |                        |          |
|                                | 电机温度过⾼          |            |        | ⽆电流检测             |          |
| 0x8001                         |                       |            | 0x9406 |                        |          |
| 35 / 58                        |                       |            |        |                        |          |

0x8002 驱动器温度过⾼ 0x9408 退桩遇到障碍物 0x8003 驱动器电压过⾼ 0x9409 到达充电站超时 0x8004 驱动器电压过低 巡检类 消息集 1.4 ASDU 初始化和重置定位 1.4.1 ⽤户可通过该请求初始化机器⼈定位。 Type字段值 Command字段值 消息类型 0x0010 0003 0x0020 0002 初始化和重置定位 JSON格式请求： 复制代码 { "PatrolDevice": { "Type": 0x0010 0003, "Command": 0x0020 0002, "Time": "2026-01-01 00:00:00", "Items": { "PosX": 0.0, "PosY": 0.0, "PosZ": 0.0, "Yaw": 0.0 } } } XML格式请求： 复制代码 36 / 58

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0003</Type>
<Command>0x0020 0002</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<PosX>0.0</PosX>
<PosY>0.0</PosY>
<PosZ>0.0</PosZ>
<Yaw>0.0</Yaw>
</Items>
</PatrolDevice>
该请求消息中，Items字段包含以下参数项：
参数项 含义 数据类型 单位
机器⼈在地图坐标系下需要重新定位的X轴坐
PosX float m
标
机器⼈在地图坐标系下需要重新定位的Y轴坐
PosY float m
标
机器⼈在地图坐标系下需要重新定位的Z轴坐
PosZ float m
标
Yaw 机器⼈在地图坐标系下绕Z轴旋转的姿态⻆ float rad
获取地图坐标系下的位置信息
1.4.2
⽤户可通过该请求获取机器⼈当前在地图坐标系下的位置信息。
Type字段值 Command字段值 消息类型
获取地图坐标系下机器⼈位置信
0x0010 0003 0x0020 0001
息
请求
JSON格式请求：
复制代码
37 / 58

{ "PatrolDevice": { "Type": 0x0010 0003, "Command": 0x0020 0001, "Time": "2026-01-01 00:00:00", "Items": { } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0003</Type>
<Command>0x0020 0001</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
</Items>
</PatrolDevice>
该请求消息中，Items字段不包含任何参数项。
响应
JSON格式响应：
复制代码
{
"PatrolDevice": {
"Type": 0x0010 0003,
"Command": 0x0020 0001,
"Time": "2026-01-01 00:00:00",
"Items": {
"Location": 1,
"PosX": 0.0,
"PosY": 0.0,
"PosZ": 0.0,
"Roll": 0.0,
"Pitch": 0.0,
"Yaw": 0.0
}
}
}
38 / 58

XML格式响应： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0003</Type>
<Command>0x0020 0001</Command>
<Time>2026-01-01 00:00:01</Time>
<Items>
<Location>1</Location>
<PosX>0.0</PosX>
<PosY>0.0</PosY>
<PosZ>0.0</PosZ>
<Roll>0.0</Roll>
<Pitch>0.0</Pitch>
<Yaw>0.0</Yaw>
</Items>
</PatrolDevice>
Items字段中的参数项含义如下：
|     |     |     |     | 数据类 | 单   |       |
| --- | --- | --- | --- | --- | --- | ----- |
| 参数项 |     | 含义  |     |     |     | 参数值说明 |
|     |     |     |     | 型   | 位   |       |
 定位正常 =  0
| Location |     | 定位状态 |     | int | /   |     |
| -------- | --- | ---- | --- | --- | --- | --- |
定位丢失 =  1
PosX/PosY/Pos
|     | 机器⼈在地图坐标系下的坐标 |     |     | float | m   |     |
| --- | ------------- | --- | --- | ----- | --- | --- |
Z
| Roll/Pitch/Yaw | 机器⼈在地图坐标系下的姿态⻆度 |     |     | float | rad |     |
| -------------- | --------------- | --- | --- | ----- | --- | --- |
1.4.3
 获取导航状态
⽤户可通过该请求获取机器⼈导航中的感知软件状态信息。
| Type字段值     |     |     | Command字段值  |     | 消息类型           |     |
| ----------- | --- | --- | ----------- | --- | -------------- | --- |
| 0x0010 0003 |     |     | 0x0011 0001 |     | 获取导航中的感知软件状态信息 |     |
请求
39 / 58

JSON格式请求： 复制代码 { "PatrolDevice": { "Type": 0x0010 0003, "Command": 0x0011 0001, "Time": "2026-01-01 00:00:00", "Items": { } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0003</Type>
<Command>0x0011 0001</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
</Items>
</PatrolDevice>
该请求消息中，Items字段不包含任何参数项。
响应
JSON格式响应：
复制代码
{
"PatrolDevice": {
"Type": 0x0010 0003,
"Command": 0x0011 0001,
"Time": "2026-01-01 00:00:00",
"Items": {
"Location": 1,
"ObsState": 0.0
}
}
}
XML格式响应：
40 / 58

复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0003</Type>
<Command>0x0011 0001</Command>
<Time>2026-01-01 00:00:01</Time>
<Items>
<Location>1</Location>
<ObsState>0.0</ObsState>
</Items>
</PatrolDevice>
Items字段中的参数项含义如下：
数据类
参数项 含义 单位 参数值说明
型
定位正常 = 0
Location 定位状态 int /
定位丢失 = 1
⽆障碍物，未处于避障状态 =
0
ObsState 是否处于避障状态 int /
有障碍物，处于避障状态 =
1
查询导航任务执⾏状态
1.4.4
⽤户可通过该请求查询导航任务执⾏状态。此外，当导航任务发⽣异常时，系统将通过
Toast 提示或弹窗向⽤户报告异常状态，以便⽤户了解异常原因并采取相应的处理措施。
Type字段值 Command字段值 消息类型
0x0010 0003 0x0010 0001 查询导航任务执⾏状态
请求
JSON格式请求：
复制代码
{
41 / 58

"PatrolDevice": { "Type": 0x0010 0003, "Command": 0x0010 0001, "Time": "2026-01-01 00:00:00", "Items": { } } } XML格式请求： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>0x0010 0003</Type>
<Command>0x0010 0001</Command>
<Time>2026-01-01 00:00:00</Time>
<Items/>
</PatrolDevice>
该请求消息中，Items字段不包含任何参数项。
响应
JSON格式响应：
复制代码
{
"PatrolDevice": {
"Type": 0x0010 0003,
"Command": 0x0010 0001,
"Time": "2026-01-01 00:00:00",
"Items": {
"Value": 0,
"Status": 0,
"ErrorCode": 0
}
}
}
XML格式响应：
复制代码
<?xml version="1.0" encoding="UTF-8"?>
<PatrolDevice>
<Type>0x0010 0003</Type>
42 / 58

<Command>0x0010 0001</Command> <Time>2026-01-01 00:00:01</Time> <Items> <Value>0</Value> <Status>0</Status> <ErrorCode>0</ErrorCode> </Items> </PatrolDevice> Items字段中的参数项含义如下： 单

| 参数项                              | 含义               | 数据类型 |                              |                        | 参数值说明 |
| ----------------------------------- | ------------------ | -------- | ---------------------------- | ---------------------- | ---------- |
| 位                                  |                    |          |                              |                        |            |
| Value                               | 导航任务⽬标点编号 | int      | /                            | 与下发导航任务请求对应 |            |
| -----                               | ---------          | ---      | ---                          | -----------            | ---        |
| 空闲 = 0                            |                    |          |                              |                        |            |
| 退出充电桩中 =                      |                    |          |                              |                        |            |
| 1                                   |                    |          |                              |                        |            |
| 导航预处理 =                        |                    |          |                              |                        |            |
| 2                                   |                    |          |                              |                        |            |
|                                     | 导航任务执⾏状态   |          |                              |                        | 导航中 =   |
| ------                              | --------           | ---      | ---                          | ---                    | -------    |
| Status                              |                    | int      | /                            |                        | 3          |
| 导航完成 = 4                        |                    |          |                              |                        |            |
| 进⼊充电桩中 = 5                    |                    |          |                              |                        |            |
| 暂停中 = 0xff                       |                    |          |                              |                        |            |
|                                     | 错误码             |          |                              | 详⻅导航错误码表       |            |
| ---------                           | ---                | ---      | ---                          | --------               | ---        |
| ErrorCode                           |                    | int      | /                            |                        |            |
| ErrorCode的值对应的含义如下表所示： |                    |          |                              |                        |            |
| 参数                                |                    |          |                              |                        |            |
|                                     | 含义               | 参数项   |                              | 含义                   |            |
| ---                                 | ---                | ---      | ---                          | ---                    | ---        |
| 项                                  |                    |          |                              |                        |            |
| 0x000                               |                    | 0xA34    |                              |                        |            |
| -----                               | --------           | -----    | --------------               | --------               | ---        |
|                                     | 导航任务正常状态   |          |                              | 局部导航规划失败       |            |
| 0                                   |                    | C        |                              |                        |            |
| 0x230                               |                    | 0xA34    |                              |                        |            |
|                                     | 导航任务正常结束   |          | 持续导航速度未刷新，导航失败 |                        |            |
| 0                                   |                    | D        |                              |                        |            |
| 0x230                               |                    |          |                              |                        |            |
|                                     | 主动取消导航任务   |          | ⾃主充电流程中，下发任务失败 |                        |            |
| ---                                 | --------           | ---      | --------------               | ---                    | ---        |
| 0xA34E                              |                    |          |                              |                        |            |
| 2                                   |                    |          |                              |                        |            |
| 0x860                               |                    |          |                              |                        |            |
|                                     | 移动到点超时       | 0xA400   | 发送⽬标点到局部导航失败     |                        |            |
| ---                                 | ------             | ------   | ------------                 | ---                    | ---        |
| 5                                   |                    |          |                              |                        |            |
| 43 / 58                             |                    |          |                              |                        |            |

0xA30

|                                  | 运动状态异常     | 0xA401 | 发送⽬标点到全局导航失败         |                      |
| -------------------------------- | ---------------- | ------ | -------------------------------- | -------------------- |
| 1                                |                  |        |                                  |                      |
| 0xA30                            |                  |        |                                  |                      |
|                                  | 低电量或电池模式 | 0xA402 |                                  | 取消局部导航失败     |
| ---                              | --------         | ------ | ---                              | --------             |
| 2                                |                  |        |                                  |                      |
| 0xA30                            |                  |        |                                  |                      |
|                                  | 电机状态异常     |        |                                  | 取消全局导航失败     |
| ---                              | ------           | ---    | ---                              | --------             |
| 0xA403                           |                  |        |                                  |                      |
| 3                                |                  |        |                                  |                      |
| 0xA30                            |                  |        |                                  |                      |
| 雷达异常（未开启或⽆点云数据）   |                  |        |                                  | 导航参数设置失败     |
| ---------------                  | ---              | ---    | ---                              | --------             |
| 0xA404                           |                  |        |                                  |                      |
| 5                                |                  |        |                                  |                      |
| Planner⾮空闲状态或者全局导航状  |                  |        |                                  |                      |
| 0xA31                            |                  |        |                                  |                      |
|                                  |                  | 0xA405 | 局部导航模块异常，已重启         |                      |
| ---                              | ---              | ------ | ------------                     | ---                  |
| 2                                | 态异常           |        |                                  |                      |
| 0xA31                            |                  |        |                                  |                      |
|                                  | 定位异常         | 0xA406 | 局部导航模块异常：⽆实时障碍地图 |                      |
| ---                              | ----             | ------ | ----------------                 | ---                  |
| 3                                |                  |        |                                  |                      |
| 0xA31                            |                  |        |                                  |                      |
|                                  | 地形图异常       |        | 局部导航模块异常：⽆定位数据     |                      |
| ---                              | -----            | ---    | --------------                   | ---                  |
| 0xA407                           |                  |        |                                  |                      |
| 4                                |                  |        |                                  |                      |
| 0xA32                            |                  |        |                                  |                      |
| 步态异常，未切换到⽬标步态       |                  |        | 全局导航模块异常，已重启         |                      |
| -------------                    | ---              | ---    | ------------                     | ---                  |
| 0xA408                           |                  |        |                                  |                      |
| 7                                |                  |        |                                  |                      |
| 当前不在导航模式，⽆法执⾏导航任 |                  |        |                                  |                      |
| 0xA32                            |                  |        |                                  |                      |
|                                  |                  | 0xA409 | 全局导航模块异常：⽆栅格地图     |                      |
| --------------                   | ---              | ------ | ----------------                 | ---                  |
| 8                                | 务               |        |                                  |                      |
| 0xA34                            |                  | 0xA40  |                                  |                      |
| 导航任务进⾏中，下发任务异常     |                  |        | 全局导航模块异常：⽆定位数据     |                      |
| 1                                |                  | A      |                                  |                      |
| 0xA34                            |                  | 0xA40  | 全局导航模块异常：全局导航规划失 |                      |
| 等待退出⾃主充电超时             |                  |        |                                  |                      |
| 败                               |                  |        |                                  |                      |
| 3                                |                  | B      |                                  |                      |
| ---                              | ---              | ---    | ---                              | ---                  |
| 全局导航模块异常：⽬标点在障碍物 |                  |        |                                  |                      |
| 0xA34                            |                  | 0xA40  |                                  |                      |
| -----                            | ---              | -----  | ---                              | ---                  |
| ⾃主充电异常                     |                  |        |                                  |                      |
| 4                                |                  | C      |                                  | 中                   |
| -----                            | --------         | -----  | ---                              | ----------           |
| 0xA34                            |                  | 0xA40  |                                  |                      |
|                                  | ⾃主充电执⾏失败 |        |                                  | 定位模块异常，已重启 |
| 5                                |                  | D      |                                  |                      |
| 0xA34                            |                  |        |                                  |                      |
|                                  | 切换地图失败     | 0xA40E | 定位模块异常：传感器异常         |                      |
| ---                              | ------           | ------ | ------------                     | ---                  |
| 9                                |                  |        |                                  |                      |
| 0xA34                            |                  |        | ⾥程计模块异常：⾥程计结果发布时 |                      |
| -----                            | ---              | ---    | ----------------                 | ---                  |
| 局部导航-持续避障                |                  |        |                                  |                      |
| 0xA40F                           |                  |        |                                  |                      |
| 间异常                           |                  |        |                                  |                      |
| B                                |                  |        |                                  |                      |
| 44 / 58                          |                  |        |                                  |                      |

【注意】若查询发现导航任务⽆法执⾏，请检查导航程序是否未启动或存在异常。 通⽤协议接⼝调⽤状态响应 消息集 1.5 ASDU 该响应消息集与请求的消息集⼀⼀对应，在消息请求后⾃动响应。⽤户可通过该响应获取协 议接⼝的调⽤状态。 JSON格式响应： 复制代码 { "PatrolDevice": { "Type": 1007, "Command": 1, "Time": "2026-01-01 00:00:00", "Items": { "ErrorCode": 0, "ErrorMessage": "Success" } } } XML格式响应： 复制代码

<?xml version="1.0" encoding="UTF-8"?>

<PatrolDevice>
<Type>1007</Type>
<Command>1</Command>
<Time>2026-01-01 00:00:00</Time>
<Items>
<ErrorCode>0</ErrorCode>
<ErrorMessage>Success</ErrorMessage>
</Items>
</PatrolDevice>
Type字段值 Command字段值 消息类型
45 / 58

| 与请求的消息类型相同                                                                       |                          |                   | 与请求的消息命令码相同 |                |         | 通⽤协议接⼝调⽤状态响应    |
| ------------------------------------------------------------------------------------------ | ------------------------ | ----------------- | ---------------------- | -------------- | ------- | --------------------------- |
| 【注意】对于本章"1 本体监控协议"中的协议，协议请求下发后，返回的通⽤协议接⼝调⽤状态响应消 |                          |                   |                        |                |         |                             |
| 息集与发送的请求消息集⼀⼀对应；且响应消息中的                                             |                          |                   |                        |                | 和      | 字段值与对应请求消息中      |
| ------------------------                                                                   | -------                  | -------           | ---                    | ----           | ------- | ------------                |
|                                                                                            |                          |                   |                        | Type           | Command |                             |
| 的 Type 和                                                                                 | Command                  | 字段值相同。      |                        |                |         |                             |
| Items字段中参数项的值与含义如下（ErrorMessage与ErrorCode⼀⼀对应，⽤作对                   |                          |                   |                        |                |         |                             |
| ErrorCode的补充描述）：                                                                    |                          |                   |                        |                |         |                             |
| ErrorCode                                                                                  |                          |                   |                        | ErrorMessage含 |         |                             |
| ---------                                                                                  | -------------            | ---               | ---                    | -------------  | ---     | ----                        |
|                                                                                            | ErrorMessage值           |                   |                        |                |         | 补充说明                    |
| 值                                                                                         |                          |                   |                        | 义             |         |                             |
| 成功                                                                                       |                          |                   |                        |                |         |                             |
| 0x0000                                                                                     |                          | Success           |                        |                |         |                             |
| ------                                                                                     | ---                      | -------           | ---                    | ---            | ---     | ---                         |
| 发送的数据格式不⽀持（⾮XML                                                                |                          |                   |                        |                |         |                             |
| Unsupported data                                                                           |                          |                   |                        |                |         |                             |
| 数据格式不⽀持                                                                             |                          |                   |                        |                |         |                             |
| 0xE001                                                                                     |                          |                   |                        |                |         |                             |
|                                                                                            |                          | format            |                        |                |         | 和JSON）                    |
| ---                                                                                        | ---                      | ------            | ---                    | ---            | ---     | ------                      |
| 协议格式异常，缺少                                                                         |                          |                   |                        |                |         |                             |
| 0xE002                                                                                     | Data parsing failed      |                   |                        | 数据解析失败   |         | PatrolDevice、Items、Type、 |
| ------                                                                                     | -------------------      | ---               | ---                    | ------         | ---     | ------------------------    |
| Command                                                                                    |                          |                   |                        |                |         |                             |
| 找不到Type、Command对应的                                                                  |                          |                   |                        |                |         |                             |
| Unsupported protocol                                                                       |                          |                   |                        |                |         |                             |
| 不⽀持的协议                                                                               |                          |                   |                        |                |         |                             |
| 0xE003                                                                                     |                          |                   |                        |                |         |                             |
|                                                                                            |                          | type              |                        |                |         | 协议                        |
| ------                                                                                     | ------------------------ | ----              | ---                    | ------         | ---     | ------                      |
|                                                                                            |                          |                   |                        | 缺少必要字段   |         | 缺少协议字段                |
| 0xE004                                                                                     | Missing necessary fields |                   |                        |                |         |                             |
| 字段类型不匹配                                                                             |                          |                   |                        |                |         |                             |
| 0xE005                                                                                     | Mismatched data type     |                   |                        |                |         |                             |
| ------                                                                                     | --------------------     | ---               | ---                    | ---            | ---     | ---                         |
| 例如：轴指令发送时，要求2s内                                                               |                          |                   |                        |                |         |                             |
| Mismatched request                                                                         |                          |                   |                        |                |         |                             |
| 请求客户端不匹配                                                                           |                          |                   |                        |                |         |                             |
| 0xE006                                                                                     |                          |                   |                        |                |         |                             |
| 发送的指令来⾃同⼀个客户端                                                                 |                          |                   |                        |                |         |                             |
| client                                                                                     |                          |                   |                        |                |         |                             |
| ⽆操作权限                                                                                 |                          |                   |                        |                |         |                             |
| 0xE007                                                                                     | No operation permission  |                   |                        |                |         |                             |
| ------                                                                                     | -----------------------  | ---               | ---                    | ---            | ---     | ---                         |
| 不允许的操作                                                                               |                          |                   |                        |                |         |                             |
| 0xE008                                                                                     | Not allowed operation    |                   |                        |                |         |                             |
| ------                                                                                     | ---------------------    | ----------------- | ---                    | ----           | ---     | ---                         |
| 0xE009                                                                                     |                          | Operation failure |                        | 操作失败       |         |                             |
| 例如：导航功能只有Pro版本⽀                                                                |                          |                   |                        |                |         |                             |
| 不⽀持的功能                                                                               |                          |                   |                        |                |         |                             |
| 0xE00A                                                                                     | Unsupported function     |                   |                        |                |         |                             |
| ------                                                                                     | --------------------     | ---               | ---                    | ---            | ---     | ---                         |
| 持                                                                                         |                          |                   |                        |                |         |                             |
| 例如：内部⽂件打开失败，内部                                                               |                          |                   |                        |                |         |                             |
| 内部错误                                                                                   |                          |                   |                        |                |         |                             |
| 0xE00B                                                                                     |                          | Internal error    |                        |                |         |                             |
| ------                                                                                     | ---                      | --------------    | ---                    | ---            | ---     | ---                         |
| ⽂件解析失败                                                                               |                          |                   |                        |                |         |                             |
| 46 / 58                                                                                    |                          |                   |                        |                |         |                             |

【注意】其他⾮通⽤ErrorCode错误码请参照对应指令章节中的具体说明。 话题 2 ROS2 本节介绍⼭猫S10机器⼈的ROS2话题，部分话题采⽤⾃定义消息类型。 【注意】使⽤ROS2 ⼯具接收话题、查看频率等前，需要 source /opt/robot/scripts/setup_ros2.s 环境变量。 h

| 【注意】建议使⽤ROS2 ⼯具接收话题、查看频率等前，通过                                    |                                                        |                                       |                             | su 获取管理员权限，以确保相关指令 |       |
| ---------------------------------------------------------------------------------------- | ------------------------------------------------------ | ------------------------------------- | --------------------------- | --------------------------------- | ----- |
| 可正常执⾏。                                                                             |                                                        |                                       |                             |                                   |       |
| 2.1                                                                                      |                                                        |                                       |                             |                                   |       |
| 传感器驱动话题                                                                           |                                                        |                                       |                             |                                   |       |
| 该节的话题均为开机后即有消息发布，开发者可订阅话题消息，以获取传感器数据。               |                                                        |                                       |                             |                                   |       |
| 话题名                                                                                   |                                                        | 描述                                  |                             | 消息类型                          | 频率  |
| -------------                                                                            | -----------                                            | ---                                   | --------------------------- | ----                              | ----- |
| /IMU                                                                                     | 通⽤格式IMU数据话题                                    |                                       | sensor_msgs/msg/Imu         |                                   | 200Hz |
| /LIDAR/POINTS                                                                            | 通⽤格式点云数据话题                                   |                                       | sensor_msgs/msg/PointCloud2 |                                   | 10Hz  |
| 【注意】 /LIDAR/POINTS 话题依赖于 multicast-relay.service 服务，若话题⽆数据，可参考附录 |                                                        |                                       |                             |                                   |       |
| 2查看服务的存活状态，并开启、关闭相应服务。                                              |                                                        |                                       |                             |                                   |       |
| 【注意】 /LIDAR/POINTS                                                                   | 话题必须要                                             | su 获取管理员权限之后才能获取到数据。 |                             |                                   |       |
| ------------------                                                                       | ---------------------------                            | --------------------                  | ---                         | ---                               | ---   |
| 【注意】 /LIDAR/POINTS                                                                   | 话题被限制为仅机器⼈主机传输，如需外接请联系技术⽀持。 |                                       |                             |                                   |       |
| 运动相关话题                                                                             |                                                        |                                       |                             |                                   |       |
| 2.2                                                                                      |                                                        |                                       |                             |                                   |       |

47 / 58

| 【注意】本节话题依赖于                     |     | rl_deploy | 服务，若话题消息下发⽆响应或收不到话题消息，可参考附录2 |     |
| ------------------------------------------ | --- | --------- | ------------------------------------------------------- | --- |
| 查看服务的存活状态，并开启、关闭相应服务。 |     |           |                                                         |     |
| 运动状态转换                               |     |           |                                                         |     |
| 2.2.1                                      |     |           |                                                         |     |

该话题在运动程序启动后激活，开发者可在该话题中发布消息，以转换机器⼈运动状态。

|                                                                                      | 话题名                       |     | 描述                | 消息类型              |
| ------------------------------------------------------------------------------------ | ---------------------------- | --- | ------------------- | --------------------- |
| /MOTION_STATE                                                                        |                              |     | 运动状态[1]转换指令 | drdds/msg/MotionState |
| 话题 /MOTION_STATE 的消息类型 drdds/msg/MotionState 是⾃定义消息类型，包含 drdds::ms |                              |     |                     |                       |
| 和 ：                                                                                |                              |     |                     |                       |
| g::MetaType                                                                          | drdds::msg::MotionStateValue |     |                     |                       |
| -----------                                                                          | ---------------------------- | --- | ---                 | ---                   |
| 复制代码                                                                             |                              |     |                     |                       |
| MetaType header                                                                      |                              |     |                     |                       |

```
uint64 frame_id
Timestamp timestamp
    int32 sec
    uint32 nsec
```

MotionStateValue data int32 state 设置不同的运动状态对应需要发布的话题消息字段 state 如下表所示：

|                                                          | 需要设置的运动状态 |      | 应发布的话题消息 |     |
| -------------------------------------------------------- | ------------------ | ---- | ---------------- | --- |
|                                                          |                    | 空闲 |                  | 0   |
|                                                          |                    | 站⽴ |                  | 1   |
| 关节阻尼/软急停                                          |                    |      |                  |     |
| 2                                                        |                    |      |                  |     |
| 开机阻尼                                                 |                    |      |                  |     |
| 3                                                        |                    |      |                  |     |
| 趴下                                                     |                    |      |                  |     |
| 4                                                        |                    |      |                  |     |
|                                                          | RL控制             |      |                  | 17  |
| ---                                                      | ----               | ---  | ---              | --- |
| 【注意】“空闲”与“开机阻尼”状态⾮下发值，仅作为只读状态。 |                    |      |                  |     |
| 48 / 58                                                  |                    |      |                  |     |

[1] 机器⼈运动状态转换关系如下图所示： 开启机器⼈ 【站⽴】指令 ⾃动进⼊

|                                                                                          | 开机阻尼状态        |                | 正在起⽴状态                                  | 标准运动模式         |     |
| ---------------------------------------------------------------------------------------- | ------------------- | -------------- | --------------------------------------------- | -------------------- | --- |
| 【站⽴】指令                                                                             |                     |                |                                               |                      |     |
| 导航运动模式                                                                             |                     |                |                                               |                      |     |
|                                                                                          | 空闲状态            |                | 趴下状态                                      |                      |     |
| ---                                                                                      | ----                | ---            | ----                                          | ---                  | --- |
| RL控制状态                                                                               |                     |                |                                               |                      |     |
|                                                                                          | 3秒后⾃动进⼊       |                | ⾃动进⼊                                      |                      |     |
| ---                                                                                      | -------             | ---            | ----                                          | ---                  | --- |
| 【趴下】指令                                                                             |                     |                |                                               |                      |     |
|                                                                                          | 关节阻尼/软急停状态 |                | 正在趴下状态                                  |                      |     |
| ------------------------                                                                 | ----------          | ---            | -------------------------                     | ---                  | --- |
| 【注意】完成“站⽴”后，需尽快切换⾄“RL控制”                                               |                     |                | 。 RL控制状态下，分为标准运动模式和敏捷运动模 |                      |     |
| 式：标准运动模式适⽤于⼿动控制；敏捷运动模式下的步态速度响应性能较好，适⽤于导航等⾃主算 |                     |                |                                               |                      |     |
| 法开发。                                                                                 |                     |                |                                               |                      |     |
| 开发者如需在⾃⼰的程序中订阅该话题，需要在程序中定义该⾃定义消息的结构。                 |                     |                |                                               |                      |     |
| 2.2.2                                                                                    |                     |                |                                               |                      |     |
| 运控步态切换                                                                             |                     |                |                                               |                      |     |
| 该话题在运动程序启动后激活，开发者可在该话题中发布消息，以切换运控步态。                 |                     |                |                                               |                      |     |
|                                                                                          | 话题名              |                | 描述                                          | 消息类型             |     |
| ---                                                                                      | ---                 | ---            | ---                                           | ----                 | --- |
| 运控步态切换指令                                                                         |                     |                |                                               |                      |     |
|                                                                                          | /GAIT               |                |                                               | drdds/msg/Gait       |     |
| --------------------                                                                     | -----               | -------------- | -----------                                   | -------------------- | --- |
| 话题                                                                                     | 的消息类型          |                | 是⾃定义消息类型，包含                        |                      | 和  |
| /GAIT                                                                                    |                     | drdds/msg/Gait |                                               | drdds::msg::MetaType | d   |
| rdds::msg::GaitValue                                                                     |                     | ：             |                                               |                      |     |
| 复制代码                                                                                 |                     |                |                                               |                      |     |
| MetaType header                                                                          |                     |                |                                               |                      |     |

```
uint64 frame_id
Timestamp timestamp
    int32 sec
    uint32 nsec
```

GaitValue data 49 / 58

uint32 gait 设置不同的运动状态对应需要发布的话题消息字段 gait 如下表所示： 需要设置的运动步态 应发布的字段值 平地步态（导航运动模式） 0x3002 楼梯步态（导航运动模式） 0x3003 开发者如需在⾃⼰的程序中订阅该话题，需要在程序中定义该⾃定义消息的结构。 获取运动基本状态和步态 2.2.3 该话题在开机后即有消息发布，开发者可订阅话题消息，以获取运动基本状态和步态。 话题名 描述 消息类型 频率 /MOTION_INFO 机器⼈的运动基本状态和步态 drdds/msg/MotionInfo 20Hz 话题 /MOTION_INFO 的消息类型 drdds/msg/MotionInfo 是⾃定义消息类型，包含 drdds::ms g::MetaType 、 drdds::msg::MotionInfoValue 、 drdds::msg::MotionStateValue 和 dr dds::msg::GaitValue ： 复制代码 MetaType header uint64 frame_id Timestamp timestamp int32 sec uint32 nsec MotionInfoValue data float32 vel_x float32 vel_y float32 vel_yaw float32 height MotionStateValue data int32 state GaitValue data uint32 gait float32 payload 消息内容对应的字段具体定义如下表所示： 50 / 58

| 字段名                                                                                    | 字段含义     | 数据类  | 单位                                      |                                |        |
| ----------------------------------------------------------------------------------------- | ------------ | ------- | ----------------------------------------- | ------------------------------ | ------ |
| 字段值说明                                                                                |              |         |                                           |                                |        |
| 型                                                                                        |              |         |                                           |                                |        |
| 前后⽅向运动速                                                                            |              |         |                                           |                                |        |
| vel_x                                                                                     |              | float32 | m/s                                       | 正、负值分别表示前进、后退速度 |        |
| -----                                                                                     | ---          | ------- | ---                                       | ---------------                | ---    |
| 度                                                                                        |              |         |                                           |                                |        |
| 左右⽅向运动速                                                                            |              |         |                                           |                                |        |
| vel_y                                                                                     |              | float32 | m/s                                       | 正、负值分别表示左移、右移速度 |        |
| -----                                                                                     | ---          | ------- | ---                                       | ---------------                | ---    |
| 度                                                                                        |              |         |                                           |                                |        |
|                                                                                           |              |         | rad/ 正、负值分别表示逆时针、顺时针旋转速 |                                |        |
| -------                                                                                   | ------       | ------- | -----------------------                   | ---                            | ---    |
| vel_yaw                                                                                   | ⽔平转向速度 | float32 |                                           |                                |        |
| 度                                                                                        |              |         |                                           |                                |        |
| s                                                                                         |              |         |                                           |                                |        |
| 当前机身⾼度                                                                              |              |         |                                           |                                |        |
| height                                                                                    |              | float32 | m                                         |                                |        |
| ------                                                                                    | ---          | ------- | ---                                       | ---                            | ---    |
| 空闲 = 0                                                                                  |              |         |                                           |                                |        |
| 站⽴ = 1                                                                                  |              |         |                                           |                                |        |
| 关节阻尼/软急停 = 2                                                                       |              |         |                                           |                                |        |
| state                                                                                     | 运动状态     | int32   | /                                         |                                |        |
| -----                                                                                     | ----         | -----   | ---                                       | ---                            | ---    |
| 开机阻尼 = 3                                                                              |              |         |                                           |                                |        |
| 趴下 = 4                                                                                  |              |         |                                           |                                |        |
| RL控制 = 17                                                                               |              |         |                                           |                                |        |
| 基础（标准运动模式）=                                                                     |              |         |                                           |                                |        |
| 0x1001                                                                                    |              |         |                                           |                                |        |
| 平地（敏捷运动模式）=                                                                     |              |         |                                           |                                |        |
| gait                                                                                      | 步态         | uint32  | /                                         |                                | 0x3002 |
| ----                                                                                      | ---          | ------  | ---                                       | ---                            | ------ |
| 楼梯（敏捷运动模式）=                                                                     |              |         |                                           |                                |        |
| 0x3003                                                                                    |              |         |                                           |                                |        |
| payload                                                                                   | ⽆效参数     | /       | /                                         |                                |        |
| -------                                                                                   | ----         | ---     | ---                                       | ---                            | ---    |
| 【注意】 标准运动模式适⽤于⼿动控制；敏捷运动模式下的步态速度响应性能较好，适⽤于导航等⾃ |              |         |                                           |                                |        |
| 主算法开发。                                                                              |              |         |                                           |                                |        |
| 开发者如需在⾃⼰的程序中订阅该话题，需要在程序中定义该⾃定义消息的结构。                  |              |         |                                           |                                |        |
| 2.3                                                                                       |              |         |                                           |                                |        |
| 速度相关话题                                                                              |              |         |                                           |                                |        |
| 2.3.1                                                                                     |              |         |                                           |                                |        |
| 获取或下发导航速度指令                                                                    |              |         |                                           |                                |        |
| 51 / 58                                                                                   |              |         |                                           |                                |        |

| 【注意】发布该话题时，可能会与机器⼈⾃带的                                               |                                                                           |                  | planner 服务产⽣冲突，请在参考附录2关闭           |                     | plann    |
| ---------------------------------------------------------------------------------------- | ------------------------------------------------------------------------- | ---------------- | ------------------------------------------------- | ------------------- | -------- |
| 服务。同时，该话题依赖                                                                   |                                                                           |                  | 服务，若速度指令⽆响应，请参考附录2查看服务的存活 |                     |          |
| er                                                                                       |                                                                           | basic_server     |                                                   |                     |          |
| 状态，并开启、关闭相应服务。此外，发布该话题时，可能会与机器⼈⾃带的⾃主充电程序所使⽤的 |                                                                           |                  |                                                   |                     |          |
| charge_manager                                                                           | 服务产⽣冲突，请避免在机器⼈执⾏⾃主充电任务时发布该话题，或参考附录2关闭 |                  |                                                   |                     |          |
| --------------                                                                           | -------------------------------------                                     | ---              | ---                                               | ---                 | ---      |
| 服务以禁⽤⾃主充电功能。                                                                 |                                                                           |                  |                                                   |                     |          |
| charge_manager                                                                           |                                                                           |                  |                                                   |                     |          |
| 【注意】该速度话题仅在导航模式下⽣效，且建议以10Hz的固定频率下发该话题。                 |                                                                           |                  |                                                   |                     |          |
| 【注意】开发过程中，如⽆需使⽤机器⼈⾃带的定位服务，可参考附录2关闭                      |                                                                           |                  |                                                   |                     | 服务以节 |
| ----------------------------------                                                       | ---                                                                       | ---              | ---                                               | ---                 | ----     |
| localization                                                                             |                                                                           |                  |                                                   |                     |          |
| 省资源。                                                                                 |                                                                           |                  |                                                   |                     |          |
| 开发者可通过发布该话题来下发导航规划的速度指令，以控制机器⼈移动；也可订阅话题消         |                                                                           |                  |                                                   |                     |          |
| 息，以获机器⼈本身导航功能下发的速度指令。                                               |                                                                           |                  |                                                   |                     |          |
|                                                                                          | 话题名                                                                    |                  | 描述                                              | 消息类型            |          |
| ---                                                                                      | ---                                                                       | ---              | ---                                               | ----                | ---      |
| 获取或下发导航规划的速度指                                                               |                                                                           |                  |                                                   |                     |          |
|                                                                                          | /NAV_CMD                                                                  |                  | drdds::msg::NavCmd                                |                     |          |
| ---                                                                                      | --------                                                                  | ---              | ------------------                                | ---                 | ---      |
| 令                                                                                       |                                                                           |                  |                                                   |                     |          |
| 话题                                                                                     | 的消息类型                                                                |                  | 是⾃定义消息类型，包含                            |                     |          |
| ---------------------------                                                              | -----                                                                     | ---------------- | -----------                                       | ------------------- | ---      |
| /NAV_CMD                                                                                 |                                                                           | drdds/msg/NavCmd |                                                   | drdds::msg::MetaTyp |          |
| e 和 drdds::msg::NavCmdValue                                                             |                                                                           | ：               |                                                   |                     |          |
| 复制代码                                                                                 |                                                                           |                  |                                                   |                     |          |
| MetaType header                                                                          |                                                                           |                  |                                                   |                     |          |

```
uint64 frame_id
Timestamp timestamp
    int32 sec
    uint32 nsec
```

NavCmdValue data float32 x_vel float32 y_vel float32 yaw_vel 消息内容对应的字段含义如下表所示： 数据类

| 字段                                            | 含义 |         | 单位 |     | 字段值说明 |
| ----------------------------------------------- | ---- | ------- | ---- | --- | ---------- |
| 型                                              |      |         |      |     |            |
| 前后⽅向运动速度 正、负值分别表示前进、后退速度 |      |         |      |     |            |
| x_vel                                           |      | float32 | m/s  |     |            |
| -----                                           | ---  | ------- | ---  | --- | ---        |
| 左右⽅向运动速度 正、负值分别表示左移、右移速度 |      |         |      |     |            |
| y_vel                                           |      | float32 | m/s  |     |            |
| -----                                           | ---  | ------- | ---  | --- | ---        |
| 52 / 58                                         |      |         |      |     |            |

| yaw_ve                                                                   |            |         | rad/ |                                        |     |
| ------------------------------------------------------------------------ | ---------- | ------- | ---- | -------------------------------------- | --- |
|                                                                          | 偏航⻆速度 | float32 |      | 正、负值分别表示逆时针、顺时针旋转速度 |     |
| l                                                                        |            |         | s    |                                        |     |
| 机器⼈的移动、旋转正⽅向请参考下图：                                     |            |         |      |                                        |     |
| 开发者如需在⾃⼰的程序中订阅该话题，需要在程序中定义该⾃定义消息的结构。 |            |         |      |                                        |     |
| ⾃主充电相关话题                                                         |            |         |      |                                        |     |
| 2.4                                                                      |            |         |      |                                        |     |

开发者可通过订阅该话题来获取机器⼈的⾃主充电状态，以便实时监控充电过程；也可获取 发⽣异常时的错误码，以便诊断故障原因。

| 话题名              |                                          |                     | 描述         |                   | 消息类型            |
| ------------------- | ---------------------------------------- | ------------------- | ------------ | ----------------- | ------------------- |
| /CHARGE_STATU       |                                          |                     |              |                   |                     |
|                     |                                          |                     | ⾃主充电状态 |                   | drdds/msg/StdStatus |
| ---                 | ---                                      | ---                 | ------       | ---               | ------------------- |
| S                   |                                          |                     |              |                   |                     |
| 话题                | 的消息类型                               |                     |              | 为⾃定义消息类型: |                     |
| --------------      | -----                                    | ------------------- | ---          | ---------         | ---                 |
| /CHARGE_STATUS      |                                          | drdds/msg/StdStatus |              |                   |                     |
| 复制代码            |                                          |                     |              |                   |                     |
| int32 state         |                                          |                     |              |                   |                     |
| uint32 error_code   |                                          |                     |              |                   |                     |
| 话题 /CHARGE_STATUS | 的消息内容对应的⾃主充电状态如下表所示： |                     |              |                   |                     |
| -----------------   | --------------------                     | ---                 | ---          | ---               | ---                 |
| 对应的⾃主充电状    |                                          |                     |              |                   |                     |
| 字段名              | 字段含义                                 | 数据类型            | 字段值       |                   | 对应的异常状态      |
| ---                 | ----                                     | ----                | ---          | ---               | -------             |
| 态                  |                                          |                     |              |                   |                     |
| 53 / 58             |                                          |                     |              |                   |                     |

空闲 0 / 前往电桩过程中 1 / 充电中 2 / ⾃主充电状 state int32 态

| 3                    | 退出电桩过程中 | /                  |
| -------------------- | -------------- | ------------------ |
| 4                    | 机器⼈异常     | 0x1002 ~ 0x1008    |
| 5                    | 在桩上但⽆电流 | 0x1007             |
| 0                    | 空闲           | 重置操作 / 初始化  |
|                      | 空闲 / 充电中  | 操作成功           |
| 1                    |                |                    |
| 寻找充电桩⽬标点超   |                |                    |
| 4098                 |                |                    |
|                      | 机器⼈异常     | 时                 |
| ---                  | -----          | ---                |
| (0x1002)             |                |                    |
| （反光柱遮挡超时）   |                |                    |
| 4099                 |                | 开启反光柱定位算法 |
| ----                 | ---            | ---------          |
| 机器⼈异常           |                |                    |
| (0x1003)             |                | 失败               |
| --------             | ---            | ---                |
| 寻找充电桩⽬标点失   |                |                    |
| 4100                 |                |                    |
|                      | 机器⼈异常     | 败                 |
| ---                  | -----          | ---                |
| error_cod            |                |                    |
| 异常状态码 (0x1004)  |                |                    |
| uint32               |                |                    |
| e （⽆反光柱⽬标点） |                |                    |
| 4101                 |                |                    |
|                      | 机器⼈异常     | 进桩超时           |
| ---                  | -----          | ----               |
| (0x1005)             |                |                    |
| 4102                 |                |                    |
|                      | 机器⼈异常     | 退桩超时           |
| ---                  | -----          | ----               |
| (0x1006)             |                |                    |
| 4103                 |                |                    |
|                      | 机器⼈异常     | 充电桩⽆电流       |
| ---                  | -----          | ------             |
| (0x1007)             |                |                    |
| 4104                 |                |                    |
|                      | 机器⼈异常     | 发⽣软急停         |
| ---                  | -----          | -----              |
| (0x1008)             |                |                    |
| 54 / 58              |                |                    |

聚合故障相关话题 2.5 开发者可通过订阅该话题来获取机器⼈聚合后的故障快照（发布频率约为1Hz），从⽽实时 了解当前系统中所有的活跃故障。 话题名 描述 消息类型 drdds/msg/FaultEventA /fault_aggregator 聚合故障快照 rray 话题 /fault_aggregator 的消息类型 drdds/msg/FaultEventArray 为⾃定义消息类型，其 包含⼀个时间戳 timestamp 和⼀个 FaultEvent 数组 active_faults ，分别表示快照⽣ 成时间和当前活跃的故障事件列表： 复制代码 builtin_interfaces/Time timestamp diagnostic_manager/FaultEvent[] active_faults 其中，⼀个 FaultEvent 字段解读示例如下： 复制代码 timestamp: {sec: 1707312000, nanosec: 0} ← 故障发生时间 name: "motor_over_temp" ← 故障名称 code: 32769 ← 0x8001 故障码 type: 1 ← 1 = START(异常开始), 2 = STOP(异常恢复) severities: [3] ← 3 = WARN, 4 = ERROR, 5 = FATAL resources: ["joint_0"] ← 故障资源（关节0） grouped: false ← 单资源模式 source: ["motion_master#0"] ← 来源进程 （motion_master, SOC0） details: '{"temp":85.0}' ← 附加信息（可选），格式由业 务模块自行定义，无固定Schema 故障码定义如下： 参数值 含义 参数值 含义 0x8101 电池电量低 0x8005 驱动器电流过⼤ 0x8102 电池电压过低 0x8006 驱动器通信超时 55 / 58

|                                                                                        | 单体电池⽋压          |        |                        | 驱动器状态错误   |
| -------------------------------------------------------------------------------------- | --------------------- | ------ | ---------------------- | ---------------- |
| 0x8104                                                                                 |                       | 0x8007 |                        |                  |
|                                                                                        | 单体电池过压          |        |                        | 驱动器运⾏异常   |
| 0x8105                                                                                 |                       | 0x8008 |                        |                  |
|                                                                                        | 整组电池过压          |        |                        | 关节持续⾼速运转 |
| 0x8106                                                                                 |                       | 0x800A |                        |                  |
| 0x8107                                                                                 | 整组电池⽋压          | 0x8012 |                        | 温感线断联       |
| 0x8108                                                                                 | 电池温度过⾼          | 0x8014 |                        | 关节位置超限     |
| 0x8109                                                                                 | 电池温度过低          | 0x8016 |                        | 关节数据⽆效     |
| 0x810A                                                                                 | 放电电流过⼤          | 0x8017 |                        | 关节数据更新错误 |
|                                                                                        | 充电电流过⼤          |        |                        | CPU温度过⾼      |
| 0x810D                                                                                 |                       | 0x8301 |                        |                  |
|                                                                                        | 输出短路              |        |                        | CPU使⽤率过⾼    |
| 0x810E                                                                                 |                       | 0x8302 |                        |                  |
|                                                                                        | IC错误                |        |                        | CPU主频过低      |
| 0x810F                                                                                 |                       | 0x8303 |                        |                  |
| 可⽤内存过低                                                                           |                       |        |                        |                  |
| 0x8110                                                                                 | MOS锁定               | 0x8304 |                        |                  |
| ------                                                                                 | ------------          | ------ | -----------            | ----------       |
| 0x8111                                                                                 | 数据采集失败          | 0x8306 | ⽂件系统使⽤率过⾼     |                  |
| 0x8201                                                                                 | IMU发布超时/⽆更新    | 0x8308 |                        | inode使⽤率过⾼  |
| 0x8202                                                                                 | IMU打开失败           | 0x9401 | 获取反光柱定位数据超时 |                  |
|                                                                                        | IMU数据超时（关节级） |        | 反光柱定位算法开启失败 |                  |
| 0x8203                                                                                 |                       | 0x9402 |                        |                  |
|                                                                                        | IMU数据⽆效           |        |                        | ⽆反光柱定位信息 |
| 0x8204                                                                                 |                       | 0x9403 |                        |                  |
|                                                                                        | 电机温度过⾼          |        |                        | ⽆电流检测       |
| 0x8001                                                                                 |                       | 0x9406 |                        |                  |
| 0x8002                                                                                 | 驱动器温度过⾼        | 0x9408 |                        | 退桩遇到障碍物   |
| 0x8003                                                                                 | 驱动器电压过⾼        | 0x9409 |                        | 到达充电站超时   |
| 0x8004                                                                                 | 驱动器电压过低        |        |                        |                  |
| 【注意】此表为常⻅故障速查，完整定义以实际配置⽂件 fault_rules.toml 和 common.hpp 中的 |                       |        |                        |                  |
| 枚举为准。                                                                             |                       |        |                        |                  |
| FaultCode                                                                              |                       |        |                        |                  |
| 56 / 58                                                                                |                       |        |                        |                  |

附录 示例代码 1 UDP 发送⼼跳指令 复制代码 #include <iostream> #include <cstring> #include \<sys/socket.h> #include \<arpa/inet.h> #include \<unistd.h> #define SERVER_IP "10.21.31.103" #define PORT 30000 #define BUFFER_SIZE 1024 struct udpMessage { unsigned char header[16]; unsigned char data[BUFFER_SIZE]; }; int main() { // 创建 UDP 套接字 int client_fd = socket(AF_INET, SOCK_DGRAM, 0); if (client_fd < 0) { perror("socket creation failed"); return -1; } // 配置服务器地址 struct sockaddr_in server_addr; server_addr.sin_family = AF_INET; server_addr.sin_port = htons(PORT); if (inet_pton(AF_INET, SERVER_IP, &server_addr.sin_addr) \<= 0) { perror("Invalid address/ Address not supported"); close(client_fd); return -1; } udpMessage message; message.header[0] = 0xeb; message.header[1] = 0x91; message.header[2] = 0xeb; 57 / 58

message.header[3] = 0x90; // 要发送的 JSON 字符串 const char \*data = R"( { "PatrolDevice": { "Type": 100, "Command": 100, "Time": "2026-01-01 00:00:00", "Items": { } } } )"; unsigned short dataLength = strlen(data); message.header[4] = dataLength & 0xFF; message.header[5] = (dataLength >> 8) & 0xFF; message.header[6] = 0x01; message.header[7] = 0x00; message.header[8] = 0x01; memcpy(message.data, data, strlen(data)); // 发送数据 ssize_t send_len = sendto(client_fd, &message, dataLength + 16, 0, (struct sockaddr \*)&server_addr, sizeof(server_addr)); if (send_len < 0) { perror("sendto failed"); close(client_fd); return -1; } std::cout \<< "Message sent successfully." \<< std::endl; // 关闭套接字 close(client_fd); return 0; } 58 / 58
