# config.spec —— hdu_cass_plc 语义层的部署参数说明。
#
# 这份文件是给人读的说明，不是运行时校验规则；真正的校验在
# hdu_cass_plc/main.py 与 hdu_cass_plc/link.py 里（非法值会让 INIT 失败）。
#
# 配置分两处，各管各的
# --------------------
# **机器人部署仓库根 config/workcell.yaml**（这里只放指针；本文件开头的
# `config:` 只描述清单 config: 里能写什么，不含 tcp / workspace）：
#   现场按 config/workcell.example.yaml（本包和部署仓库都带模板）复制出 config/workcell.yaml
#   tcp          默认目标 + 白名单
#   workspace    工作空间（笛卡尔限位框，只判 MCS 目标）
# 这几样是「这台机器在这个工位上长什么样」，换工位只改那份文件。
# 运动学参数（DH / 工具长度 / 轴方向）**不在配置里**：正解、逆解都由 PLC
# 完成，本包不做任何坐标换算。
#
# **清单 config:**（本文件描述的）：
#   语义开关（dof / supports_mcs / reject_zero_target）
#   传输调参（各项超时、队列深度、速度估算值）
# 这是「这个实例怎么跑」，不是「机器是什么」。
#
# 请求里给了 target_host / target_port 就以请求为准，留空才用 workcell.yaml
# 的目标。白名单也只在 workcell.yaml 里——它是唯一需要按机器改的值，
# 和目标地址放在一起才不会「改了一处忘了另一处」。

config:
  # ── 语义层 ───────────────────────────────────────────────────────────────
  # int, 必填，1..6
  # 本体的关节数，决定 ACS 请求的长度与 get_state(ACS) 返回的个数。
  # **没有默认值**：配错不会报错，只会静默截断/补零，所以缺失或越界直接让
  # INIT 失败。上限 6 = 协议线宽（固件按 6 个 int32 解析载荷）。
  # 关节名按 J1..J<dof> 自动生成，只用于日志。
  # 换本体时改这一行；MCS 的维度固定为 6，不受它影响。
  dof: 3

  # bool，默认 true
  # 本实例是否对外声称支持 MCS（笛卡尔）。设 false 时，coord_system=1 的请求
  # 会在发帧前被拒（transport_error=7）。现场确认 PLC 没有正解（FK）时关掉。
  supports_mcs: true

  # bool，默认 true
  # 拒绝「所有关节角全为 0」的目标。原因：agent 构造的空请求天然就是全零，
  # 放行等于「一句话让轴组冲回零位」。HOME 目标由 PLC 决定，不保证是全零。
  # 仅作用于 move；home 发送无载荷的原生 HOME。
  reject_zero_target: true

  # bool，默认 true
  # 关栈（Ctrl-C / rbnx shutdown）时，先给本进程建过链的每个目标发一次
  # POWER_OFF，再走 0x0A 关闭会话。默认开：否则「停止 Robonix」之后伺服仍然
  # 使能，现场再接触轴组时少一层保证。
  # 前提与代价：
  #   1. 不是急停，也不会中止在途运动；协议里没有 STOP。失能瞬间垂直轴可能
  #      下沉——这是 POWER_OFF 本身的性质。
  #   2. 只对**本进程真的连过**的目标发帧，不会为下电新建连接（PLC 已断电时
  #      新建连接只会卡在握手超时，把关栈拖住）。
  #   3. 每个目标最长等 power_timeout_s；失败只记日志，关闭流程照常走完。
  # 设为 false = 关栈只关会话、不动伺服（例如现场要求「停栈不能改变使能状态」）。
  shutdown_power_off: true

  # str，默认 "config/workcell.yaml"
  # 工位配置文件。相对路径的解析顺序：
  #   1. 绝对路径
  #   2. <部署仓库根>/<workcell_file>   ← 正常部署走这条
  #      部署根 = 从包根逐级向上、第一个含 robonix_manifest*.yaml 的目录
  #   3. $RBNX_INVOCATION_CWD/<workcell_file>  （当前 rbnx 设为部署清单目录）
  #   4. ./<workcell_file>（当前工作目录）
  #   5. <包根>/<workcell_file>                 ← 独立仓库开发 / 单测
  # 文件里的小节：tcp / workspace；HOME 位姿由 PLC 定义。
  # 找不到 / 读不懂都让 INIT 失败，不会退化成「不限位、地址为空」。
  # 改完要重启栈（INIT 时载入一次，不是每条命令都读文件）。
  workcell_file: "config/workcell.yaml"

  # ── 传输（由 hdu_cass_plc/link.py 校验）─────────────────────────────────
  # 目标地址、端口、白名单**不在这里**：它们在 workcell.yaml 的 tcp 小节，
  # 一处定义。这里写 allowed_hosts / default_port 会打 warning 并被忽略
  # （以 workcell.yaml 为准），不会让 INIT 失败。
  # 因为「两处各写一半」正是要避免的事。

  # float，单位秒
  connect_timeout_s: 3.0

  # float，单位秒
  # PING / READ_POS 的单次往返超时（真机 rtt ≈ 10 ms）。
  io_timeout_s: 3.0

  # float，单位秒
  # POWER_ON/OFF 的等待上限。固件要先等 ARM1_powerDone 才回 ACK，
  # 内部上限 20 s，所以默认 25 s。用 io_timeout(3 s) 打必然误判超时。
  # 必须 >= io_timeout_s，否则 INIT 失败。
  power_timeout_s: 25.0

  # float，单位秒
  # 单条请求等待同一 target 串行锁的最长时间（秒）；超时返回 transport_error=5。
  # 排队深度上限由 max_queue_depth 管。
  # PLC 单会话，同一时刻只能有一条命令在途。
  queue_timeout_s: 5.0

  # int，≥ 1
  max_queue_depth: 8

  # float, seconds, default: 0（不回收）
  # 空闲多久释放连接。0 = 常驻。**建议保持 0**：PLC 单连接，断开一次就少一次
  # 能用的机会，只有走完 0x0A 握手才会重新监听。
  idle_timeout_s: 0.0

  # float；以下速度**只用于估算 ACK 超时**，不改变机器实际速度。
  # 协议里没有速度字段（新命令集取消了 SET_PARAM），速度由 PLC 侧常量决定。
  # 真要做速度控制只能软件插补，那是设计变更，不是配置项。
  # move_speed_mm_s 只用于 **MCS** 目标的超时估算；ACS 目标直接用
  # unknown_move_timeout_s（关节角没有可比的「距离」）。
  move_speed_mm_s: 200.0
  # 已不参与任何估算（ACS 不再按角度估超时）。保留这个键只为兼容旧清单，
  # 写别的值不会报错，也不会改变行为。
  move_speed_deg_s: 90.0
  # 原生 HOME 的 ACK 等待上限；必须 > 0 且 >= io_timeout_s。
  home_timeout_s: 120.0

  # float，单位秒
  # 没有位置基准时（首次连接、刚重连）的 MOVE 等待上限。与固件
  # ARM1_tsWaitMov = 120000 周期一致。宁可等久一点，也不要误判超时。
  unknown_move_timeout_s: 120.0

  # float, seconds；建连失败后的冷却，期间一个 SYN 都不发。
  connect_backoff_s: 5.0

  # float, seconds；建连后 PING 不应答时，等多久重试一次（PLC 从断开到
  # 重新 Accept 之间有约 8 s 空窗）。0 = 不重试。
  reconnect_grace_s: 8.0
