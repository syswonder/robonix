# 多人服务器部署

当前版本为 **0.2.0**，同时提供两套电梯体系与独立服务端 loopback 接口：

```text
电梯 Robonix → 服务器 127.0.0.1:25577 → 电梯控制器 / 原生移动轿厢电梯
机器人 Robonix → 客户端 127.0.0.1:25576 → 机器人感知与移动
```

两套电梯体系共用服务端接口，无需额外的 Minecraft 客户端：

1. **红石控制器体系**（`robonix_minecraft:elevator_controller`）：输出 0/15 红石信号驱动相邻或布线连接的命令方块，并支持 `door_region` 真实方块门状态查询（`elevator_controller_get`、`elevator_controller_set`）。
2. **原生移动轿厢体系**（`robonix_minecraft:elevator_station`）：同一 `(X, Z)` 列竖直对齐注册为多楼层井道，由服务端 tick 驱动轿厢平稳升降并带防夹检测（`elevator_list`、`elevator_status`、`elevator_call`、`elevator_door`、`elevator_move`），游戏内提供 `/robonix_elevator` 命令与可点击楼层面板。井道生成与改建（`build`、`rename_floor`、`resize` 以及 Shift+右键一键生成井道）要求 OP 2（Shift+右键亦允许创造模式）。

服务端接口只绑定 loopback，不提供任意命令或 RCON；同机电梯进程直接连接，跨主机可使用 SSH 本地端口转发。端口由服务器进程的 `RBNX_MINECRAFT_ELEVATOR_PORT` 指定（默认 `25577`），设为 `0` 禁用。设施区块须保持加载和 tick（服务端不会强制加载或生成未加载区块）。

## 安装

1. 使用 Minecraft Java 1.20.4、Forge 49.2.0；本包构建和运行使用 Java 17。

2. 在本包目录构建：

   ```bash
   ./gradlew build test compileGameTestJava
   ```

3. 正常停服保存，将 `build/libs/robonix_minecraft-0.2.0.jar` 放入服务器的 `mods/`，以及参与此场景的 Forge 客户端的 `mods/`。建议两端使用同一次构建的 jar；旧版备份后移出 `mods/`。Mod 保留 Forge 通道协议 2，独立服务端 TCP 接口不受客户端会话影响。

4. 使用红石控制器方案时，在服务器 `server.properties` 中设置 `enable-command-block=true`，再启动服务器。电梯 adapter 配置 `elevator_mod_host` 和 `elevator_mod_port`（默认 `127.0.0.1` / `25577`），机器人客户端接口仍使用 `25576`。

5. 直接服务端控制不借用任何玩家权限；本地接口仅接受本机连接。只有使用旧 Forge 客户端转发控制时，才需要该玩家至少 OP 2。

机器人需要感知和移动时才启动游戏客户端。可通过启动器加入，或运行开发客户端：

```bash
DISPLAY=:48 MC_HOST=127.0.0.1 MC_PORT=25565 MC_USERNAME=robonix_agent \
  ./scripts/run-client.sh
```

`DISPLAY` 应替换为本机可用的显示器；`MC_HOST` 是多人游戏服务器地址。脚本的离线用户名适用于已配置为离线模式的服务器；使用正版验证的服务器应通过已登录账号的 Forge 启动器加入。

## 检查连接

独立服务器启动、服务端 `25577` 监听后，读取一个已放置控制器（坐标替换为场景实际值）：

```bash
python3 scripts/elevator_controller.py get --pos 4 64 1
python3 scripts/elevator_controller.py pulse --pos 4 64 1
python3 scripts/elevator_controller.py off --pos 4 64 1
```

`get` 返回服务端 `game_time`、控制器输出、玩家和可选门状态。`pulse` 复位后按服务器游戏 tick 产生脉冲，触发相邻命令方块。服务器不存在该 Mod、区块未加载或目标不是控制器时会报错。

控制器和轿厢附近区块应保持加载。运输命令方块须为「脉冲、无条件、需要红石」，限定机器人身份与来源轿厢区域，并保持执行记录 `UpdateLastExecution:1b`。红石回执只表示输出已设置，实际到站需按[控制器说明](elevator-controller.md)检查真实反馈。
