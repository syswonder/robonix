"""CASS 控制柜语义层原语（gRPC + MCP）。

入口在 :mod:`hdu_cass_plc.main`。五条契约的 mode 都是 ``rpc``；传输上
get_state / move / home 同时提供 gRPC 与 MCP，power_on / power_off 只提供 MCP。

本包只认坐标与单位；AA55 帧、CRC、载荷编解码全部在
:mod:`hdu_cass_plc.plc_sdk` 里（协议标准件，只读不改），连接管理在
:mod:`hdu_cass_plc.link`，同进程直调，不经过任何网络跳转。
坐标换算（正解 / 逆解）在 PLC 里，本包不做运动学计算。
"""

__all__ = []
