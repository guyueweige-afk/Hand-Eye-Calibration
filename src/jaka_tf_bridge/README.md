# jaka_tf_bridge

只读方式通过JAKA TCP/IP 10001端口获取机械臂实际末端位姿，并发布：

- TF：`jaka_base -> jaka_flange`
- PoseStamped：`/jaka/flange_pose`
- 查询往返延时：`/jaka/query_latency_ms`

默认要求：

- `current_user_id = 0`
- `current_tool_id = 0`

节点不会发送任何运动指令。
