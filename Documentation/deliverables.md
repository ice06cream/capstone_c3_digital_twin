# 交付物索引（H57 今晚可交成一串链接）

> 用法：GitHub 仓库建好后，把 `待补` 换成实际链接；H57 今晚只需要“仓库链接 + WBS 截图 + 角色分工表”，可直接复制下面“提交文案”发到提交入口/群里。  
> 当前（2026-12-24）：GitHub 仓库已创建并上传 H57 材料：<https://github.com/ice06cream/capstone_c3_digital_twin>；本地项目已迁至 `D:\CAD作业\Capstone_GroupX`，T3 工厂布局（37/37 审计）、T4 数据提取（32/32 审计）、T5 运动学（7/7 检查）与 Dijkstra 场内导航（16/16 检查）、T6 A* 工艺路线（17/17 检查）、T7 MQTT 传输（16/16 自测）、T8 告警 + 热区排除 + 全任务重规划（21/21 检查，MQTT 任务会话 18/18）已在本地通过，下一步把 T3–T8 新增/修改文件上传到仓库。  
> 最终 W16（H63）前仍按 H57 要求补 ZIP + Capstone Report PDF（双语标题 + Prompt Log）。

## 0. 还没有 GitHub 链接时，先做这 4 步

1. **仓库已创建并已上传 H57 材料**：<https://github.com/ice06cream/capstone_c3_digital_twin>（Public，默认分支 `main`，当前 2 个 commit）。本机项目位于 `D:\CAD作业\Capstone_GroupX\`。  
2. 后续更新（T3 布局 + T4 提取 + T5 运动学/导航 + T6 A* 工艺路线 + T7 MQTT 传输 + T8 告警/热区排除/重规划等新增与修改文件）：在仓库首页点 **Add file → Upload files**。  
3. 打开本机 `D:\CAD作业\Capstone_GroupX`，选中里面的 **四个目录（`CAD_Models`、`Python_Scripts`、`Output_Data`、`Documentation`）和 `README.md`** 一起拖进上传框（不要把外层的 `Capstone_GroupX` 文件夹拖进去，否则会多套一层；仓库里已有的同名文件会被新版本覆盖，属预期）→ 等上传完 → Commit message 填 `feat: add T3-T8 layout, extractor, kinematics, dijkstra paths, astar route, mqtt transport and alarm rerouting` → **Commit changes**。  
4. 打开仓库确认顶层仍是 4 个目录 + README，且目录名一字不差：`CAD_Models/`、`Python_Scripts/`、`Output_Data/`、`Documentation/`；重点核对新文件已出现：`Python_Scripts/alarm_reroute.py`、`Output_Data/sensor_log.csv`、`Output_Data/reroute_log.csv`、`Output_Data/logs/events.json`、`logs/reroute_paths.json`、`logs/mission_summary.json`、`logs/robot_position_log.csv`；仓库里不应出现 `__pycache__/` 或 `.pyc`。

> H57 备份包：`D:\CAD作业\Capstone_GroupX_h57_plan.zip`（H57 快照，约 900 KB，不再随 T3–T8 更新；最终 ZIP 由 T12 重新打包）。  
> 说明：本机当前没有 `git` 命令，用 GitHub 网页拖拽上传最省事；后续如安装 Git 可改用命令行推送。

## 1. H57 今晚提交文案（模板）

```text
组名：人人人人人组
组长：丁（P5/R5）
项目：C3 数字孪生车间（箱体加工数字孪生）
成员与岗位：郭 P1/R1、全 P2/R2、李 P3/R3、王 P4/R4、丁 P5/R5（组长）
仓库链接：https://github.com/ice06cream/capstone_c3_digital_twin
WBS 截图：https://github.com/ice06cream/capstone_c3_digital_twin/blob/main/Documentation/wbs.png
角色分工表：https://github.com/ice06cream/capstone_c3_digital_twin/blob/main/Documentation/team_roles.md
说明：12 个任务 + 4 个里程碑 + 50h；第三版 5 岗 P1–P5 一人一岗，文档/测试由 AI 承担；完整计划见仓库 README。
```

> 上传完成后，分别打开上面两个 `blob/main/...` 链接，确认能预览图片 / 看到分工表即可。如果打不开，检查默认分支是否为 `main`，或文件是否确实在 `Documentation/` 下。

## 2. 交付物清单与落位

| 阶段 | 交付物 | 仓库位置 | 状态 |
|---|---|---|---|
| H57 今晚 | GitHub 仓库（四目录一字不差）+ README | 仓库根目录 | **已建并上传 H57 材料**：<https://github.com/ice06cream/capstone_c3_digital_twin> |
| H57 今晚 | WBS 截图（≥8 任务 + 4 里程碑 + 工时） | `Documentation/wbs.png` | **已生成**（源文件 `Documentation/wbs.html`，12 任务 / 4 里程碑 / 50h） |
| H57 今晚 | 角色分工表 | `Documentation/team_roles.md` | 已填：人人人人人组；郭 P1/R1、全 P2/R2、李 P3/R3、王 P4/R4、丁 P5/R5（组长） |
| H57 今晚 | Project 看板（可选） | GitHub Projects | 待建（建仓库后按 `wbs.md` 建列与卡片） |
| W15–W16 | 工厂布局 DXF + audit（T3） | `Python_Scripts/layout_generator.py`、`CAD_Models/factory_layout.dxf`、`Output_Data/logs/cad_update_audit.json`、`Documentation/evidence/layout_preview.png` | **已完成**：37/37 检查 PASS、DXF audit 0 错误；待上传 GitHub |
| W15–W16 | 数据提取结果（T4） | `Python_Scripts/dxf_extractor.py`、`domain_model.py`、`factory_rules.py`、`Output_Data/factory_data.json`、`Output_Data/logs/extraction_audit.json` | **已完成**：32/32 检查 PASS、60/60 实体几何一致、21/21 传感器关联、13/13 任务引用一致；待上传 GitHub |
| W15–W16 | 运动学 + Dijkstra 场内导航 + RAPID（T5） | `Python_Scripts/kinematics.py`、`path_planner.py`、`Output_Data/robot_path.csv`、`Output_Data/robot_program.mod`、`Output_Data/logs/kinematics_validation.json`、`paths_initial.json`、`paths_final.json`、`planner_stats.json` | **已完成**：运动学 7/7 PASS（30/30 往返、6/6 不可达拒绝、7/7 装载口）；路径 16/16 PASS（13/13 条 Dijkstra 路径、实际 62 航点、最小间隙 78.320 mm、最大绕行比 1.322、总长 45677.507 mm）；RAPID 62/62 航点一致；待上传 GitHub |
| W15–W16 | A\* 工艺路线 / 加工顺序优化（T6） | `Python_Scripts/process_route_astar.py`、`Output_Data/process_route_astar.csv`、`Output_Data/logs/process_route_audit.json` | **已完成**：17/17 检查 PASS；基线 T01→T13 总长 82,452.927 mm → A* 总长 72,338.040 mm，节省 10,114.887 mm（12.267%）；A* 展开 2,355 / 生成 3,410 个状态；独立 DP 最优值 72,338.040 mm 一致；A* 不用于场内寻路；待上传 GitHub |
| W15–W16 | MQTT 传输与消息规范（T7） | `Python_Scripts/mqtt_transport.py`、`Documentation/mqtt_spec.md` | **已完成**：T7 自测 16/16 检查 PASS（`--no-write` 可复跑、不写文件）；embedded MQTT 3.1.1 + paho 真实 TCP，发布 26（21 传感器 + 5 位姿）/ 接收 26，lost=0、duplicate=0、mismatch=0，22 个唯一主题，QoS 1；T8 之后 `Output_Data/mqtt_session.json` 为 T8 任务会话证据（见下一行）；待上传 GitHub |
| W15–W16 | 告警、热区排除与全任务重规划（T8） | `Python_Scripts/alarm_reroute.py`、`Python_Scripts/factory_rules.py`（新增 `ALARM_REROUTE_RULES`）、`Python_Scripts/path_planner.py`（`extra_blockers`）、`Output_Data/sensor_log.csv`、`reroute_log.csv`、`logs/events.json`、`logs/reroute_paths.json`、`logs/mission_summary.json`、`logs/robot_position_log.csv`、`Output_Data/mqtt_session.json` | **已完成**：21/21 检查 PASS；2 条告警（ALM-01 CNC_02 超温 84.0 °C、ALM-02 CNC_04 fault）、热区 200 mm 持续隔离、2 轮 revision 各 13 条 Dijkstra 重算（A* 不参与寻路）、RR-01～RR-10（改派 6 + 热区避让 4）、最终总长 49,942.438 mm / 67 航点、最小间隙 78.446 mm、最大绕行比 1.269、热区最小距离 0.783 mm；MQTT 任务会话 18/18 PASS（155/155，24 个唯一主题，`evidence_valid=true`）；待上传 GitHub |
| W15–W16 | 控制台与验证 | `Python_Scripts/dashboard.py`、`validate_system.py`、`validation_report.txt`、`Documentation/evidence/*` | 待实现（T9–T11） |
| W16 H63 前 | ZIP 提交包 | 全部 `.py` + DWG/DXF + 文档 | 待打包（T12） |
| W16 H63 前 | Capstone Report PDF（双语标题 + Prompt Log） | `Documentation/capstone3_report.pdf` | 待生成（T12） |

## 3. 最终 ZIP 自检

- [ ] 顶层四目录：`CAD_Models/`、`Python_Scripts/`、`Output_Data/`、`Documentation/`（一字不差）
- [ ] 所有 `.py` 可独立运行、含中文注释、文件名 lower_snake_case
- [ ] `mqtt_session.json` 记录 `broker_mode`、`host`、`port`、`pub_count`、`recv_count`、`qos`、`duration_s`、`mission_duration_s`、`sensor_rows`、`alarm_events`、`reroute_events`、`ts`
- [ ] 验证报告写的是本组真实跑出的通过/失败数（不照抄参考站点结论；参考快照为 58/78 FAIL）
- [x] `mqtt_session.json` 的 `broker_mode=embedded`（已确认够用）、`session_kind=mission_t8`、`evidence_valid=true`，且 `pub_count == recv_count`（T8 实测 155/155，lost=0、duplicate=0、mismatch=0；T7 自测 26/26 可用 `mqtt_transport.py --no-write` 复现）
- [x] `sensor_log.csv` / `reroute_log.csv` 纳入真实告警与重规划记录：`alarm_events=2`、`reroute_events=10`（10 条 RR 记录，2 条重规划批次消息 RB-01/RB-02），不再为 0；84 行传感器日志、67 行机器人位姿日志、`mission_summary.json` 21/21 PASS
- [ ] 报告 PDF 含双语标题与 Prompt Log
- [ ] 账号密码/敏感信息未进入仓库
