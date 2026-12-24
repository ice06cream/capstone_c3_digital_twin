# Prompt Log（AI 使用记录）

> 规则：从第一次使用 AI 起记录；每次写清“问了什么 → AI 给了什么 → 人工检查/采纳/修改了什么 → 证据在哪”。  
> 提交前将本文件内容整理进 Capstone Report PDF（H57 要求报告含 Prompt Log）。  
> 密码、账号、个人隐私不要写进 Prompt Log。

| 日期 | 使用人 / 岗位 | 工具 | 提示词（Prompt）要点 | AI 输出要点 | 人工检查 / 采纳 / 修改 | 证据（截图/文件） |
|---|---|---|---|---|---|---|
| 2026-12-24 | 组长 | opencode | 我们是任务三（C3），请对照 H57 项目规划与《第三版》分工表，梳理 C3 数字孪生项目计划与分工 | 生成 C3 图解 HTML、第三版 5 岗→C3 映射、11 任务 WBS 草案（后被参考站点口径升级为 v0.2） | 采纳框架；核对第三版口径；WBS 待组内确认 | `c3-digital-twin-eli5.html`、`c3_wbs_draft.md` |
| 2026-12-24 | 组长 | opencode | 参考站点 https://cad.qr4t.cn/capstone/ 可以作为参考，请拆解 task3 对 C3 的要求并更新计划 | 提取参考：7 机 / 21 传感器 / 7 障碍 / 13 任务；Dijkstra 导航 vs A\* 工艺路线；MQTT 告警重规划；12 任务 / 4 里程碑 / 50h WBS v0.2；提醒参考验证快照 58/78 FAIL、GUI 默认不启动 MQTT | 采纳参考结构与验收口径；标注“参考样例非老师标准”；删除原“甘特图/最大完工时间”猜测；待老师确认规模与算法口径 | `c3_reference_alignment.md`、`c3_wbs_draft.md`（v0.2）、`c3-digital-twin-eli5.html` |
| 2026-12-24 | 组长 | opencode | 我们是五人小组，我是组长，项目对象是箱体，交付物可以是一串链接和脚本；Broker 是什么、不同选项有什么区别和影响？ | 解释 Broker=MQTT 消息中转站；比较内嵌 broker / 本机 Mosquitto / 老师提供 / 公共测试 / 云平台 / NullPublisher 回放；建议一套代码三种模式，默认内嵌自测 + 外部 broker 可选；给出问老师的三句话 | 采纳 Broker 三模式建议；项目对象改为箱体；交付物按链接索引整理；Broker 最终方式待老师确认 | `c3_mqtt_broker_guide.md`、`Capstone_GroupX/Documentation/mqtt_spec.md` |
| 2026-12-24 | 组长 | opencode | 固定 5 人 P1=R1…P5=R5，Broker 用够用的方案，暂无 GitHub 仓库链接；请搭建本地仓库骨架与可交材料 | 建 `Capstone_GroupX/` 四目录骨架、README、角色分工表、WBS 截图、交付物链接索引与 Prompt Log 模板；Broker 确认默认 embedded 够用 | 本地骨架、WBS 截图（wbs.png）、角色表、交付索引已建；组名/成员/组长已填；GitHub 仓库待建；代码按 WBS 分阶段实现 | `Capstone_GroupX/`、`Documentation/wbs.png`、`Documentation/deliverables.md`、`Documentation/team_roles.md` |
| 2026-12-24 | 组长（丁，兼 P5/R5） | opencode | 确认布局按参考规模、箱体先按“CNC 可直接去成品”口径；开始写 P1/T3 的 `layout_generator.py`，生成 `factory_layout.dxf` 与审计 JSON | 新建独立可运行的 `layout_generator.py`（中文注释）：7000×6000 mm、7 机 / 7 装载口 / 21 传感器 / 7 障碍 / 13 任务点 / 3 通道；GB/T 图层、A4 横向 Layout1 与标题栏；XDATA AppID `C3_FACTORY`；输出审计 JSON 与 SVG/PNG 预览 | AI 生成并本地运行通过：37/37 检查 PASS、DXF audit 0 错误；布局尺寸/编号/阈值与参考口径一致待 P2 提取复核；预览图人工查看无重叠 | `Python_Scripts/layout_generator.py`、`CAD_Models/factory_layout.dxf`、`Output_Data/logs/cad_update_audit.json`、`Documentation/evidence/layout_preview.png`、`Documentation/evidence/layout_preview.svg` |
| 2026-12-24 | 全（P2/R2） | opencode | 继续 T4：从 `factory_layout.dxf` 的 XDATA 提取生成 `factory_data.json`，落实 21/21 传感器-机台关联与工厂规则/阈值单一来源 | 新建 `dxf_extractor.py`、`domain_model.py`、`factory_rules.py`（中文注释、可独立运行）；解码 `C3_FACTORY` 分段 JSON，输出 `factory_data.json` 与 `extraction_audit.json`；温度 70/80 °C、振动 4.5/7.0 mm/s 规则集中管理 | AI 生成并本地运行通过：32/32 检查 PASS；回读 JSON 核对 60/60 核心实体几何与 XDATA 一致、80/80 含标签解码、21/21 传感器关联、13/13 任务引用一致、字段全部 lower_snake_case；布局复核以实际提取结果为准 | `Python_Scripts/dxf_extractor.py`、`domain_model.py`、`factory_rules.py`、`Output_Data/factory_data.json`、`Output_Data/logs/extraction_audit.json` |
|  |  |  |  |  |  |  |

## 记录小技巧

- 提示词写“要点”即可，但保留关键约束（如“A\* 不用于场内寻路”“箱体每件都走 CMM 吗”）。
- AI 输出后至少做一次人工核对：数字、文件名、口径是否与老师要求一致；把核对结果写进“人工检查”列。
- 证据列写相对路径（如 `Documentation/wbs.png`）或截图文件名；最终报告附上对应截图。
