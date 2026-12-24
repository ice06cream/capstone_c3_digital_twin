# 交付物索引（H57 今晚可交成一串链接）

> 用法：GitHub 仓库建好后，把 `待补` 换成实际链接；H57 今晚只需要“仓库链接 + WBS 截图 + 角色分工表”，可直接复制下面“提交文案”发到提交入口/群里。  
> 当前（2026-12-24）：GitHub 空仓库已创建：<https://github.com/ice06cream/capstone_c3_digital_twin>；本地骨架、README、WBS 截图、角色分工表已就绪，按第 0 节把文件上传进去即可。  
> 最终 W16（H63）前仍按 H57 要求补 ZIP + Capstone Report PDF（双语标题 + Prompt Log）。

## 0. 还没有 GitHub 链接时，先做这 4 步

1. **仓库已创建**：<https://github.com/ice06cream/capstone_c3_digital_twin>（Public，空仓库，默认分支 `main`）。本机文件夹仍叫 `Capstone_GroupX/`（只是本地目录名，不用改）。  
2. 在仓库首页 Quick setup 框里点蓝色链接 **uploading an existing file**（或 **Add file → Upload files**）。  
3. 打开本机 `C:\Users\DingQian\Documents\Default Project\Capstone_GroupX`，选中里面的 **四个目录（`CAD_Models`、`Python_Scripts`、`Output_Data`、`Documentation`）和 `README.md`** 一起拖进上传框（不要把外层的 `Capstone_GroupX` 文件夹拖进去，否则会多套一层；`wbs.png` 必须在 `Documentation/` 下）→ 等上传完 → Commit message 填 `chore: add H57 project plan package` → **Commit changes**。  
4. 打开仓库确认顶层直接看到这四个目录 + README，且目录名一字不差：`CAD_Models/`、`Python_Scripts/`、`Output_Data/`、`Documentation/`；README 里的仓库链接已填好，直接复制下面文案提交。

> 如果今晚来不及建仓库：根目录已备好临时备份 `Capstone_GroupX_h57_plan.zip`（与当前文件夹一致，约 888 KB），可先发老师确认；但 H57 要求仓库链接，最终仍要补 GitHub。  
> 说明：本机当前没有 `git` 命令，用 GitHub 网页拖拽上传最省事；后续装 Git 后再用命令行推送。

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
| H57 今晚 | GitHub 仓库（四目录一字不差）+ README | 仓库根目录 | 本地骨架已建；**待建远端仓库并上传** |
| H57 今晚 | WBS 截图（≥8 任务 + 4 里程碑 + 工时） | `Documentation/wbs.png` | **已生成**（源文件 `Documentation/wbs.html`，12 任务 / 4 里程碑 / 50h） |
| H57 今晚 | 角色分工表 | `Documentation/team_roles.md` | 已填：人人人人人组；郭 P1/R1、全 P2/R2、李 P3/R3、王 P4/R4、丁 P5/R5（组长） |
| H57 今晚 | Project 看板（可选） | GitHub Projects | 待建（建仓库后按 `wbs.md` 建列与卡片） |
| W15–W16 | 工厂布局 DXF + audit | `CAD_Models/factory_layout.dxf`、`Output_Data/logs/cad_update_audit.json` | 待实现（T3） |
| W15–W16 | 数据提取结果 | `Output_Data/factory_data.json` | 待实现（T4） |
| W15–W16 | 导航与 A\* 工艺路线 | `Output_Data/robot_path.csv`、`process_route_astar.csv`、日志 | 待实现（T5/T6） |
| W15–W16 | MQTT 与重规划证据 | `Output_Data/mqtt_session.json`、`sensor_log.csv`、`reroute_log.csv`、`logs/*` | 待实现（T7/T8） |
| W15–W16 | 控制台与验证 | `Python_Scripts/dashboard.py`、`validate_system.py`、`validation_report.txt`、`Documentation/evidence/*` | 待实现（T9–T11） |
| W16 H63 前 | ZIP 提交包 | 全部 `.py` + DWG/DXF + 文档 | 待打包（T12） |
| W16 H63 前 | Capstone Report PDF（双语标题 + Prompt Log） | `Documentation/capstone3_report.pdf` | 待生成（T12） |

## 3. 最终 ZIP 自检

- [ ] 顶层四目录：`CAD_Models/`、`Python_Scripts/`、`Output_Data/`、`Documentation/`（一字不差）
- [ ] 所有 `.py` 可独立运行、含中文注释、文件名 lower_snake_case
- [ ] `mqtt_session.json` 记录 `broker_mode`、`host`、`port`、`pub_count`、`recv_count`、`qos`、`duration_s`
- [ ] 验证报告写的是本组真实跑出的通过/失败数（不照抄参考站点结论；参考快照为 58/78 FAIL）
- [ ] `mqtt_session.json` 的 `broker_mode=embedded`（已确认够用），且 `pub_count == recv_count`
- [ ] 报告 PDF 含双语标题与 Prompt Log
- [ ] 账号密码/敏感信息未进入仓库
