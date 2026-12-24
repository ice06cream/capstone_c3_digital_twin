# Python_Scripts

存放全部 Python 脚本（T3/T4 已落地，T5 起按 WBS 逐步补齐）：

- `layout_generator.py`（P1/R1 · T3）：生成 `CAD_Models/factory_layout.dxf`、`Output_Data/logs/cad_update_audit.json`、`Documentation/evidence/layout_preview.svg`
- `dxf_extractor.py`（P2/R2 · T4）：从 DXF XDATA 提取 `Output_Data/factory_data.json` 并输出 `Output_Data/logs/extraction_audit.json`
- `domain_model.py`（P2/R2 · T4）：领域数据模型与几何工具（可 import）
- `factory_rules.py`（P2/R2 · T4）：工厂规则与阈值的单一来源（可 import / 直接运行查看规则摘要）

约定：每个脚本可独立运行、含中文注释、文件名 lower_snake_case；GUI 相关文件放在 `gui/` 子目录；数据规范与文件名对应关系见 `Documentation/data_spec.md`。
