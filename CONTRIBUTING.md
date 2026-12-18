# 参与贡献

欢迎提交 Issue 和 Pull Request 改进识别鲁棒性、标定流程或控制算法。

## 提交前离线检查

无需连接真实相机、Arduino 控制板或激光器即可在 Windows PowerShell 中运行全套离线检查：

```powershell
python -B -X utf8 main_laser_system.py --self-test
python -B -X utf8 vision_shapes.py --demo --headless
python -B -X utf8 -m unittest discover -s tests -v
```

## 注意事项

- **平台限制**：`main_laser_system.py` 使用了 Windows 标准库 `msvcrt` 进行控制台键盘辅助响应，当前仅在 Windows 下运行；纯视觉模块 `vision_shapes.py` 可跨平台运行。
- **标定与隐私数据**：请勿将个人标定文件 `calibration.json`、调试图片 `debug_*` 或试验日志 `pointing_trials.jsonl` 提交到仓库（已在 `.gitignore` 中排除）。
- **测试范围说明**：`tests/` 目录覆盖当前主干的标定上下文管理、采样稳定性与强光晕/多色纸片测量（共 24 项单元测试）。早期针对旧版控制接口编写的遗留测试未纳入当前 CI。
