# worklog —— 板端工作留痕

> 目的：在 `27_engibot_k2` 仓库内留下**可追溯的动作记录**（谁/何时/为什么/改了哪/怎么验证/怎么回退）。
> 规则：
> 1. 每天一个文件：`worklog/YYYY-MM-DD.md`，只追加/更新当天条目。
> 2. 每条动作至少包含：`时间 / 动作 / 依据或背景 / 改动文件 / 验证结果 / 回退方式 / 待办`。
> 3. **只记录文字**（路径、命令、结论、数字）。图片、CSV 录波、测试日志、构建日志、导出物等一律放 `worklog/attachments/`，该目录已被 `.gitignore` 忽略，**不进 git**；需要长期保存请另行备份。
> 4. 代码改动与 worklog 分开提交：代码提交一次，worklog 提交一次（见各自 git log）；临时脚本可放 `worklog/attachments/`。
> 5. 关联的大报告在 `report_2026-12-25_mpc_mhe/`（`REPORT.md`、`ANALYSIS_METHOD.md`、`MHE_FIX_ANALYSIS.md`；其中 `figures/`、`data/` 同样被 `.gitignore` 忽略，仅本地归档）。
