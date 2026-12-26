#!/usr/bin/env python3
"""Regenerate swerve_vehicle_mhe acados C code with cond_N = horizon (MHE 路线 A).

位置：WSL 仓库 tools/mhe_codegen_condn.py（板端留档副本 report_2026-12-25_mpc_mhe/tools/）。
执行（必须在 WSL，且 acados_template/casadi/t_renderer 都在 WSL venv 环境里）：

  cd ~/myk/27_engibot_k2
  $HOME/myk/.venvs/swerve-mpc/bin/python tools/mhe_codegen_condn.py

可选环境变量：
  MHE_COND_N=20     # 覆盖 qp_solver_cond_N（默认 = horizon，即不做 partial condensing）
  MHE_HORIZON=20    # 窗口区间数（路线 B 缩窗时改这里；同时要改板端 C++ 的 horizon_steps）

脚本行为：
  1) 生成到 generated/swerve_vehicle_mhe.new/（不破坏旧目录）
  2) 成功后把旧目录改名为 generated/swerve_vehicle_mhe.bak/，new 改名为 generated/swerve_vehicle_mhe/
  3) 失败则清理 .new 并抛错，旧目录保持不变
"""
import argparse
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]          # .../27_engibot_k2
GEN_DIR = ROOT / "src/Controller/swerve/swerve_vehicle_mhe/generator"
sys.path.insert(0, str(GEN_DIR))
os.environ.setdefault("ACADOS_SOURCE_DIR", str(Path.home() / "myk/deps/acados-v0.6.0"))

import vehicle_mhe_codegen as g  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--horizon", type=int, default=int(os.environ.get("MHE_HORIZON", "20")))
    args = ap.parse_args()

    from acados_template import AcadosOcpSolver, utils

    renderer = utils.get_tera_exec_path()
    if not Path(renderer).is_file() or not utils.is_tera_version_sufficient(
            renderer, utils.TERA_DEFAULT_VERSION):
        raise RuntimeError("未找到匹配的本地 acados t_renderer：%s" % renderer)
    utils.get_tera = lambda: renderer

    gen_root = GEN_DIR.parent / "generated"
    out = gen_root / "swerve_vehicle_mhe"
    tmp = gen_root / "swerve_vehicle_mhe.new"
    bak = gen_root / "swerve_vehicle_mhe.bak"
    if tmp.exists():
        shutil.rmtree(tmp)
    tmp.mkdir(parents=True)

    cond_n = os.environ.get("MHE_COND_N", "").strip()
    print("[regen] horizon=%d cond_N=%s renderer=%s" % (args.horizon, cond_n or "=horizon", renderer))
    try:
        ocp = g.build_ocp(tmp, horizon=args.horizon)
        ocp.code_gen_options.json_file = "acados_ocp_swerve_vehicle_mhe.json"
        AcadosOcpSolver.generate(ocp)
        g.write_model_header(tmp / "model.hpp")
    except Exception:
        shutil.rmtree(tmp, ignore_errors=True)
        raise

    if bak.exists():
        shutil.rmtree(bak)
    if out.exists():
        out.rename(bak)
    tmp.rename(out)
    print("[regen] OK -> %s（旧目录备份在 %s）" % (out, bak))


if __name__ == "__main__":
    main()
