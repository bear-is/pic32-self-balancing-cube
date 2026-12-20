#!/usr/bin/env python3
"""Build site/sim/index.html from tools/sim/: ui.html with app_head.js + scene.js + app_tail.js pasted in.

The physics and firmware port live in site/sim/core.js, the cube's meshes in site/sim/parts.js,
three.js r128 in site/sim/three.min.js. Run from the repository root: python3 tools/build_sim.py
"""
import pathlib
R = pathlib.Path(__file__).resolve().parent.parent
S = R / "tools" / "sim"
app = "".join((S / f).read_text(encoding="utf-8") for f in ("app_head.js", "scene.js", "app_tail.js"))
html = (S / "ui.html").read_text(encoding="utf-8").replace("/*APP*/", app)
(R / "site" / "sim" / "index.html").write_text(html, encoding="utf-8")
print("wrote site/sim/index.html")
