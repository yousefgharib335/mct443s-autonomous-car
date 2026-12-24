"""Draw the running ROS 2 nodes and topics (like rqt_graph) to ros2_node_graph.png.
Run inside the container while the car's launch file runs:
    python3 /root/auto/bench/ros_graph.py"""
import subprocess, re
from pathlib import Path
nodes = [n for n in subprocess.run(["ros2", "node", "list"], capture_output=True, text=True).stdout.split()
         if n not in ("/command", "/fake_lane") and not n.startswith("/_ros2cli")]
edges = set()
for node in nodes:
    info = subprocess.run(["ros2", "node", "info", node], capture_output=True, text=True).stdout
    section = None
    for line in info.splitlines():
        s = line.strip()
        if s.endswith(":") and not s.startswith("/"):
            section = s[:-1]
            continue
        m = re.match(r"(/[\w/]+): (\S+)", s)
        if not m or m.group(1) in ("/parameter_events", "/rosout") or "/_action" in m.group(1):
            continue
        if section == "Subscribers":
            edges.add((m.group(1), node, m.group(2)))
        elif section == "Publishers":
            edges.add((node, m.group(1), m.group(2)))
lines = ['digraph G {', 'rankdir=LR; node [fontname="Helvetica"];']
for n in nodes:
    lines.append(f'"{n}" [shape=ellipse, style=filled, fillcolor="#cfe2ff"];')
topics = {e[0] for e in edges if e[0] not in nodes} | {e[1] for e in edges if e[1] not in nodes}
for t in topics:
    lines.append(f'"{t}" [shape=box, style=filled, fillcolor="#f8f9fa"];')
for a, b, kind in sorted(edges):
    lines.append(f'"{a}" -> "{b}";')
lines.append("}")
out = Path(__file__).resolve().parent.parent / "ros2_node_graph"
out.with_suffix(".dot").write_text("\n".join(lines))
subprocess.run(["dot", "-Tpng", "-Gdpi=150", str(out.with_suffix(".dot")), "-o", str(out.with_suffix(".png"))], check=True)
print(f"Saved {out.with_suffix('.png')} ({len(nodes)} nodes, {len(topics)} topics)")
