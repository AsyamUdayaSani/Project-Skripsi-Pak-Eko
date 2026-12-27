import time
import rclpy

# Hapus isi set ini jika ingin menampilkan /rosout dan /parameter_events juga
SKIP_TOPICS = {"/rosout", "/parameter_events"}

rclpy.init()
node = rclpy.create_node("graph_exporter")
end = time.time() + 2.0
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)

nodes = sorted(set(node.get_node_names_and_namespaces()))
lines = [
    "digraph rosgraph {",
    "  rankdir=LR;",
    '  node [fontname="DejaVu Sans", fontsize=10];',
]
edges = set()
topics = set()
active_nodes = []

for name, ns in nodes:
    if name == "graph_exporter" or name.startswith("_ros2cli"):
        continue
    full = f"{ns.rstrip('/')}/{name}" if ns != "/" else f"/{name}"
    active_nodes.append(full)
    for topic, _ in node.get_publisher_names_and_types_by_node(name, ns):
        if topic in SKIP_TOPICS:
            continue
        topics.add(topic)
        edges.add((full, f"t:{topic}"))
    for topic, _ in node.get_subscriber_names_and_types_by_node(name, ns):
        if topic in SKIP_TOPICS:
            continue
        topics.add(topic)
        edges.add((f"t:{topic}", full))

for n in sorted(active_nodes):
    lines.append(f'  "{n}" [shape=ellipse, label="{n}"];')
for t in sorted(topics):
    lines.append(f'  "t:{t}" [shape=box, label="{t}"];')
for src, dst in sorted(edges):
    lines.append(f'  "{src}" -> "{dst}";')
lines.append("}")

with open("rosgraph.dot", "w") as f:
    f.write("\n".join(lines) + "\n")

print(f"Selesai: {len(active_nodes)} node, {len(topics)} topik, {len(edges)} koneksi -> rosgraph.dot")
node.destroy_node()
rclpy.shutdown()
