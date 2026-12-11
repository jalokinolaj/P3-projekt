import json
import matplotlib.pyplot as plt

# Load your JSON data (or paste the dictionary directly)
with open("data/adjacency_list.json", "r") as f:
    data = json.load(f)

coords = data["node_coordinates"]
adj = data["adjacency_list"]

fig, ax = plt.subplots(figsize=(11, 9))

# 1. Draw edges and cost labels
drawn_edges = set()
for u, neighbors in adj.items():
    r1, c1 = coords[u]
    for v, info in neighbors.items():
        edge_key = tuple(sorted([u, v]))
        if edge_key not in drawn_edges:
            drawn_edges.add(edge_key)
            r2, c2 = coords[v]
            ax.plot([c1, c2], [r1, r2], color="#7f8c8d", linewidth=2, zorder=1)
            
            # Place edge cost in the midpoint
            mid_c, mid_r = (c1 + c2) / 2, (r1 + r2) / 2
            ax.text(
                mid_c, mid_r, str(info["cost"]),
                fontsize=9, fontweight="bold", color="#2c3e50",
                ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="#bdc3c7"),
                zorder=2
            )

# 2. Draw nodes color-coded by type (S = Start, D = Destination, I = Intersection)
for node, (r, c) in coords.items():
    if node.startswith("S"):
        color = "#2ecc71"  # Green for Start
    elif node.startswith("D"):
        color = "#e74c3c"  # Red for Destination
    else:
        color = "#3498db"  # Blue for Intersection

    ax.scatter(c, r, s=450, color=color, edgecolors="black", linewidth=1.5, zorder=3)
    ax.text(c, r, node, color="white", fontweight="bold", fontsize=9, ha="center", va="center", zorder=4)

# 3. Format axes to match North/South/East/West directions
ax.invert_yaxis()  # Row 2 at top (North), Row 24 at bottom (South)
ax.set_xlabel("Column (West → East)", fontsize=11, fontweight="bold")
ax.set_ylabel("Row (North → South)", fontsize=11, fontweight="bold")
ax.set_title("Warehouse Navigation Graph", fontsize=14, fontweight="bold", pad=15)
ax.grid(True, linestyle="--", alpha=0.4)

# Add legend
legend_handles = [
    plt.Line2D([0], [0], marker="o", color="w", label="Start Node (S)", markerfacecolor="#2ecc71", markersize=11, markeredgecolor="k"),
    plt.Line2D([0], [0], marker="o", color="w", label="Destination Node (D)", markerfacecolor="#e74c3c", markersize=11, markeredgecolor="k"),
    plt.Line2D([0], [0], marker="o", color="w", label="Intersection Node (I)", markerfacecolor="#3498db", markersize=11, markeredgecolor="k"),
]
ax.legend(handles=legend_handles, loc="upper right")

plt.tight_layout()
plt.savefig("warehouse_map.png", dpi=300)
plt.show()