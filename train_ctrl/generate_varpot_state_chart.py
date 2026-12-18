#!/usr/bin/env python3
import subprocess
import os

dot_content = """
digraph varpot_state_machine {
    rankdir=TB;
    node [shape=box, style="rounded,filled", fillcolor=lightblue, fontname="Arial", fontsize=12];
    edge [fontname="Arial", fontsize=10];

    IDLE [label="VARPOT_STATE_IDLE\\n- Waiting for user adjustment\\n- var_pot_state_machine_trigger == 0", fillcolor=lightyellow];
    DIR_CHANGE [label="VARPOT_STATE_DIRECTION_CHANGE\\n- Ramping tim3_duty down by 10\\n- Switch direction at duty == 0", fillcolor=gold];
    SPEED_CHANGE [label="VARPOT_STATE_SPEED_CHANGE\\n- Ramping tim3_duty toward varpot_duty by 10\\n- Clear trigger when equal", fillcolor=lightgreen];

    IDLE -> DIR_CHANGE [label="var_pot_state_machine_trigger == 1\\nAND varpot_direction != current_direction"];
    IDLE -> SPEED_CHANGE [label="var_pot_state_machine_trigger == 1\\nAND varpot_direction == current_direction"];

    DIR_CHANGE -> SPEED_CHANGE [label="varpot_direction == current_direction\\nOR (tim3_duty == 0 && direction switched)"];
    DIR_CHANGE -> DIR_CHANGE [label="tim3_duty > 10\\n[tim3_duty -= 10]"];

    SPEED_CHANGE -> DIR_CHANGE [label="varpot_direction != current_direction"];
    SPEED_CHANGE -> IDLE [label="tim3_duty == varpot_duty\\n[var_pot_state_machine_trigger = 0]"];
    SPEED_CHANGE -> SPEED_CHANGE [label="tim3_duty != varpot_duty\\n[tim3_duty += / -= 10]"];
}
"""

script_dir = os.path.dirname(os.path.abspath(__file__))
dot_path = os.path.join(script_dir, "varpot_state_chart.dot")
png_path = os.path.join(script_dir, "varpot_state_chart.png")
svg_path = os.path.join(script_dir, "varpot_state_chart.svg")

with open(dot_path, "w") as f:
    f.write(dot_content)

print(f"Wrote {dot_path}")

# Render PNG and SVG using Graphviz dot
try:
    subprocess.run(["dot", "-Tpng", dot_path, "-o", png_path], check=True)
    subprocess.run(["dot", "-Tsvg", dot_path, "-o", svg_path], check=True)
    print(f"Successfully generated {png_path} and {svg_path}")
except Exception as e:
    print(f"Error running dot: {e}")
