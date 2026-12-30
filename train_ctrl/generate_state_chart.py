#!/usr/bin/env python3
import subprocess
import os

dot_content = """
digraph section_state_machine {
    rankdir=TB;
    node [shape=box, style="rounded,filled", fillcolor=lightblue, fontname="Arial", fontsize=12];
    edge [fontname="Arial", fontsize=10];

    EMPTY [label="SECTION_STATE_EMPTY\\nMode: Probe (Alternating 1-0 / 0-1)\\n- current_train_id = 0", fillcolor=lightyellow];
    WAIT_TR [label="SECTION_STATE_WAIT_TRANSITION_OR_LOAD\\nMode: Idle (Hi-Z)\\n- Observe neighbor in wait_list\\n- Timeout: 700 (~1.4s)", fillcolor=lightcyan];
    DRIVE [label="SECTION_STATE_DRIVE\\nMode: Drive\\n- Send train_id & duty", fillcolor=lightgreen];
    DRIVE_DEB [label="SECTION_STATE_DRIVE_DEBOUNCE\\nMode: Drive\\n- Debounce: 10 cycles (~20ms)", fillcolor=lightgreen];
    COOLDOWN [label="SECTION_STATE_COOLDOWN\\nMode: Idle (Hi-Z)\\n- Cooldown: 200 cycles (~400ms)\\n- train_id = 0, broadcast empty", fillcolor=orange];

    EMPTY -> EMPTY [label="!is_load_seen"];
    EMPTY -> WAIT_TR [label="is_load_seen && neighbors_found\\n[Snapshot I2C list, Idle bridge]"];
    EMPTY -> DRIVE [label="is_load_seen && !neighbors_found\\n[Create new train_id]"];

    WAIT_TR -> DRIVE [label="sec_id = get_unloaded_section_id() >= 0\\n[Takeover train_id, duty, dir]"];
    WAIT_TR -> DRIVE [label="timeout == 0\\n[Fallback: create new train_id]"];
    WAIT_TR -> WAIT_TR [label="timeout > 0 && sec_id < 0\\n[timeout--]"];

    DRIVE -> DRIVE [label="is_load_seen"];
    DRIVE -> DRIVE_DEB [label="!is_load_seen\\n[debounce = 10]"];

    DRIVE_DEB -> DRIVE [label="is_load_seen"];
    DRIVE_DEB -> DRIVE_DEB [label="!is_load_seen && debounce > 0\\n[debounce--]"];
    DRIVE_DEB -> COOLDOWN [label="!is_load_seen && debounce == 0\\n[Clear train_id, broadcast empty, Idle bridge]"];

    COOLDOWN -> COOLDOWN [label="cooldown > 0\\n[cooldown--]"];
    COOLDOWN -> EMPTY [label="cooldown == 0\\n[Switch to Probe mode]"];
}
"""

script_dir = os.path.dirname(os.path.abspath(__file__))
dot_path = os.path.join(script_dir, "section_state_chart.dot")
png_path = os.path.join(script_dir, "section_state_chart.png")
svg_path = os.path.join(script_dir, "section_state_chart.svg")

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
