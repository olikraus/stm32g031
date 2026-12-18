#!/usr/bin/env python3
import subprocess
import os

dot_content = """
digraph section_state_machine {
    rankdir=TB;
    node [shape=box, style="rounded,filled", fillcolor=lightblue, fontname="Arial", fontsize=12];
    edge [fontname="Arial", fontsize=10];

    EMPTY [label="SECTION_STATE_EMPTY\\nMode: Coast (T&L probe)\\n- train_id = 0", fillcolor=lightyellow];
    TRANS_WAIT [label="SECTION_STATE_TRANSITION_WAIT\\nMode: Coast (T probe)\\n- Takeover train_id from neighbor\\n  (fallback: create new train_id)", fillcolor=lightcyan];
    TRANS_DEB [label="SECTION_STATE_TRANSITION_DEBOUNCE\\nMode: Coast (T probe)\\n- Decrement debounce D (TDT=4)", fillcolor=lightcyan];
    NE_DEB [label="SECTION_STATE_NOT_EMPTY_DEBOUNCE\\nMode: Coast (T probe)\\n- Decrement debounce D (NEDT=8)", fillcolor=lightcyan];
    PREP_DRIVE [label="SECTION_STATE_PREPARE_DRIVE\\nMode: Drive", fillcolor=lightgreen];
    DRIVE [label="SECTION_STATE_DRIVE\\nMode: Drive\\n- Send train_id & duty", fillcolor=lightgreen];
    DRIVE_DEB [label="SECTION_STATE_DRIVE_DEBOUNCE\\nMode: Drive\\n- Decrement debounce D (LDT=20)", fillcolor=lightgreen];
    PREP_EMPTY [label="SECTION_STATE_PREPARE_EMPTY\\nMode: Coast (T&L probe)\\n- Clear train_id = 0\\n- entry_enter_cnt++\\n- Reset flags", fillcolor=lightyellow];

    EMPTY -> TRANS_WAIT [label="T == 1\\n[Takeover train_id / create]"];
    EMPTY -> NE_DEB [label="L == 1 && T == 0\\n[D = NEDT (8)]"];
    EMPTY -> EMPTY [label="T == 0 && L == 0"];

    TRANS_WAIT -> TRANS_DEB [label="T == 0\\n[D = TDT (4)]"];
    TRANS_WAIT -> TRANS_WAIT [label="T == 1"];

    TRANS_DEB -> TRANS_WAIT [label="T == 1\\n[Retain train_id]"];
    TRANS_DEB -> PREP_DRIVE [label="T == 0 && D == 0"];
    TRANS_DEB -> TRANS_DEB [label="T == 0 && D > 0\\n[D--]"];

    NE_DEB -> TRANS_WAIT [label="T == 1\\n[Takeover train_id / create]"];
    NE_DEB -> PREP_DRIVE [label="T == 0 && D == 0\\n[Create new train_id]"];
    NE_DEB -> NE_DEB [label="T == 0 && D > 0\\n[D--]"];

    PREP_DRIVE -> DRIVE [label="[is_transition_seen = 0]"];
    PREP_DRIVE -> PREP_EMPTY [label="[Remote train_id takeover]"];

    DRIVE -> DRIVE_DEB [label="L == 0\\n[D = LDT (20)]"];
    DRIVE -> DRIVE [label="L == 1"];
    DRIVE -> PREP_EMPTY [label="[Remote train_id takeover]"];

    DRIVE_DEB -> DRIVE [label="L == 1"];
    DRIVE_DEB -> PREP_EMPTY [label="L == 0 && D == 0\\nOR [Remote train_id takeover]"];
    DRIVE_DEB -> DRIVE_DEB [label="L == 0 && D > 0\\n[D--]"];

    PREP_EMPTY -> EMPTY [label="[train_id = 0, flags = 0]"];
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
