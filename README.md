# Vacuum Robot Simulator

This small Python project simulates a vacuum robot on a grid with obstacles and plans a route that covers all reachable cells and returns to the docking station.

Features
- Exact DP (Held-Karp) TSP solver for small instances (safe threshold default: 16 nodes)
- Heuristic lawnmower coverage for full-room coverage when exact DP is infeasible

Run the example (requires Python 3):

```bash
python3 vacuum_sim.py
```

Set the dock (start/end) coordinates with `--dock X Y`:

```bash
python3 vacuum_sim.py --dock 2 3
```

Provide custom obstacles as a semicolon-separated list `x,y;x,y`:

```bash
python3 vacuum_sim.py --obstacles "3,0;3,1;6,4"
```

Change the exact DP threshold (number of nodes including dock):

```bash
python3 vacuum_sim.py --threshold 12
```

Export PNG visualization (requires `matplotlib`):

```bash
python3 vacuum_sim.py --export-png room.png --show --number-steps
# if matplotlib is missing, install with:
pip3 install matplotlib
```

You can edit `vacuum_sim.py` to change the room size, obstacles, or docking position.

Notes
- Finding the provably minimum-time route that visits every cell and returns to the dock is NP-hard in general (reduction to Hamiltonian path / TSP). The provided DP is exact only for small numbers of targets. For a full 10x10 grid (100 targets) exact DP is infeasible, so a fast lawnmower heuristic is used instead.

Architecture & algorithm diagrams (Mermaid)

Flowchart (overall planner):

```mermaid
flowchart TD
	Start([Start / CLI]) --> Parse["Parse args (size, dock, obstacles, strategy, threshold)"]
	Parse --> Build["Build Grid & compute reachability (BFS)"]
	Build --> Decide{"Strategy?"}
	Decide -->|exact and small| HeldKarp["Held-Karp DP (exact TSP)"]
	Decide -->|heuristic| Lawnmower["Lawnmower heuristic (zig-zag)"]
	Decide -->|backtrack / default| Backtrack["DFS backtracking coverage (guaranteed)"]
	HeldKarp --> Expand["Expand node-order to full grid path (shortest-path segments)"]
	Lawnmower --> Expand
	Backtrack --> Return["Path ends at dock (explicit backtracks)"]
	Expand --> Return
	Return --> Visual["Visualize / export (ASCII, PNG)"]
	Visual --> End([Done])
```

Sequence diagram (planner + backtracking detail):

```mermaid
sequenceDiagram
	participant U as User/CLI
	participant P as Planner
	participant G as Grid (BFS)
	participant B as Backtracker
	participant V as Visualizer

	U->>P: run with args
	P->>G: bfs(dock) (reachability)
	alt strategy == backtrack
		P->>B: backtracking_coverage(dock)
		B->>G: neighbors(current)
		B-->>B: for each unvisited neighbor: visit, recurse
		B-->>P: return full path (with explicit backtracks)
	else other strategies
		P->>G: compute pairwise distances or lawnmower targets
		P-->>P: run Held-Karp or lawnmower
		P-->>P: expand to grid path
	end
	P->>V: visualize(path)
	V-->>U: output (ASCII / PNG)
```

How to preview

- GitHub will render Mermaid diagrams inside Markdown when viewing the repository (or use a Mermaid preview extension in VS Code).
- In VS Code you can install the "Markdown Preview Mermaid Support" extension (or open the preview with the built-in Markdown preview if your VS Code supports Mermaid).

If you'd like a more detailed diagram (e.g. state machine for the Held‑Karp DP transitions or a sequence expanding the DFS recursion with example coordinates) I can add that as well.

