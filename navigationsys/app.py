import streamlit as st
import numpy as np
import heapq
import time
import random
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.colors import ListedColormap
import pandas as pd

# ─────────────────────────────────────────────
#  Page Config
# ─────────────────────────────────────────────
st.set_page_config(
    page_title="AI Autonomous Navigation System",
    page_icon="🤖",
    layout="wide",
    initial_sidebar_state="expanded",
)

# ─────────────────────────────────────────────
#  Custom CSS  (dark, techy, cyan accents)
# ─────────────────────────────────────────────
st.markdown("""
<style>
@import url('https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Exo+2:wght@300;400;700&display=swap');

html, body, [class*="css"] {
    font-family: 'Exo 2', sans-serif;
    background-color: #0d1117;
    color: #c9d1d9;
}

/* Sidebar */
section[data-testid="stSidebar"] {
    background-color: #161b22;
    border-right: 1px solid #21262d;
}
section[data-testid="stSidebar"] * { color: #c9d1d9 !important; }

/* Title */
.nav-title {
    font-family: 'Share Tech Mono', monospace;
    font-size: 2rem;
    color: #00e5ff;
    letter-spacing: 4px;
    text-shadow: 0 0 12px #00e5ff88;
    margin-bottom: 4px;
}
.nav-sub {
    font-size: 0.8rem;
    color: #58a6ff;
    letter-spacing: 2px;
    margin-bottom: 20px;
}

/* Metric cards */
.metric-card {
    background: #161b22;
    border: 1px solid #21262d;
    border-left: 3px solid #00e5ff;
    border-radius: 6px;
    padding: 12px 16px;
    margin-bottom: 10px;
}
.metric-label {
    font-size: 0.7rem;
    color: #8b949e;
    letter-spacing: 2px;
    text-transform: uppercase;
    font-family: 'Share Tech Mono', monospace;
}
.metric-value {
    font-size: 1.6rem;
    font-weight: 700;
    color: #00e5ff;
    font-family: 'Share Tech Mono', monospace;
}
.metric-value.orange  { color: #ff9800; }
.metric-value.green   { color: #39d353; }
.metric-value.red     { color: #f85149; }
.metric-value.yellow  { color: #e3b341; }

/* Status badge */
.status-badge {
    display: inline-block;
    padding: 4px 14px;
    border-radius: 20px;
    font-family: 'Share Tech Mono', monospace;
    font-size: 0.85rem;
    font-weight: 700;
    letter-spacing: 2px;
    margin: 8px 0;
}
.status-navigating { background: #0d2a1f; color: #39d353; border: 1px solid #39d353; }
.status-idle        { background: #1f2228; color: #8b949e; border: 1px solid #8b949e; }
.status-reached     { background: #1a2a3a; color: #58a6ff; border: 1px solid #58a6ff; }
.status-blocked     { background: #2a1a1a; color: #f85149; border: 1px solid #f85149; }

/* Section header */
.section-header {
    font-family: 'Share Tech Mono', monospace;
    font-size: 0.75rem;
    color: #8b949e;
    letter-spacing: 3px;
    text-transform: uppercase;
    border-bottom: 1px solid #21262d;
    padding-bottom: 6px;
    margin: 18px 0 10px 0;
}

/* Log box */
.log-box {
    background: #0d1117;
    border: 1px solid #21262d;
    border-radius: 6px;
    padding: 12px;
    font-family: 'Share Tech Mono', monospace;
    font-size: 0.75rem;
    color: #39d353;
    height: 180px;
    overflow-y: auto;
    line-height: 1.7;
}

/* Path info table */
.stDataFrame { border: 1px solid #21262d !important; border-radius: 6px; }

/* Buttons */
.stButton > button {
    background: transparent;
    border: 1px solid #00e5ff;
    color: #00e5ff;
    font-family: 'Share Tech Mono', monospace;
    letter-spacing: 2px;
    border-radius: 4px;
    transition: all 0.2s;
}
.stButton > button:hover {
    background: #00e5ff22;
    box-shadow: 0 0 10px #00e5ff44;
}

/* Selectbox, slider labels */
label { color: #8b949e !important; font-size: 0.8rem !important; letter-spacing: 1px; }

/* Progress bar override */
.stProgress > div > div { background-color: #00e5ff !important; }
</style>
""", unsafe_allow_html=True)


# ─────────────────────────────────────────────
#  Grid constants
# ─────────────────────────────────────────────
EMPTY    = 0
OBSTACLE = 1
START    = 2
GOAL     = 3
PATH     = 4
AGENT    = 5

COLOR_MAP = {
    EMPTY:    "#0d1117",
    OBSTACLE: "#ff9800",
    START:    "#39d353",
    GOAL:     "#f85149",
    PATH:     "#00838f",
    AGENT:    "#ffd600",
}

# ─────────────────────────────────────────────
#  Path-planning algorithms
# ─────────────────────────────────────────────
def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def astar(grid, start, goal):
    rows, cols = grid.shape
    open_set = []
    heapq.heappush(open_set, (0, start))
    came_from = {}
    g_score = {start: 0}
    f_score = {start: heuristic(start, goal)}

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return path[::-1]
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr, nc = current[0]+dr, current[1]+dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != OBSTACLE:
                tentative = g_score[current] + 1
                neighbor = (nr, nc)
                if tentative < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative
                    f_score[neighbor] = tentative + heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
    return []

def dijkstra(grid, start, goal):
    rows, cols = grid.shape
    dist = {start: 0}
    pq = [(0, start)]
    came_from = {}
    while pq:
        d, current = heapq.heappop(pq)
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return path[::-1]
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr, nc = current[0]+dr, current[1]+dc
            neighbor = (nr, nc)
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != OBSTACLE:
                nd = d + 1
                if nd < dist.get(neighbor, float('inf')):
                    dist[neighbor] = nd
                    came_from[neighbor] = current
                    heapq.heappush(pq, (nd, neighbor))
    return []

def bfs(grid, start, goal):
    from collections import deque
    rows, cols = grid.shape
    queue = deque([start])
    came_from = {start: None}
    while queue:
        current = queue.popleft()
        if current == goal:
            path = []
            while current:
                path.append(current)
                current = came_from[current]
            return path[::-1]
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr, nc = current[0]+dr, current[1]+dc
            neighbor = (nr, nc)
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != OBSTACLE and neighbor not in came_from:
                came_from[neighbor] = current
                queue.append(neighbor)
    return []

# ─────────────────────────────────────────────
#  Grid builder
# ─────────────────────────────────────────────
def build_grid(size, n_obstacles, start, goal, seed=42):
    rng = random.Random(seed)
    grid = np.zeros((size, size), dtype=int)
    placed = 0
    attempts = 0
    while placed < n_obstacles and attempts < n_obstacles * 10:
        r = rng.randint(0, size - 1)
        c = rng.randint(0, size - 1)
        if (r, c) != start and (r, c) != goal and grid[r][c] == EMPTY:
            grid[r][c] = OBSTACLE
            placed += 1
        attempts += 1
    grid[start[0]][start[1]] = START
    grid[goal[0]][goal[1]]   = GOAL
    return grid

def draw_grid(grid, agent_pos=None, path=None, step=0):
    size = grid.shape[0]
    display = grid.copy().astype(float)

    # Mark path cells
    if path:
        for i, (r, c) in enumerate(path):
            if i <= step and display[r][c] not in (START, GOAL):
                display[r][c] = PATH

    # Mark agent
    if agent_pos:
        r, c = agent_pos
        if display[r][c] not in (START, GOAL):
            display[r][c] = AGENT

    cmap = ListedColormap([
        COLOR_MAP[EMPTY],
        COLOR_MAP[OBSTACLE],
        COLOR_MAP[START],
        COLOR_MAP[GOAL],
        COLOR_MAP[PATH],
        COLOR_MAP[AGENT],
    ])

    fig, ax = plt.subplots(figsize=(8, 8))
    fig.patch.set_facecolor("#0d1117")
    ax.set_facecolor("#0d1117")

    ax.imshow(display, cmap=cmap, vmin=0, vmax=5, interpolation='nearest', aspect='equal')

    # Grid lines
    for x in range(size + 1):
        ax.axhline(x - 0.5, color='#1c2128', linewidth=0.4)
        ax.axvline(x - 0.5, color='#1c2128', linewidth=0.4)

    # Labels
    sr, sc = np.argwhere(grid == START)[0]
    gr, gc = np.argwhere(grid == GOAL)[0]
    ax.text(sc, sr, 'S', ha='center', va='center', fontsize=9,
            fontweight='bold', color='white', fontfamily='monospace')
    ax.text(gc, gr, 'G', ha='center', va='center', fontsize=9,
            fontweight='bold', color='white', fontfamily='monospace')

    ax.set_xticks(range(size))
    ax.set_yticks(range(size))
    ax.set_xticklabels(range(size), fontsize=6, color='#3d444d', fontfamily='monospace')
    ax.set_yticklabels(range(size), fontsize=6, color='#3d444d', fontfamily='monospace')
    ax.tick_params(length=0)

    for spine in ax.spines.values():
        spine.set_edgecolor('#21262d')

    plt.tight_layout(pad=0.5)
    return fig

# ─────────────────────────────────────────────
#  Session state init
# ─────────────────────────────────────────────
defaults = dict(
    grid=None, path=[], step=0, running=False,
    algo="A*", grid_size=20, n_obstacles=32,
    start=(0, 0), goal=(18, 18),
    elapsed=0.0, logs=[], seed=42,
    path_found=False,
)
for k, v in defaults.items():
    if k not in st.session_state:
        st.session_state[k] = v

# ── Animation tick (must run BEFORE rendering) ─
# If animation is running, advance step then rerun to redraw
if st.session_state.running:
    _path = st.session_state.path
    _step = st.session_state.step
    _total = len(_path)
    if _step < _total - 1:
        time.sleep(0.15)
        st.session_state.step += 1
        st.session_state.logs.append(
            f"[AGENT] Step {st.session_state.step}: {_path[st.session_state.step]}")
        st.rerun()
    else:
        st.session_state.running = False
        st.session_state.logs.append("[SYSTEM] ✔ Navigation complete. Goal reached!")
        st.rerun()

# ─────────────────────────────────────────────
#  Sidebar controls
# ─────────────────────────────────────────────
with st.sidebar:
    st.markdown('<div class="nav-title">⚙ CONFIG</div>', unsafe_allow_html=True)

    algo = st.selectbox("Algorithm", ["A*", "Dijkstra", "BFS"],
                        index=["A*", "Dijkstra", "BFS"].index(st.session_state.algo))
    st.session_state.algo = algo

    grid_size = st.slider("Grid Size", 10, 30, st.session_state.grid_size, step=5)
    st.session_state.grid_size = grid_size

    n_obs = st.slider("Obstacles", 10, min(200, grid_size*grid_size//3),
                      min(st.session_state.n_obstacles, grid_size*grid_size//3))
    st.session_state.n_obstacles = n_obs

    seed = st.number_input("Random Seed", 1, 9999, st.session_state.seed)
    st.session_state.seed = int(seed)

    st.markdown('<div class="section-header">Start / Goal</div>', unsafe_allow_html=True)
    col1, col2 = st.columns(2)
    with col1:
        sx = st.number_input("Start Row", 0, grid_size-1, 0)
        sy = st.number_input("Start Col", 0, grid_size-1, 0)
    with col2:
        gx = st.number_input("Goal Row",  0, grid_size-1, min(18, grid_size-2))
        gy = st.number_input("Goal Col",  0, grid_size-1, min(18, grid_size-2))
    st.session_state.start = (int(sx), int(sy))
    st.session_state.goal  = (int(gx), int(gy))

    st.markdown("---")
    if st.button("🔄  GENERATE GRID", use_container_width=True):
        g = build_grid(grid_size, n_obs, st.session_state.start,
                       st.session_state.goal, seed=st.session_state.seed)
        st.session_state.grid      = g
        st.session_state.path      = []
        st.session_state.step      = 0
        st.session_state.running   = False
        st.session_state.elapsed   = 0.0
        st.session_state.path_found = False
        st.session_state.logs      = ["[SYSTEM] Grid generated.",
                                       f"[SYSTEM] Size {grid_size}x{grid_size}, Obstacles: {n_obs}"]

    if st.button("🚀  FIND PATH", use_container_width=True):
        if st.session_state.grid is None:
            st.warning("Generate a grid first.")
        else:
            t0 = time.time()
            algo_fn = {"A*": astar, "Dijkstra": dijkstra, "BFS": bfs}[st.session_state.algo]
            path = algo_fn(st.session_state.grid, st.session_state.start, st.session_state.goal)
            st.session_state.elapsed = round(time.time() - t0, 4)
            st.session_state.path    = path
            st.session_state.step    = 0
            st.session_state.path_found = bool(path)
            if path:
                st.session_state.logs.append(
                    f"[{algo}] Path found: {len(path)} steps | {st.session_state.elapsed}s")
            else:
                st.session_state.logs.append(f"[{algo}] ⚠ No path found!")

    if st.button("▶  ANIMATE PATH", use_container_width=True):
        if st.session_state.path:
            st.session_state.running = True
            st.session_state.step    = 0
            st.rerun()

    if st.button("⏹  STOP", use_container_width=True):
        st.session_state.running = False

    if st.button("⏹  RESET", use_container_width=True):
        for k, v in defaults.items():
            st.session_state[k] = v
        st.rerun()

    # Legend
    st.markdown('<div class="section-header">Legend</div>', unsafe_allow_html=True)
    legend_items = [
        ("🟩", "Start", "#39d353"),
        ("🟥", "Goal",  "#f85149"),
        ("🟧", "Obstacle", "#ff9800"),
        ("🟦", "Path",  "#00e5ff"),
        ("🟡", "Agent", "#ffd600"),
    ]
    for icon, label, color in legend_items:
        st.markdown(f"<span style='color:{color}; font-family:monospace;'>{icon} {label}</span>",
                    unsafe_allow_html=True)

# ─────────────────────────────────────────────
#  Main layout
# ─────────────────────────────────────────────
st.markdown('<div class="nav-title">AI AUTONOMOUS NAVIGATION SYSTEM</div>', unsafe_allow_html=True)
st.markdown('<div class="nav-sub">PATH PLANNING · GRID SIMULATION · REAL-TIME VISUALIZATION</div>',
            unsafe_allow_html=True)

# Auto-generate grid on first load
if st.session_state.grid is None:
    g = build_grid(st.session_state.grid_size, st.session_state.n_obstacles,
                   st.session_state.start, st.session_state.goal, st.session_state.seed)
    st.session_state.grid = g
    st.session_state.logs = ["[SYSTEM] Default grid loaded. Adjust settings and click FIND PATH."]

# ── Status badge ─────────────────────────────
path  = st.session_state.path
step  = st.session_state.step
total = len(path)

if st.session_state.running and total:
    status_cls, status_txt = "status-navigating", "● NAVIGATING..."
elif not path and st.session_state.grid is not None:
    status_cls, status_txt = "status-idle", "○ IDLE — AWAITING COMMAND"
elif path and step >= total - 1:
    status_cls, status_txt = "status-reached", "✔ GOAL REACHED"
elif total and not st.session_state.path_found:
    status_cls, status_txt = "status-blocked", "✖ NO PATH FOUND"
else:
    status_cls, status_txt = "status-idle", "○ PATH READY"

st.markdown(f'<div class="status-badge {status_cls}">{status_txt}</div>',
            unsafe_allow_html=True)

# ── Two-column layout ────────────────────────
left, right = st.columns([3, 1.3])

with left:
    st.markdown('<div class="section-header">Navigation Grid</div>', unsafe_allow_html=True)

    agent_pos = path[min(step, total-1)] if total else None
    fig = draw_grid(st.session_state.grid, agent_pos=agent_pos, path=path, step=step)
    grid_placeholder = st.pyplot(fig, use_container_width=True)
    plt.close(fig)

    # Progress bar
    if total:
        prog = step / max(total - 1, 1)
        st.progress(prog)
        st.markdown(
            f'<div style="font-family:monospace;font-size:0.75rem;color:#8b949e;">'
            f'Step {step+1}/{total} &nbsp;|&nbsp; {int(prog*100)}% complete</div>',
            unsafe_allow_html=True)

with right:
    # Metric cards
    size = st.session_state.grid_size
    obs  = st.session_state.n_obstacles
    elapsed = st.session_state.elapsed
    pos  = path[min(step, total-1)] if total else st.session_state.start
    goal = st.session_state.goal

    st.markdown(f"""
    <div class="metric-card">
        <div class="metric-label">Algorithm</div>
        <div class="metric-value yellow">{st.session_state.algo}</div>
    </div>
    <div class="metric-card">
        <div class="metric-label">Grid Size</div>
        <div class="metric-value">{size}×{size}</div>
    </div>
    <div class="metric-card">
        <div class="metric-label">Obstacles</div>
        <div class="metric-value orange">{obs}</div>
    </div>
    <div class="metric-card">
        <div class="metric-label">Path Length</div>
        <div class="metric-value green">{total if total else '—'}</div>
    </div>
    <div class="metric-card">
        <div class="metric-label">Step</div>
        <div class="metric-value">{step+1 if total else 0}/{total if total else 0}</div>
    </div>
    <div class="metric-card">
        <div class="metric-label">Elapsed Time</div>
        <div class="metric-value">{elapsed:.4f}s</div>
    </div>
    <div class="metric-card">
        <div class="metric-label">Position</div>
        <div class="metric-value yellow">({pos[0]}, {pos[1]})</div>
    </div>
    <div class="metric-card">
        <div class="metric-label">Goal</div>
        <div class="metric-value red">({goal[0]}, {goal[1]})</div>
    </div>
    """, unsafe_allow_html=True)

    # Step controls
    st.markdown('<div class="section-header">Manual Step</div>', unsafe_allow_html=True)
    s_col1, s_col2 = st.columns(2)
    with s_col1:
        if st.button("◀ PREV") and step > 0:
            st.session_state.step -= 1
            st.session_state.running = False
            st.rerun()
    with s_col2:
        if st.button("NEXT ▶") and step < total - 1:
            st.session_state.step += 1
            st.session_state.running = False
            st.rerun()

    step_slider = st.slider("Jump to Step", 0, max(total-1, 1), step, key="slider_step")
    if step_slider != step:
        st.session_state.step = step_slider
        st.rerun()

# ── Bottom row: logs + stats ──────────────────
st.markdown("---")
b1, b2 = st.columns(2)

with b1:
    st.markdown('<div class="section-header">System Log</div>', unsafe_allow_html=True)
    log_html = "<br>".join(
        f'<span style="color:#8b949e;">[{i+1:02d}]</span> {line}'
        for i, line in enumerate(st.session_state.logs[-20:])
    ) or "No log entries yet."
    st.markdown(f'<div class="log-box">{log_html}</div>', unsafe_allow_html=True)

with b2:
    st.markdown('<div class="section-header">Path Coordinates</div>', unsafe_allow_html=True)
    if path:
        df = pd.DataFrame(
            [(i, r, c, round((i/(len(path)-1))*100, 1) if len(path) > 1 else 100)
             for i, (r, c) in enumerate(path)],
            columns=["Step", "Row", "Col", "Progress %"]
        )
        st.dataframe(df, use_container_width=True, height=180,
                     hide_index=True)
    else:
        st.markdown('<div style="color:#3d444d;font-family:monospace;font-size:0.8rem;">No path computed yet.</div>',
                    unsafe_allow_html=True)

# ── Algorithm comparison ──────────────────────
st.markdown('<div class="section-header">Algorithm Comparison</div>', unsafe_allow_html=True)
if st.session_state.grid is not None and st.button("⚡ RUN ALL ALGORITHMS", use_container_width=False):
    results = {}
    for name, fn in [("A*", astar), ("Dijkstra", dijkstra), ("BFS", bfs)]:
        t0 = time.time()
        p  = fn(st.session_state.grid, st.session_state.start, st.session_state.goal)
        elapsed = round(time.time() - t0, 5)
        results[name] = {"Path Length": len(p), "Time (s)": elapsed,
                         "Found": "✔ Yes" if p else "✖ No"}
    st.table(pd.DataFrame(results).T)