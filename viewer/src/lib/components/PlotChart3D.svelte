<script lang="ts">
    export let points: [number, number, number][] = [];
    export let labels: string[] | null = null;

    $: title = labels && labels.length > 0 ? labels[0] : null;
    $: xAxisLabel = labels && labels.length > 1 ? labels[1] : null;
    $: yAxisLabel = labels && labels.length > 2 ? labels[2] : null;
    $: zAxisLabel = labels && labels.length > 3 ? labels[3] : null;

    const width = 600;
    const height = 400;
    const pad = { top: 24, right: 40, bottom: 24, left: 40 };

    $: plotW = width - pad.left - pad.right;
    $: plotH = height - pad.top - pad.bottom;

    // Data ranges
    $: xs = points.map(p => p[0]);
    $: ys = points.map(p => p[1]);
    $: zs = points.map(p => p[2]);

    $: xMin = xs.length ? Math.min(...xs) : 0;
    $: xMax = xs.length ? Math.max(...xs) : 1;
    $: yMin = ys.length ? Math.min(...ys) : 0;
    $: yMax = ys.length ? Math.max(...ys) : 1;
    $: zMin = zs.length ? Math.min(...zs) : 0;
    $: zMax = zs.length ? Math.max(...zs) : 1;

    $: xRange = xMax - xMin || 1;
    $: yRange = yMax - yMin || 1;
    $: zRange = zMax - zMin || 1;
    $: xLo = xMin - xRange * 0.05;
    $: xHi = xMax + xRange * 0.05;
    $: yLo = yMin - yRange * 0.05;
    $: yHi = yMax + yRange * 0.05;
    $: zLo = zMin - zRange * 0.05;
    $: zHi = zMax + zRange * 0.05;

    // Isometric projection: X goes right-and-down, Y goes up, Z goes left-and-down
    // Angles: X-axis at 30deg below horizontal-right, Z-axis at 30deg below horizontal-left
    const cos30 = Math.cos(Math.PI / 6);
    const sin30 = Math.sin(Math.PI / 6);

    // Project normalized [0..1] coords to SVG pixel space
    function project(x: number, y: number, z: number): [number, number] {
        const nx = (x - xLo) / (xHi - xLo);
        const ny = (y - yLo) / (yHi - yLo);
        const nz = (z - zLo) / (zHi - zLo);

        // Isometric: X-axis goes right+down, Z-axis goes left+down, Y-axis goes up
        const scale = Math.min(plotW, plotH) * 0.42;
        const px = (nx - nz) * cos30 * scale;
        const py = -(nx + nz) * sin30 * scale + ny * scale;

        // Center in the available area
        const cx = pad.left + plotW / 2;
        const cy = pad.top + plotH / 2 + scale * 0.15;
        return [cx + px, cy - py];
    }

    // Axis endpoints (in data space)
    $: originPx = project(xLo, yLo, zLo);
    $: xEndPx = project(xHi, yLo, zLo);
    $: yEndPx = project(xLo, yHi, zLo);
    $: zEndPx = project(xLo, yLo, zHi);

    // Grid lines on the XZ floor plane (Y = yLo)
    function niceStep(range: number, targetTicks: number): number {
        const rough = range / targetTicks;
        const mag = Math.pow(10, Math.floor(Math.log10(rough)));
        const norm = rough / mag;
        let step: number;
        if (norm < 1.5) step = 1;
        else if (norm < 3.5) step = 2;
        else if (norm < 7.5) step = 5;
        else step = 10;
        return step * mag;
    }

    function ticks(lo: number, hi: number, target: number): number[] {
        if (hi - lo < 1e-12) return [lo];
        const step = niceStep(hi - lo, target);
        const start = Math.ceil(lo / step) * step;
        const result: number[] = [];
        for (let v = start; v <= hi + step * 0.001; v += step) {
            result.push(v);
        }
        return result;
    }

    $: xTicks = ticks(xLo, xHi, 5);
    $: yTicks = ticks(yLo, yHi, 4);
    $: zTicks = ticks(zLo, zHi, 5);

    function fmt(v: number): string {
        if (Math.abs(v) < 1e-10) return '0';
        if (Math.abs(v) >= 1000 || (Math.abs(v) < 0.01 && v !== 0)) return v.toExponential(1);
        const s = v.toPrecision(3);
        return parseFloat(s).toString();
    }

    // Floor grid lines (parallel to X at each Z tick, and parallel to Z at each X tick)
    $: xGridLines = xTicks.map(t => ({
        from: project(t, yLo, zLo),
        to: project(t, yLo, zHi),
    }));
    $: zGridLines = zTicks.map(t => ({
        from: project(xLo, yLo, t),
        to: project(xHi, yLo, t),
    }));

    // Y grid lines (horizontal lines on the back wall at xLo)
    $: yGridLines = yTicks.map(t => ({
        from: project(xLo, t, zLo),
        to: project(xHi, t, zLo),
    }));

    // Tick label positions — offset slightly from axis ends
    $: xTickLabels = xTicks.map(t => {
        const [px, py] = project(t, yLo, zLo);
        return { x: px, y: py + 14, value: t };
    });
    $: zTickLabels = zTicks.map(t => {
        const [px, py] = project(xLo, yLo, t);
        return { x: px - 10, y: py + 6, value: t };
    });
    $: yTickLabels = yTicks.map(t => {
        const [px, py] = project(xLo, t, zLo);
        return { x: px - 10, y: py + 4, value: t };
    });

    // Project data points
    $: projected = points.map(p => project(p[0], p[1], p[2]));

    // Axis labels
    $: xLabelPos = (() => { const [px, py] = project(xHi, yLo, zLo); return { x: px + 10, y: py + 6 }; })();
    $: yLabelPos = (() => { const [px, py] = project(xLo, yHi, zLo); return { x: px - 10, y: py - 4 }; })();
    $: zLabelPos = (() => { const [px, py] = project(xLo, yLo, zHi); return { x: px - 10, y: py + 6 }; })();

    let hovered: { px: number; py: number; x: number; y: number; z: number } | null = null;
</script>

<div class="plot-container">
    <svg viewBox="0 0 {width} {height}" preserveAspectRatio="xMidYMid meet">
        <!-- Floor grid (XZ plane) -->
        {#each xGridLines as g}
            <line x1={g.from[0]} y1={g.from[1]} x2={g.to[0]} y2={g.to[1]} class="grid" />
        {/each}
        {#each zGridLines as g}
            <line x1={g.from[0]} y1={g.from[1]} x2={g.to[0]} y2={g.to[1]} class="grid" />
        {/each}

        <!-- Back wall grid (Y lines along X axis) -->
        {#each yGridLines as g}
            <line x1={g.from[0]} y1={g.from[1]} x2={g.to[0]} y2={g.to[1]} class="grid" />
        {/each}

        <!-- Axes -->
        <line x1={originPx[0]} y1={originPx[1]} x2={xEndPx[0]} y2={xEndPx[1]} class="axis-x" />
        <line x1={originPx[0]} y1={originPx[1]} x2={yEndPx[0]} y2={yEndPx[1]} class="axis-y" />
        <line x1={originPx[0]} y1={originPx[1]} x2={zEndPx[0]} y2={zEndPx[1]} class="axis-z" />

        <!-- Title -->
        {#if title}
            <text x={width / 2} y={14} class="plot-title" text-anchor="middle">{title}</text>
        {/if}

        <!-- Axis labels -->
        <text x={xLabelPos.x} y={xLabelPos.y} class="axis-label">{xAxisLabel || 'x'}</text>
        <text x={yLabelPos.x} y={yLabelPos.y} class="axis-label" text-anchor="end">{yAxisLabel || 'y'}</text>
        <text x={zLabelPos.x} y={zLabelPos.y} class="axis-label" text-anchor="end">{zAxisLabel || 'z'}</text>

        <!-- X tick labels -->
        {#each xTickLabels as t}
            <text x={t.x} y={t.y} class="tick-label" text-anchor="middle">{fmt(t.value)}</text>
        {/each}

        <!-- Z tick labels -->
        {#each zTickLabels as t}
            <text x={t.x} y={t.y} class="tick-label" text-anchor="end">{fmt(t.value)}</text>
        {/each}

        <!-- Y tick labels -->
        {#each yTickLabels as t}
            <text x={t.x} y={t.y} class="tick-label" text-anchor="end">{fmt(t.value)}</text>
        {/each}

        <!-- Data points -->
        {#each projected as [px, py], idx}
            <circle cx={px} cy={py} r="3" class="data-dot"
                on:mouseenter={() => hovered = { px, py, x: points[idx][0], y: points[idx][1], z: points[idx][2] }}
                on:mouseleave={() => hovered = null}
            />
        {/each}

        <!-- hover tooltip -->
        {#if hovered}
            {@const label = `x: ${fmt(hovered.x)}  y: ${fmt(hovered.y)}  z: ${fmt(hovered.z)}`}
            <rect x={hovered.px + 8} y={hovered.py - 28} width={label.length * 6.5 + 16} height="24" rx="3" class="tooltip-bg" />
            <text x={hovered.px + 16} y={hovered.py - 12} class="tooltip-text">{label}</text>
        {/if}
    </svg>
</div>

<style>
    .plot-container {
        width: 100%;
        max-width: 600px;
        margin: 12px 0;
        background: var(--bg-page);
    }

    svg {
        display: block;
        width: 100%;
        height: auto;
    }

    .grid {
        stroke: var(--border);
        stroke-width: 0.5;
    }

    .axis-x {
        stroke: #cc3333;
        stroke-width: 1;
    }

    .axis-y {
        stroke: #33aa33;
        stroke-width: 1;
    }

    .axis-z {
        stroke: #3366cc;
        stroke-width: 1;
    }

    .axis-label {
        font-family: 'IBM Plex Mono', monospace;
        font-size: 11px;
        font-weight: bold;
        fill: var(--text-muted);
    }

    .tick-label {
        font-family: 'IBM Plex Mono', monospace;
        font-size: 10px;
        fill: var(--text-faint);
    }

    .data-dot {
        fill: #55775C;
        cursor: crosshair;
    }

    .data-dot:hover {
        fill: #3d5a43;
        r: 5;
    }

    .tooltip-bg {
        fill: var(--toast-bg);
        fill-opacity: 0.85;
        pointer-events: none;
    }

    .tooltip-text {
        font-family: 'IBM Plex Mono', monospace;
        font-size: 11px;
        fill: var(--toast-text);
        pointer-events: none;
    }

    .plot-title {
        font-family: 'IBM Plex Sans', sans-serif;
        font-size: 12px;
        font-weight: 600;
        fill: var(--text-secondary);
    }
</style>
