<script lang="ts">
    export let rows: [number, number, number][][] = [];
    export let labels: string[] | null = null;

    $: title = labels && labels.length > 0 ? labels[0] : null;
    $: xAxisLabel = labels && labels.length > 1 ? labels[1] : null;
    $: yAxisLabel = labels && labels.length > 2 ? labels[2] : null;
    $: zAxisLabel = labels && labels.length > 3 ? labels[3] : null;

    $: dataRows = rows;

    const width = 600;
    const height = 400;
    const pad = { top: 24, right: 40, bottom: 24, left: 40 };

    $: plotW = width - pad.left - pad.right;
    $: plotH = height - pad.top - pad.bottom;

    // Flatten all points for range computation
    $: allPoints = dataRows.flat();
    $: xs = allPoints.map(p => p[0]);
    $: ys = allPoints.map(p => p[1]);
    $: zs = allPoints.map(p => p[2]);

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

    // Z-up right-hand isometric: X left+down, Y right+down, Z straight up
    // Elevation 35° (close to true isometric 35.26°, avoids 2*sin=1 degeneracy at 30°)
    const elev = Math.PI * 35 / 180;
    const cosE = Math.cos(elev);
    const sinE = Math.sin(elev);
    $: scale = Math.min(plotW, plotH) * 0.42;
    $: cxPx = pad.left + plotW / 2;
    $: cyPx = pad.top + plotH / 2 + scale * 0.15;

    // Pre-project all grid points to screen coords
    $: projGrid = dataRows.map(row => row.map(p => {
        const nx = (p[0] - xLo) / (xHi - xLo);
        const ny = (p[1] - yLo) / (yHi - yLo);
        const nz = (p[2] - zLo) / (zHi - zLo);
        // X left+down, Y right+down, Z up
        const px = (ny - nx) * cosE * scale;
        const py = -(nx + ny) * sinE * scale + nz * scale;
        return [cxPx + px, cyPx - py] as [number, number];
    }));

    function projectPt(x: number, y: number, z: number): [number, number] {
        const nx = (x - xLo) / (xHi - xLo);
        const ny = (y - yLo) / (yHi - yLo);
        const nz = (z - zLo) / (zHi - zLo);
        const px = (ny - nx) * cosE * scale;
        const py = -(nx + ny) * sinE * scale + nz * scale;
        return [cxPx + px, cyPx - py];
    }

    // Axis endpoints
    $: originPx = projectPt(xLo, yLo, zLo);
    $: xEndPx = projectPt(xHi, yLo, zLo);
    $: yEndPx = projectPt(xLo, yHi, zLo);
    $: zEndPx = projectPt(xLo, yLo, zHi);

    function niceStep(range: number, targetTicks: number): number {
        const rough = range / targetTicks;
        const mag = Math.pow(10, Math.floor(Math.log10(rough)));
        const norm = rough / mag;
        if (norm < 1.5) return 1 * mag;
        if (norm < 3.5) return 2 * mag;
        if (norm < 7.5) return 5 * mag;
        return 10 * mag;
    }

    function tickVals(lo: number, hi: number, target: number): number[] {
        if (hi - lo < 1e-12) return [lo];
        const step = niceStep(hi - lo, target);
        const start = Math.ceil(lo / step) * step;
        const result: number[] = [];
        for (let v = start; v <= hi + step * 0.001; v += step) result.push(v);
        return result;
    }

    $: xTicks = tickVals(xLo, xHi, 5);
    $: yTicks = tickVals(yLo, yHi, 5);
    $: zTicks = tickVals(zLo, zHi, 4);

    function fmt(v: number): string {
        if (Math.abs(v) < 1e-10) return '0';
        if (Math.abs(v) >= 1000 || (Math.abs(v) < 0.01 && v !== 0)) return v.toExponential(1);
        return parseFloat(v.toPrecision(3)).toString();
    }

    // Floor grid on XY plane (Z = zLo)
    $: xGridLines = xTicks.map(t => ({ from: projectPt(t, yLo, zLo), to: projectPt(t, yHi, zLo) }));
    $: yGridLines = yTicks.map(t => ({ from: projectPt(xLo, t, zLo), to: projectPt(xHi, t, zLo) }));
    $: zGridLines = zTicks.map(t => ({ from: projectPt(xLo, yLo, t), to: projectPt(xHi, yLo, t) }));

    $: xTickLabels = xTicks.map(t => { const [px, py] = projectPt(t, yLo, zLo); return { x: px, y: py + 14, value: t }; });
    $: yTickLabels = yTicks.map(t => { const [px, py] = projectPt(xLo, t, zLo); return { x: px + 10, y: py + 6, value: t }; });
    $: zTickLabels = zTicks.map(t => { const [px, py] = projectPt(xLo, yLo, t); return { x: px - 10, y: py + 4, value: t }; });

    $: xLabelPos = (() => { const [px, py] = projectPt(xHi, yLo, zLo); return { x: px - 10, y: py + 6 }; })();
    $: yLabelPos = (() => { const [px, py] = projectPt(xLo, yHi, zLo); return { x: px + 10, y: py + 6 }; })();
    $: zLabelPos = (() => { const [px, py] = projectPt(xLo, yLo, zHi); return { x: px - 10, y: py - 4 }; })();

    // Color gradient: blue → green → yellow based on normalized Z
    function zColor(zNorm: number): string {
        let r: number, g: number, b: number;
        if (zNorm < 0.5) {
            const t = zNorm * 2;
            r = Math.round(30 * (1 - t) + 50 * t);
            g = Math.round(80 * (1 - t) + 160 * t);
            b = Math.round(180 * (1 - t) + 80 * t);
        } else {
            const t = (zNorm - 0.5) * 2;
            r = Math.round(50 * (1 - t) + 200 * t);
            g = Math.round(160 * (1 - t) + 190 * t);
            b = Math.round(80 * (1 - t) + 40 * t);
        }
        return `rgb(${r},${g},${b})`;
    }

    // Build quads from pre-projected grid
    $: quads = (() => {
        const result: { points: string; fill: string; depth: number; avgX: number; avgY: number; avgZ: number; cx: number; cy: number }[] = [];
        for (let i = 0; i < projGrid.length - 1; i++) {
            for (let j = 0; j < projGrid[i].length - 1; j++) {
                if (i + 1 >= projGrid.length || j + 1 >= projGrid[i + 1].length) continue;

                const s00 = projGrid[i][j];
                const s01 = projGrid[i][j + 1];
                const s11 = projGrid[i + 1][j + 1];
                const s10 = projGrid[i + 1][j];

                const d = dataRows;
                const avgX = (d[i][j][0] + d[i][j + 1][0] + d[i + 1][j + 1][0] + d[i + 1][j][0]) / 4;
                const avgY = (d[i][j][1] + d[i][j + 1][1] + d[i + 1][j + 1][1] + d[i + 1][j][1]) / 4;
                const avgZ = (d[i][j][2] + d[i][j + 1][2] + d[i + 1][j + 1][2] + d[i + 1][j][2]) / 4;
                const zNorm = zRange > 0 ? (avgZ - zMin) / zRange : 0.5;

                const depth = (s00[1] + s01[1] + s11[1] + s10[1]) / 4;

                result.push({
                    points: `${s00[0]},${s00[1]} ${s01[0]},${s01[1]} ${s11[0]},${s11[1]} ${s10[0]},${s10[1]}`,
                    fill: zColor(zNorm),
                    depth,
                    avgX, avgY, avgZ,
                    cx: (s00[0] + s01[0] + s11[0] + s10[0]) / 4,
                    cy: (s00[1] + s01[1] + s11[1] + s10[1]) / 4,
                });
            }
        }
        // Painter's algorithm: draw furthest (highest screen-Y) first
        result.sort((a, b) => b.depth - a.depth);
        return result;
    })();

    let hovered: { cx: number; cy: number; x: number; y: number; z: number } | null = null;
</script>

<div class="plot-container">
    <svg viewBox="0 0 {width} {height}" preserveAspectRatio="xMidYMid meet">
        <!-- Floor grid (XY plane at Z=zLo) -->
        {#each xGridLines as g}
            <line x1={g.from[0]} y1={g.from[1]} x2={g.to[0]} y2={g.to[1]} class="grid" />
        {/each}
        {#each yGridLines as g}
            <line x1={g.from[0]} y1={g.from[1]} x2={g.to[0]} y2={g.to[1]} class="grid" />
        {/each}
        {#each zGridLines as g}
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

        <!-- Axis labels: X=red(left+down), Y=green(right+down), Z=blue(up) -->
        <text x={xLabelPos.x} y={xLabelPos.y} class="axis-label" fill="#cc3333" text-anchor="end">{xAxisLabel || 'x'}</text>
        <text x={yLabelPos.x} y={yLabelPos.y} class="axis-label" fill="#33aa33">{yAxisLabel || 'y'}</text>
        <text x={zLabelPos.x} y={zLabelPos.y} class="axis-label" fill="#3366cc" text-anchor="end">{zAxisLabel || 'z'}</text>

        <!-- Tick labels -->
        {#each xTickLabels as t}
            <text x={t.x} y={t.y} class="tick-label" text-anchor="middle">{fmt(t.value)}</text>
        {/each}
        {#each yTickLabels as t}
            <text x={t.x} y={t.y} class="tick-label">{fmt(t.value)}</text>
        {/each}
        {#each zTickLabels as t}
            <text x={t.x} y={t.y} class="tick-label" text-anchor="end">{fmt(t.value)}</text>
        {/each}

        <!-- Surface quads -->
        {#each quads as quad}
            <polygon points={quad.points} fill={quad.fill} fill-opacity="0.75" stroke="black" stroke-opacity="0.12" stroke-width="0.5"
                on:mouseenter={() => hovered = { cx: quad.cx, cy: quad.cy, x: quad.avgX, y: quad.avgY, z: quad.avgZ }}
                on:mouseleave={() => hovered = null}
            />
        {/each}

        <!-- hover tooltip -->
        {#if hovered}
            {@const label = `x: ${fmt(hovered.x)}  y: ${fmt(hovered.y)}  z: ${fmt(hovered.z)}`}
            <rect x={hovered.cx + 8} y={hovered.cy - 28} width={label.length * 6.5 + 16} height="24" rx="3" class="tooltip-bg" />
            <text x={hovered.cx + 16} y={hovered.cy - 12} class="tooltip-text">{label}</text>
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
    }

    .tick-label {
        font-family: 'IBM Plex Mono', monospace;
        font-size: 10px;
        fill: var(--text-faint);
    }

    polygon {
        cursor: crosshair;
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
