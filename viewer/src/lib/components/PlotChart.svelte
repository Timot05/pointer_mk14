<script lang="ts">
    export let points: [number, number][] = [];
    export let labels: string[] | null = null;

    $: title = labels && labels.length > 0 ? labels[0] : null;
    $: xLabel = labels && labels.length > 1 ? labels[1] : null;
    $: yLabel = labels && labels.length > 2 ? labels[2] : null;

    const width = 600;
    const height = 250;
    const pad = { top: 16, right: 20, bottom: 32, left: 52 };

    $: plotW = width - pad.left - pad.right;
    $: plotH = height - pad.top - pad.bottom;

    $: xs = points.map(p => p[0]);
    $: ys = points.map(p => p[1]);

    $: xMin = xs.length ? Math.min(...xs) : 0;
    $: xMax = xs.length ? Math.max(...xs) : 1;
    $: yMin = ys.length ? Math.min(...ys) : 0;
    $: yMax = ys.length ? Math.max(...ys) : 1;

    // Add padding to range so points aren't on edges
    $: xRange = xMax - xMin || 1;
    $: yRange = yMax - yMin || 1;
    $: xLo = xMin - xRange * 0.05;
    $: xHi = xMax + xRange * 0.05;
    $: yLo = yMin - yRange * 0.05;
    $: yHi = yMax + yRange * 0.05;

    function sx(v: number) { return pad.left + ((v - xLo) / (xHi - xLo)) * plotW; }
    function sy(v: number) { return pad.top + plotH - ((v - yLo) / (yHi - yLo)) * plotH; }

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

    $: xTicks = ticks(xLo, xHi, 6);
    $: yTicks = ticks(yLo, yHi, 5);

    function fmt(v: number): string {
        if (Math.abs(v) < 1e-10) return '0';
        if (Math.abs(v) >= 1000 || (Math.abs(v) < 0.01 && v !== 0)) return v.toExponential(1);
        const s = v.toPrecision(3);
        return parseFloat(s).toString();
    }

    $: polyline = points.map(p => `${sx(p[0])},${sy(p[1])}`).join(' ');

    let hovered: { px: number; py: number; x: number; y: number } | null = null;
</script>

<div class="plot-container">
    <svg viewBox="0 0 {width} {height}" preserveAspectRatio="xMidYMid meet">
        <!-- gridlines -->
        {#each xTicks as t}
            <line x1={sx(t)} y1={pad.top} x2={sx(t)} y2={pad.top + plotH} class="grid" />
        {/each}
        {#each yTicks as t}
            <line x1={pad.left} y1={sy(t)} x2={pad.left + plotW} y2={sy(t)} class="grid" />
        {/each}

        <!-- axes -->
        <line x1={pad.left} y1={pad.top + plotH} x2={pad.left + plotW} y2={pad.top + plotH} class="axis" />
        <line x1={pad.left} y1={pad.top} x2={pad.left} y2={pad.top + plotH} class="axis" />

        <!-- x tick labels -->
        {#each xTicks as t}
            <text x={sx(t)} y={pad.top + plotH + 16} class="tick-label" text-anchor="middle">{fmt(t)}</text>
        {/each}

        <!-- y tick labels -->
        {#each yTicks as t}
            <text x={pad.left - 8} y={sy(t) + 4} class="tick-label" text-anchor="end">{fmt(t)}</text>
        {/each}

        <!-- title -->
        {#if title}
            <text x={pad.left + plotW / 2} y={pad.top - 4} class="plot-title" text-anchor="middle">{title}</text>
        {/if}

        <!-- axis labels -->
        {#if xLabel}
            <text x={pad.left + plotW / 2} y={height - 2} class="axis-label-text" text-anchor="middle">{xLabel}</text>
        {/if}
        {#if yLabel}
            <text x={12} y={pad.top + plotH / 2} class="axis-label-text" text-anchor="middle" transform="rotate(-90, 12, {pad.top + plotH / 2})">{yLabel}</text>
        {/if}

        <!-- data line -->
        {#if points.length > 1}
            <polyline points={polyline} class="data-line" />
        {/if}

        <!-- data points -->
        {#each points as p}
            <circle cx={sx(p[0])} cy={sy(p[1])} r="3" class="data-dot"
                on:mouseenter={() => hovered = { px: sx(p[0]), py: sy(p[1]), x: p[0], y: p[1] }}
                on:mouseleave={() => hovered = null}
            />
        {/each}

        <!-- hover tooltip -->
        {#if hovered}
            {@const label = `x: ${fmt(hovered.x)}  y: ${fmt(hovered.y)}`}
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

    .axis {
        stroke: var(--text-faint);
        stroke-width: 1;
    }

    .tick-label {
        font-family: 'IBM Plex Mono', monospace;
        font-size: 10px;
        fill: var(--text-faint);
    }

    .data-line {
        fill: none;
        stroke: #55775C;
        stroke-width: 2;
        stroke-linejoin: round;
        stroke-linecap: round;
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

    .axis-label-text {
        font-family: 'IBM Plex Sans', sans-serif;
        font-size: 10px;
        fill: var(--text-muted);
    }
</style>
