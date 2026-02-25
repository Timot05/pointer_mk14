<script lang="ts">
    import ThrelteViewer from './lib/components/ThrelteViewer.svelte';
    import Editor from './lib/components/Editor.svelte';
    import HelpPage from './lib/components/HelpPage.svelte';
    import PlotChart from './lib/components/PlotChart.svelte';
    import PlotChart3D from './lib/components/PlotChart3D.svelte';
    import SurfacePlot3D from './lib/components/SurfacePlot3D.svelte';
    import { marked } from 'marked';
    import { onMount, onDestroy } from 'svelte';

    // Custom renderer: auto-embed YouTube videos from image syntax
    const renderer = new marked.Renderer();
    const defaultImage = renderer.image.bind(renderer);
    renderer.image = function({ href, title, text }) {
        const ytMatch = href?.match(/(?:youtube\.com\/watch\?v=|youtu\.be\/)([a-zA-Z0-9_-]{11})/);
        if (ytMatch) {
            const id = ytMatch[1];
            return `<iframe width="100%" height="315" src="https://www.youtube.com/embed/${id}" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture" allowfullscreen style="border-radius: 6px; margin: 8px 0;"></iframe>`;
        }
        return defaultImage({ href, title, text });
    };
    marked.use({ renderer });
    import { initWasm, wasmEvalCode, wasmResolveModel, cancelPending } from './lib/wasm';

    let useWasm = false;

    type NodeTransform = {
        pos: [number, number, number];
        quat: [number, number, number, number];
    };

    type ModelNode = {
        id: number;
        name: string | null;
        node_type: string;
        previous: number | null;
        transform: NodeTransform;
        spans?: [number, number][];
        variables?: NodeVariable[];
    };

    type NodeVariable = {
        var_id: number;
        label: string;
        name: string;
        status: 'const' | 'solved' | 'free';
        value: number;
    };

    type ModelVariable = {
        id: number;
        name: string;
        status: 'const' | 'solved' | 'free';
        value: number;
    };

    type OutputSection =
        | { type: 'text'; content: string; verbose?: boolean }
        | { type: '3d'; id: number; nodes: ModelNode[]; variables: ModelVariable[]; controls: ModelVariable[]; meshes?: { url: string; node_id: number }[]; geometries?: { vertices: number[][]; triangles: number[][]; node_id: number }[]; camera?: NodeTransform }
        | { type: 'plot'; points: [number, number][]; labels?: string[] }
        | { type: 'plot3d'; points: [number, number, number][]; labels?: string[] }
        | { type: 'surface3d'; rows: [number, number, number][][]; labels?: string[] }
        | { type: 'animation'; frames: { nodes: ModelNode[]; meshes: { url: string; node_id: number }[]; camera?: NodeTransform }[] }
        | { type: 'warning'; content: string };

    type ModelConfig = {
        free_vars: number[];
        var_values: Record<number, number>;
    };

    let sections: OutputSection[] = [];
    $: warnings = sections.filter((s): s is { type: 'warning'; content: string } => s.type === 'warning').slice(0, 1);
    let mainEl: HTMLElement;
    let initialCode = '';
    let highlightSpans: [number, number][] | null = null;

    let page: 'main' | 'help' = window.location.pathname === '/help' ? 'help' : 'main';
    let dark = new URLSearchParams(window.location.search).has('dark');
    $: document.documentElement.classList.toggle('dark', dark);

    let loadDropdownOpen = false;
    let mobileTab: 'output' | 'code' = 'output';
    let editorRef: Editor;
    let showVerbose = false;
    let evaluating = false;
    let spinnerFrame = 0;
    let spinnerInterval: ReturnType<typeof setInterval> | null = null;
    const spinnerChars = ['⠋','⠙','⠹','⠸','⠼','⠴','⠦','⠧','⠇','⠏'];

    // Per-model configs for runtime re-solving
    let modelConfigs: Record<number, ModelConfig> = {};
    let configVersion = 0;
    let updateInFlight: Record<number, boolean> = {};
    let updateDirty: Record<number, boolean> = {};
    let modelWarnings: Record<number, string | null> = {};

    // Animation playback state (keyed by section index)
    let animationPlaying: Record<number, boolean> = {};
    let animationFrame: Record<number, number> = {};
    let animationRafId: Record<number, number | null> = {};
    let animationLastTime: Record<number, number> = {};
    const ANIMATION_FPS = 30;

    function toggleAnimation(idx: number, frameCount: number) {
        if (animationPlaying[idx]) {
            // Pause
            animationPlaying[idx] = false;
            if (animationRafId[idx] != null) {
                cancelAnimationFrame(animationRafId[idx]!);
                animationRafId[idx] = null;
            }
        } else {
            // Play
            animationPlaying[idx] = true;
            animationLastTime[idx] = performance.now();
            const step = (now: number) => {
                if (!animationPlaying[idx]) return;
                const elapsed = now - animationLastTime[idx];
                if (elapsed >= 1000 / ANIMATION_FPS) {
                    animationLastTime[idx] = now;
                    const cur = animationFrame[idx] || 0;
                    animationFrame[idx] = (cur + 1) % frameCount;
                }
                animationRafId[idx] = requestAnimationFrame(step);
            };
            animationRafId[idx] = requestAnimationFrame(step);
        }
    }

    function getConfig(modelId: number): ModelConfig {
        if (!modelConfigs[modelId]) {
            modelConfigs[modelId] = { free_vars: [], var_values: {} };
        }
        return modelConfigs[modelId];
    }

    async function updateModel(modelId: number) {
        if (updateInFlight[modelId]) {
            updateDirty[modelId] = true;
            return;
        }
        updateInFlight[modelId] = true;
        try {
            const config = getConfig(modelId);
            let data: any;
            if (useWasm) {
                data = await wasmResolveModel(modelId, config);
            } else {
                const response = await fetch(`/model/${modelId}`, {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(config),
                });
                if (!response.ok) throw new Error(`HTTP ${response.status}`);
                data = await response.json();
            }
            // Patch the section in-place
            for (const section of sections) {
                if (section.type === '3d' && section.id === modelId) {
                    section.nodes = data.nodes;
                    section.variables = data.variables;
                    if (data.controls) section.controls = data.controls;
                    if (data.meshes) section.meshes = data.meshes;
                    if (data.geometries) section.geometries = data.geometries;
                }
            }
            modelWarnings[modelId] = data.warning || null;
            modelWarnings = modelWarnings; // trigger reactivity
            sections = sections; // trigger reactivity
        } catch (error) {
            console.error('Error updating model:', error);
        }
        updateInFlight[modelId] = false;
        if (updateDirty[modelId]) {
            updateDirty[modelId] = false;
            updateModel(modelId);
        }
    }

    function setVarValue(modelId: number, varId: number, value: number) {
        const config = getConfig(modelId);
        config.var_values[varId] = value;
        configVersion++;
        updateModel(modelId);
    }

    function toggleFreeVar(modelId: number, varId: number) {
        const config = getConfig(modelId);
        const idx = config.free_vars.indexOf(varId);
        if (idx >= 0) {
            config.free_vars.splice(idx, 1);
        } else {
            config.free_vars.push(varId);
        }
        configVersion++;
        updateModel(modelId);
    }

    function isToggledFree(modelId: number, varId: number): boolean {
        const config = getConfig(modelId);
        return config.free_vars.includes(varId);
    }

    function getDisplayValue(modelId: number, v: ModelVariable): number {
        const config = getConfig(modelId);
        if (varId(v) in config.var_values) {
            return config.var_values[varId(v)];
        }
        return v.value;
    }

    function varId(v: ModelVariable): number {
        return v.id;
    }

    function startDrag(modelId: number, v: ModelVariable, startX: number, isTouch: boolean = false) {
        const startVal = getDisplayValue(modelId, v);
        const sensitivity = 0.005;

        if (isTouch) {
            function onTouchMove(e: TouchEvent) {
                e.preventDefault();
                const dx = e.touches[0].clientX - startX;
                setVarValue(modelId, varId(v), startVal + dx * sensitivity);
            }
            function onTouchEnd() {
                window.removeEventListener('touchmove', onTouchMove);
                window.removeEventListener('touchend', onTouchEnd);
            }
            window.addEventListener('touchmove', onTouchMove, { passive: false });
            window.addEventListener('touchend', onTouchEnd);
        } else {
            function onMove(e: MouseEvent) {
                const dx = e.clientX - startX;
                setVarValue(modelId, varId(v), startVal + dx * sensitivity);
            }
            function onUp() {
                window.removeEventListener('mousemove', onMove);
                window.removeEventListener('mouseup', onUp);
            }
            window.addEventListener('mousemove', onMove);
            window.addEventListener('mouseup', onUp);
        }
    }

    let examples: { name: string; file: string }[] = [];
    let activeExample: string = '';

    let scrollToTopOnEval = false;

    async function loadExample(file: string) {
        activeExample = file;
        loadDropdownOpen = false;
        modelConfigs = {};
        configVersion = 0;
        scrollToTopOnEval = true;
        try {
            const response = await fetch(`/examples/${file}`);
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const code = await response.text();
            if (page !== 'main') {
                initialCode = code;
                navigateTo('main');
            } else if (editorRef) {
                editorRef.setCode(code);
                evalCode(code);
            }
        } catch (error) {
            console.error('Error loading example:', error);
        }
    }

    async function evalCode(code: string) {
        modelConfigs = {};
        configVersion = 0;
        // Stop any running animations
        for (const id of Object.keys(animationRafId)) {
            const rafId = animationRafId[Number(id)];
            if (rafId != null) cancelAnimationFrame(rafId);
        }
        animationPlaying = {};
        animationFrame = {};
        animationRafId = {};
        animationLastTime = {};
        // Cancel any in-flight WASM evaluation
        if (useWasm && evaluating) {
            await cancelPending();
        }
        evaluating = true;
        spinnerFrame = 0;
        spinnerInterval = setInterval(() => { spinnerFrame = (spinnerFrame + 1) % spinnerChars.length; }, 80);
        try {
            let data: OutputSection[];
            if (useWasm) {
                data = await wasmEvalCode(code);
            } else {
                const response = await fetch('/eval', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ code }),
                });
                if (!response.ok) throw new Error(`HTTP ${response.status}`);
                data = await response.json();
            }
            sections = data;
            // Auto-play animations
            const savedScroll = mainEl ? mainEl.scrollTop : 0;
            requestAnimationFrame(() => {
                if (mainEl) mainEl.scrollTop = scrollToTopOnEval ? 0 : savedScroll;
                scrollToTopOnEval = false;
                for (let idx = 0; idx < sections.length; idx++) {
                    const s = sections[idx];
                    if (s.type === 'animation' && s.frames.length > 1) {
                        toggleAnimation(idx, s.frames.length);
                    }
                }
            });
        } catch (error: any) {
            if (error.message === 'cancelled') return;
            sections = [{ type: 'text', content: error.message || String(error) }];
        }
        if (spinnerInterval) { clearInterval(spinnerInterval); spinnerInterval = null; }
        evaluating = false;
    }

    function navigateTo(p: 'main' | 'help') {
        page = p;
        history.pushState(null, '', p === 'help' ? '/help' : '/');
    }

    function handlePopState() {
        page = window.location.pathname === '/help' ? 'help' : 'main';
    }

    function handleWindowClick(e: MouseEvent) {
        if (loadDropdownOpen) {
            const target = e.target as HTMLElement;
            if (!target.closest('.nav-item')) {
                loadDropdownOpen = false;
            }
        }
    }

    onMount(async () => {
        window.addEventListener('click', handleWindowClick);
        window.addEventListener('popstate', handlePopState);
        try {
            await initWasm();
            useWasm = true;
            console.log('WASM solver loaded');
        } catch (e) {
            console.warn('WASM solver not available, using server fallback:', e);
        }
        try {
            const response = await fetch('/examples/index.json');
            if (response.ok) {
                examples = await response.json();
                if (examples.length > 0) {
                    loadExample(examples[0].file);
                }
            }
        } catch (error) {
            console.error('Error fetching examples:', error);
        }

        // File watcher: Vite plugin sends HMR events when WATCH env var is set
        if (import.meta.hot) {
            import.meta.hot.on('dek-update', (data: { content: string }) => {
                if (editorRef) editorRef.setCode(data.content);
            });
        }
    });

    onDestroy(() => {
        window.removeEventListener('click', handleWindowClick);
        window.removeEventListener('popstate', handlePopState);
    });
</script>

<!-- svelte-ignore a11y-click-events-have-key-events -->
<!-- svelte-ignore a11y-no-static-element-interactions -->
<div class="page">
    <header>
        <a class="logo" href="https://dekal.sh">Dekal</a>
        <nav>
            <span class="nav-link" on:click={() => { if (editorRef) initialCode = editorRef.getCode(); navigateTo('help'); loadDropdownOpen = false; }}>Help</span>
        </nav>
        <label class="theme-toggle" title="Toggle dark mode">
            <input type="checkbox" bind:checked={dark} />
            <span class="toggle-track">
                <span class="toggle-thumb"></span>
            </span>
        </label>
    </header>
    {#if page === 'help'}
        <HelpPage />
    {:else}
    <div class="example-tabs">
        {#each examples as ex}
            <button class="example-tab" class:active={activeExample === ex.file} on:click={() => loadExample(ex.file)}>{ex.name}</button>
        {/each}
    </div>
    <div class="mobile-tabs">
        <button class="mobile-tab" class:active={mobileTab === 'output'} on:click={() => mobileTab = 'output'}>Output</button>
        <button class="mobile-tab" class:active={mobileTab === 'code'} on:click={() => mobileTab = 'code'}>Code</button>
    </div>
    <div class="content">
        <aside class="editor-pane" class:mobile-hidden={mobileTab !== 'code'}>
            {#if initialCode !== undefined}
                <Editor bind:this={editorRef} {initialCode} onEval={evalCode} {highlightSpans} />
            {/if}
        </aside>
        <div class="output-pane" class:mobile-hidden={mobileTab !== 'output'}>
        <main bind:this={mainEl}>
          <div class="main-inner">
            {#if sections.length === 0}
                <pre class="empty">waiting for compiler output...</pre>
            {/if}
            {#each sections as section, i}
                {#if section.type === 'warning'}
                    <!-- rendered as toast -->
                {:else if section.type === 'text' && section.verbose === true && !showVerbose}
                    <!-- hidden -->
                {:else}
                {#if i > 0}
                    <hr class="section-divider" />
                {/if}
                {#if section.type === 'text'}
                    <div class="markdown-body">{@html marked(section.content)}</div>
                {:else if section.type === 'plot'}
                    <PlotChart points={section.points} labels={section.labels || null} />
                {:else if section.type === 'plot3d'}
                    <PlotChart3D points={section.points} labels={section.labels || null} />
                {:else if section.type === 'surface3d'}
                    <SurfacePlot3D rows={section.rows} labels={section.labels || null} />
                {:else if section.type === 'animation'}
                    <div class="animation-controls">
                        <button on:click={() => toggleAnimation(i, section.frames.length)}>
                            {animationPlaying[i] ? '⏸' : '▶'}
                        </button>
                        <input type="range" min={0} max={section.frames.length - 1}
                            bind:value={animationFrame[i]}
                            on:input={() => { animationPlaying[i] = false; if (animationRafId[i] != null) { cancelAnimationFrame(animationRafId[i]); animationRafId[i] = null; } }}
                        />
                        <span>{(animationFrame[i] || 0) + 1} / {section.frames.length}</span>
                    </div>
                    <div class="viewer-block">
                        <ThrelteViewer
                            compiledModel={{
                                nodes: section.frames[animationFrame[i] || 0]?.nodes || [],
                                variables: [],
                                meshes: section.frames[animationFrame[i] || 0]?.meshes || []
                            }}
                            camera={section.frames[0]?.camera}
                            {dark}
                        />
                    </div>
                {:else if section.type === '3d'}
                    {#if section.controls.length > 0}
                        <div class="controls-hint">click and drag those values:</div>
                        <div class="controls-strip">
                            {#each section.controls as v (v.id)}
                                {@const isFree = v.status === 'free' || v.status === 'solved' || isToggledFree(section.id, v.id)}
                                <div class="control-row">
                                    <span class="control-name">{v.name}</span>
                                    <span
                                        class="control-value"
                                        class:disabled={isFree}
                                        on:mousedown={(e) => { if (!isFree) startDrag(section.id, v, e.clientX); }}
                                        on:touchstart={(e) => { if (!isFree) { e.preventDefault(); startDrag(section.id, v, e.touches[0].clientX, true); } }}
                                    >{v.value.toFixed(4)}</span>
                                    <label class="free-toggle" title="Unknown (let the solver decide)">
                                        <input
                                            type="checkbox"
                                            checked={isFree}
                                            on:change={() => toggleFreeVar(section.id, v.id)}
                                        />
                                        <span>?</span>
                                    </label>
                                </div>
                            {/each}
                        </div>
                    {/if}
                    <div class="viewer-block">
                        <ThrelteViewer
                            compiledModel={{ nodes: section.nodes, variables: section.variables, meshes: section.meshes || [], geometries: section.geometries || [] }}
                            camera={section.camera}
                            onNodeHover={(node) => {
                                highlightSpans = node.spans?.length ? node.spans : null;
                            }}
                            onNodeHoverEnd={() => {
                                highlightSpans = null;
                            }}
                            {dark}
                        />
                        {#if modelWarnings[section.id]}
                            <div class="viewer-warning-dot" title={modelWarnings[section.id]}>●</div>
                        {/if}
                    </div>
                {/if}
                {/if}
            {/each}
          </div>
        </main>
            {#if evaluating}
                <div class="eval-toast">{spinnerChars[spinnerFrame]} Evaluating</div>
            {:else if warnings.length > 0}
                <!-- warnings shown as dots on individual 3D views -->
            {/if}
        </div>
    </div>
    {/if}
</div>

<style>
    .page {
        display: flex;
        flex-direction: column;
        height: 100vh;
        font-family: 'IBM Plex Sans', sans-serif;
        background: var(--bg-page);
        color: var(--text-primary);
    }

    header {
        display: flex;
        align-items: center;
        gap: 24px;
        padding: 8px 16px;
        font-size: 14px;
        border-bottom: 1px solid var(--border);
        background: var(--bg-surface);
        letter-spacing: 0.05em;
    }

    .logo {
        font-weight: bold;
        cursor: pointer;
        user-select: none;
        color: #55775C;
        text-decoration: none;
    }

    .logo:hover {
        color: #3d5a43;
    }

    nav {
        display: flex;
        align-items: center;
        gap: 16px;
        flex: 1;
    }

    .nav-item {
        position: relative;
    }

    .nav-link {
        cursor: pointer;
        font-weight: normal;
        color: var(--text-muted);
    }

    .nav-link:hover {
        color: var(--text-primary);
    }

    .theme-toggle {
        display: flex;
        align-items: center;
        cursor: pointer;
        user-select: none;
    }

    .theme-toggle input {
        display: none;
    }

    .toggle-track {
        position: relative;
        width: 32px;
        height: 18px;
        background: var(--border);
        border-radius: 9px;
        transition: background 0.2s;
    }

    .theme-toggle input:checked ~ .toggle-track {
        background: #80BE8C;
    }

    .toggle-thumb {
        position: absolute;
        top: 2px;
        left: 2px;
        width: 14px;
        height: 14px;
        background: var(--bg-page);
        border-radius: 50%;
        transition: transform 0.2s;
    }

    .theme-toggle input:checked ~ .toggle-track .toggle-thumb {
        transform: translateX(14px);
    }

    .example-tabs {
        display: flex;
        gap: 0;
        overflow-x: auto;
        background: var(--bg-surface);
        border-bottom: 1px solid var(--border);
        scrollbar-width: none;
    }

    .example-tabs::-webkit-scrollbar {
        display: none;
    }

    .example-tab {
        padding: 6px 14px;
        border: none;
        background: none;
        font-family: 'IBM Plex Sans', sans-serif;
        font-size: 12px;
        color: var(--text-muted);
        cursor: pointer;
        white-space: nowrap;
        border-bottom: 2px solid transparent;
        letter-spacing: 0.03em;
    }

    .example-tab:hover {
        color: var(--text-primary);
    }

    .example-tab.active {
        color: var(--text-primary);
        border-bottom-color: #80BE8C;
    }

    .content {
        display: flex;
        flex: 1;
        overflow: hidden;
    }

    .editor-pane {
        width: 40%;
        min-width: 300px;
        border-right: 1px solid var(--border);
        overflow: hidden;
    }

    main {
        height: 100%;
        overflow-y: auto;
        padding: 16px;
    }

    .main-inner {
        max-width: 960px;
        margin: 0 auto;
    }

    pre {
        margin: 0 0 12px 0;
        white-space: pre-wrap;
        word-wrap: break-word;
        font-family: 'IBM Plex Mono', monospace;
        font-size: 13px;
        line-height: 1.5;
    }

    pre.empty {
        color: var(--text-faint);
    }

    .markdown-body {
        font-size: 14px;
        line-height: 1.6;
        color: var(--text-primary);
        word-wrap: break-word;
    }

    .markdown-body :global(h1) {
        font-size: 1.6em;
        font-weight: 700;
        margin: 0 0 8px 0;
        line-height: 1.3;
    }

    .markdown-body :global(h2) {
        font-size: 1.3em;
        font-weight: 600;
        margin: 0 0 8px 0;
        line-height: 1.3;
    }

    .markdown-body :global(h3) {
        font-size: 1.1em;
        font-weight: 600;
        margin: 0 0 6px 0;
        line-height: 1.4;
    }

    .markdown-body :global(p) {
        margin: 0 0 8px 0;
    }

    .markdown-body :global(p:last-child) {
        margin-bottom: 0;
    }

    .markdown-body :global(img) {
        max-width: 100%;
        border-radius: 4px;
    }

    .markdown-body :global(code) {
        font-family: 'IBM Plex Mono', monospace;
        font-size: 13px;
        background: var(--bg-surface);
        padding: 1px 4px;
        border-radius: 2px;
    }

    .markdown-body :global(pre) {
        background: var(--bg-surface);
        padding: 8px 12px;
        border-radius: 4px;
        overflow-x: auto;
    }

    .markdown-body :global(a) {
        color: var(--link-color);
    }

    .section-divider {
        border: none;
        border-top: 1px solid var(--border);
        margin: 12px 0;
    }

    .viewer-block {
        position: relative;
        width: 100%;
        height: 500px;
        margin: 12px 0;
        border: 1px solid var(--border);
        border-radius: 2px;
    }

    .controls-hint {
        font-size: 12px;
        color: var(--text-secondary);
        font-weight: 500;
        padding: 6px 8px;
        margin-top: 12px;
        background: var(--bg-surface);
        border: 1px solid var(--border);
        border-bottom: none;
        border-radius: 2px 2px 0 0;
        letter-spacing: 0.03em;
    }

    .controls-strip {
        display: flex;
        flex-wrap: wrap;
        gap: 4px 16px;
        padding: 6px 8px;
        background: var(--bg-surface);
        border: 1px solid var(--border);
        border-bottom: none;
        border-radius: 0;
        margin-top: 0;
        font-size: 13px;
    }

    .animation-controls {
        display: flex;
        align-items: center;
        gap: 8px;
        padding: 6px 8px;
        background: var(--bg-surface);
        border: 1px solid var(--border);
        border-bottom: none;
        border-radius: 2px 2px 0 0;
        margin-top: 12px;
        font-size: 13px;
        font-family: 'IBM Plex Mono', monospace;
    }

    .animation-controls button {
        background: none;
        border: 1px solid var(--border);
        border-radius: 3px;
        cursor: pointer;
        padding: 2px 8px;
        font-size: 14px;
        line-height: 1;
        color: var(--text-primary);
    }

    .animation-controls button:hover {
        background: var(--bg-surface-hover);
    }

    .animation-controls input[type="range"] {
        flex: 1;
        accent-color: #80BE8C;
        height: 4px;
        -webkit-appearance: none;
        appearance: none;
        background: var(--border);
        border-radius: 2px;
        outline: none;
    }

    .animation-controls input[type="range"]::-webkit-slider-thumb {
        -webkit-appearance: none;
        appearance: none;
        width: 6px;
        height: 14px;
        border-radius: 2px;
        background: #80BE8C;
        cursor: pointer;
    }

    .animation-controls input[type="range"]::-moz-range-thumb {
        width: 6px;
        height: 14px;
        border-radius: 2px;
        background: #80BE8C;
        border: none;
        cursor: pointer;
    }

    .animation-controls input[type="range"]::-moz-range-track {
        height: 4px;
        background: var(--border);
        border-radius: 2px;
    }

    .animation-controls span {
        color: var(--text-muted);
        white-space: nowrap;
    }

    .control-row {
        display: flex;
        align-items: center;
        gap: 6px;
    }

    .free-toggle {
        display: flex;
        align-items: center;
        gap: 3px;
        cursor: pointer;
        font-size: 11px;
        color: var(--text-faint);
        user-select: none;
    }

    .free-toggle input {
        margin: 0;
        cursor: pointer;
        accent-color: #80BE8C;
    }

    .control-name {
        color: var(--text-secondary);
        font-weight: bold;
    }

    .control-value {
        color: var(--text-primary);
        cursor: ew-resize;
        user-select: none;
        padding: 1px 4px;
        border-radius: 2px;
    }

    .control-value:hover {
        background: var(--bg-surface-hover);
    }

    .control-value.disabled {
        color: var(--text-disabled);
        cursor: default;
    }

    .control-value.disabled:hover {
        background: transparent;
    }

    .output-pane {
        position: relative;
        flex: 1;
        overflow: hidden;
    }

    .verbose-toggle {
        position: absolute;
        top: 8px;
        right: 8px;
        z-index: 10;
        display: flex;
        align-items: center;
        gap: 4px;
        font-size: 12px;
        color: var(--text-faint);
        cursor: pointer;
        user-select: none;
        background: var(--bg-surface);
        border: 1px solid var(--border);
        border-radius: 3px;
        padding: 3px 8px;
    }

    .verbose-toggle:hover {
        color: var(--text-muted);
    }

    .verbose-toggle input {
        margin: 0;
        cursor: pointer;
        accent-color: #80BE8C;
    }

    .eval-toast {
        position: absolute;
        bottom: 12px;
        left: 50%;
        transform: translateX(-50%);
        background: var(--toast-bg);
        color: var(--toast-text);
        font-family: 'IBM Plex Mono', monospace;
        font-size: 12px;
        padding: 6px 16px;
        border-radius: 4px;
        opacity: 0.85;
        pointer-events: none;
    }

    .viewer-warning-dot {
        position: absolute;
        top: 6px;
        right: 10px;
        z-index: 10;
        color: #c49b2a;
        font-size: 12px;
        pointer-events: none;
        z-index: 10;
    }

    .mobile-tabs {
        display: none;
    }

    @media (max-width: 768px) {
        .mobile-tabs {
            display: flex;
            border-bottom: 1px solid var(--border);
            background: var(--bg-surface);
        }

        .mobile-tab {
            flex: 1;
            padding: 8px;
            border: none;
            background: none;
            font-family: 'IBM Plex Sans', sans-serif;
            font-size: 13px;
            color: var(--text-muted);
            cursor: pointer;
            border-bottom: 2px solid transparent;
        }

        .mobile-tab.active {
            color: var(--text-primary);
            border-bottom-color: #80BE8C;
        }

        .content {
            flex-direction: column;
        }

        .editor-pane {
            width: 100%;
            min-width: 0;
            flex: 1;
            border-right: none;
        }

        .output-pane {
            flex: 1;
        }

        .mobile-hidden {
            display: none !important;
        }
    }
</style>
