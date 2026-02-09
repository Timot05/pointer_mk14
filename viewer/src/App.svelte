<script lang="ts">
    import ThrelteViewer from './lib/components/ThrelteViewer.svelte';
    import Editor from './lib/components/Editor.svelte';
    import { onMount, onDestroy } from 'svelte';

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
        | { type: 'text'; content: string }
        | { type: '3d'; nodes: ModelNode[]; variables: ModelVariable[] };

    let sections: OutputSection[] = [];
    let eventSource: EventSource | null = null;
    let mainEl: HTMLElement;
    let initialCode = '';
    let highlightSpans: [number, number][] | null = null;
    let selectedNode: ModelNode | null = null;

    function handleNodeClick(node: ModelNode) {
        selectedNode = node;
    }

    function dismissPanel() {
        selectedNode = null;
    }

    function formatNodeType(t: string): string {
        return t.replace(/_/g, ' ').replace(/\b\w/g, c => c.toUpperCase());
    }

    async function fetchOutput() {
        try {
            const response = await fetch('http://localhost:2014/output');
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data: OutputSection[] = await response.json();
            sections = data;
            requestAnimationFrame(() => {
                if (mainEl) mainEl.scrollTop = mainEl.scrollHeight;
            });
        } catch (error) {
            console.error('Error fetching output:', error);
        }
    }

    async function evalCode(code: string) {
        try {
            const response = await fetch('http://localhost:2014/eval', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ code }),
            });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data: OutputSection[] = await response.json();
            sections = data;
            requestAnimationFrame(() => {
                if (mainEl) mainEl.scrollTop = mainEl.scrollHeight;
            });
        } catch (error) {
            console.error('Error evaluating code:', error);
        }
    }

    function setupSSE() {
        eventSource = new EventSource('http://localhost:2014/updates');

        eventSource.onmessage = (event) => {
            const data: string = event.data || '';
            if (data.startsWith('update') || data.startsWith('initial:') || data.startsWith('ping:')) {
                fetchOutput();
            }
        };

        eventSource.onerror = () => {
            console.error('SSE connection error, reconnecting...');
            if (eventSource) eventSource.close();
            setTimeout(setupSSE, 5000);
        };
    }

    async function fetchInitialCode() {
        try {
            const response = await fetch('http://localhost:2014/source');
            if (response.ok) {
                initialCode = await response.text();
            }
        } catch {
            // Source endpoint not available, start with empty editor
        }
    }

    onMount(async () => {
        await fetchInitialCode();
        await evalCode(initialCode);
        setupSSE();
    });

    onDestroy(() => {
        if (eventSource) {
            eventSource.close();
        }
    });
</script>

<div class="page">
    <header>Dekal</header>
    <div class="content">
        <aside class="editor-pane">
            {#if initialCode !== undefined}
                <Editor {initialCode} onEval={evalCode} {highlightSpans} />
            {/if}
        </aside>
        <main bind:this={mainEl}>
            {#if sections.length === 0}
                <pre class="empty">waiting for compiler output...</pre>
            {/if}
            {#each sections as section, i}
                {#if section.type === 'text'}
                    <pre>{section.content}</pre>
                {:else if section.type === '3d'}
                    <div class="viewer-block">
                        <ThrelteViewer
                            compiledModel={{ nodes: section.nodes, variables: section.variables }}
                            onNodeHover={(node) => { highlightSpans = node.spans?.length ? node.spans : null; }}
                            onNodeHoverEnd={() => { highlightSpans = null; }}
                            onNodeClick={handleNodeClick}
                        />
                        {#if selectedNode}
                            <!-- svelte-ignore a11y-click-events-have-key-events -->
                            <!-- svelte-ignore a11y-no-static-element-interactions -->
                            <div class="panel-backdrop" on:click={dismissPanel}></div>
                            <div class="info-panel">
                                <div class="panel-header">
                                    <span class="panel-type">{formatNodeType(selectedNode.node_type)}</span>
                                    {#if selectedNode.name}
                                        <span class="panel-name">{selectedNode.name}</span>
                                    {/if}
                                </div>
                                {#if selectedNode.variables && selectedNode.variables.length > 0}
                                    <div class="panel-vars">
                                        {#each selectedNode.variables as v}
                                            <div class="panel-var-row">
                                                <input
                                                    type="checkbox"
                                                    disabled={v.status === 'free'}
                                                    checked={v.status === 'free'}
                                                    class="var-toggle"
                                                    class:greyed={v.status === 'free'}
                                                />
                                                <span class="var-label">{v.name || v.label}</span>
                                                <span class="var-value">{v.value.toFixed(4)}</span>
                                            </div>
                                        {/each}
                                    </div>
                                {/if}
                            </div>
                        {/if}
                    </div>
                {/if}
            {/each}
        </main>
    </div>
</div>

<style>
    .page {
        display: flex;
        flex-direction: column;
        height: 100vh;
        font-family: monospace;
        background: #FEFCF3;
        color: #333;
    }

    header {
        padding: 8px 16px;
        font-size: 14px;
        font-weight: bold;
        border-bottom: 1px solid #D5D0C4;
        background: #F5F0E4;
        letter-spacing: 0.05em;
    }

    .content {
        display: flex;
        flex: 1;
        overflow: hidden;
    }

    .editor-pane {
        width: 40%;
        min-width: 300px;
        border-right: 1px solid #D5D0C4;
        overflow: hidden;
    }

    main {
        flex: 1;
        overflow-y: auto;
        padding: 16px;
    }

    pre {
        margin: 0 0 12px 0;
        white-space: pre-wrap;
        word-wrap: break-word;
        font-family: monospace;
        font-size: 13px;
        line-height: 1.5;
    }

    pre.empty {
        color: #999;
    }

    .viewer-block {
        position: relative;
        width: 100%;
        height: 500px;
        margin: 12px 0;
        border: 1px solid #D5D0C4;
        border-radius: 2px;
    }

    .panel-backdrop {
        position: absolute;
        inset: 0;
        z-index: 9;
    }

    .info-panel {
        position: absolute;
        top: 12px;
        right: 12px;
        z-index: 10;
        background: #F5F0E4;
        border: 1px solid #D5D0C4;
        border-radius: 3px;
        padding: 10px 14px;
        font-family: monospace;
        font-size: 12px;
        color: #333;
        min-width: 180px;
        box-shadow: 0 2px 8px rgba(0,0,0,0.12);
    }

    .panel-header {
        display: flex;
        gap: 8px;
        align-items: baseline;
        margin-bottom: 8px;
        border-bottom: 1px solid #D5D0C4;
        padding-bottom: 6px;
    }

    .panel-type {
        font-weight: bold;
        font-size: 13px;
    }

    .panel-name {
        color: #888;
    }

    .panel-vars {
        display: flex;
        flex-direction: column;
        gap: 4px;
    }

    .panel-var-row {
        display: flex;
        align-items: center;
        gap: 8px;
    }

    .var-toggle {
        margin: 0;
        cursor: default;
    }

    .var-toggle.greyed {
        opacity: 0.35;
    }

    .var-label {
        flex: 1;
    }

    .var-value {
        color: #666;
        text-align: right;
    }
</style>
