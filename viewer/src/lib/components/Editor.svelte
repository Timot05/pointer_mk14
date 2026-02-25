<script lang="ts">
    import { onMount, onDestroy } from 'svelte';
    import { EditorView, keymap, lineNumbers, highlightActiveLine, highlightActiveLineGutter, Decoration, ViewPlugin, ViewUpdate } from '@codemirror/view';
    import { EditorState, StateEffect, StateField, RangeSetBuilder } from '@codemirror/state';
    import { defaultKeymap, history, historyKeymap, toggleComment, indentWithTab } from '@codemirror/commands';
    import { syntaxHighlighting, defaultHighlightStyle, bracketMatching, indentUnit } from '@codemirror/language';
    import { Prec } from '@codemirror/state';

    export let initialCode: string = '';
    export let onEval: (code: string) => void = () => {};
    export let highlightSpans: [number, number][] | null = null;

    export function setCode(code: string) {
        if (!view) return;
        view.dispatch({
            changes: { from: 0, to: view.state.doc.length, insert: code },
        });
        dirty = false;
    }

    export function getCode(): string {
        return view?.state.doc.toString() ?? '';
    }

    const setHighlight = StateEffect.define<{ from: number; to: number }[] | null>();

    const highlightField = StateField.define({
        create() {
            return Decoration.none;
        },
        update(decorations, tr) {
            for (const e of tr.effects) {
                if (e.is(setHighlight)) {
                    if (e.value && e.value.length > 0) {
                        const ranges = e.value
                            .map(({ from, to }) => Decoration.mark({ class: 'cm-highlight' }).range(from, to));
                        return Decoration.set(ranges, true);
                    }
                    return Decoration.none;
                }
            }
            return decorations;
        },
        provide: (f) => EditorView.decorations.from(f),
    });

    const commentMark = Decoration.mark({ class: 'cm-comment' });
    const stringMark = Decoration.mark({ class: 'cm-string' });

    function buildSyntaxDecorations(view: EditorView) {
        const builder = new RangeSetBuilder<Decoration>();
        const doc = view.state.doc;
        const text = doc.toString();
        let i = 0;
        while (i < text.length) {
            if (text[i] === '/' && text[i + 1] === '/') {
                const start = i;
                while (i < text.length && text[i] !== '\n') i++;
                builder.add(start, i, commentMark);
                continue;
            }
            if (text[i] === '"') {
                const start = i;
                i++;
                while (i < text.length && text[i] !== '"') {
                    if (text[i] === '\\') i++;
                    i++;
                }
                if (i < text.length) i++; // closing quote
                builder.add(start, i, stringMark);
                continue;
            }
            i++;
        }
        return builder.finish();
    }

    const commentHighlighter = ViewPlugin.fromClass(class {
        decorations;
        constructor(view: EditorView) { this.decorations = buildSyntaxDecorations(view); }
        update(update: ViewUpdate) {
            if (update.docChanged || update.viewportChanged)
                this.decorations = buildSyntaxDecorations(update.view);
        }
    }, { decorations: (v) => v.decorations });

    let container: HTMLDivElement;
    let view: EditorView;
    let dirty = false;

    const theme = EditorView.theme({
        '&': {
            height: '100%',
            fontSize: '13px',
            backgroundColor: 'var(--bg-page)',
            color: 'var(--text-primary)',
        },
        '.cm-content': {
            fontFamily: 'monospace',
            padding: '8px 0',
            caretColor: 'var(--text-primary)',
        },
        '.cm-gutters': {
            background: 'var(--bg-surface)',
            borderRight: '1px solid var(--border)',
            color: 'var(--text-faint)',
        },
        '.cm-activeLineGutter': {
            background: 'var(--bg-surface-active)',
        },
        '.cm-activeLine': {
            background: 'transparent',
        },
        '&.cm-focused .cm-cursor': {
            borderLeftColor: 'var(--text-primary)',
        },
        '&.cm-focused .cm-selectionBackground, .cm-selectionBackground': {
            background: 'var(--selection)',
        },
    });

    function runEval() {
        if (!view) return;
        dirty = false;
        onEval(view.state.doc.toString());
    }

    export function triggerEval() {
        runEval();
    }

    onMount(() => {
        const state = EditorState.create({
            doc: initialCode,
            extensions: [
                lineNumbers(),
                highlightActiveLine(),
                highlightActiveLineGutter(),
                history(),
                bracketMatching(),
                syntaxHighlighting(defaultHighlightStyle),
                EditorState.languageData.of(() => [{ commentTokens: { line: "//" } }]),
                indentUnit.of("    "),
                EditorState.tabSize.of(4),
                keymap.of([indentWithTab, ...defaultKeymap, ...historyKeymap]),
                Prec.high(keymap.of([
                    { key: "Mod-/", run: toggleComment },
                    { key: "Shift-Enter", run: () => { runEval(); return true; } },
                    { key: "Mod-s", run: () => { runEval(); return true; } },
                ])),
                highlightField,
                commentHighlighter,
                theme,
                EditorView.updateListener.of((update) => {
                    if (update.docChanged) {
                        dirty = true;
                    }
                }),
            ],
        });

        view = new EditorView({
            state,
            parent: container,
        });

        if (initialCode) {
            onEval(initialCode);
        }
    });

    $: if (view) {
        if (highlightSpans && highlightSpans.length > 0) {
            const docLen = view.state.doc.length;
            const ranges = highlightSpans.map(([from, to]) => ({
                from: Math.min(from, docLen),
                to: Math.min(to, docLen),
            }));
            view.dispatch({
                effects: setHighlight.of(ranges),
                selection: { anchor: ranges[0].from },
                scrollIntoView: true,
            });
        } else {
            view.dispatch({ effects: setHighlight.of(null) });
        }
    }

    onDestroy(() => {
        if (view) view.destroy();
    });
</script>

<div class="editor-wrap">
    {#if dirty}
        <div class="dirty-indicator" title="Unsaved changes — Shift+Enter or Cmd+S to run">●</div>
    {/if}
    <div class="editor-container" bind:this={container}></div>
</div>

<style>
    .editor-wrap {
        height: 100%;
        position: relative;
    }

    .dirty-indicator {
        position: absolute;
        top: 6px;
        right: 10px;
        z-index: 10;
        color: #c49b2a;
        font-size: 12px;
        pointer-events: none;
    }

    .editor-container {
        height: 100%;
        overflow: auto;
    }

    .editor-container :global(.cm-editor) {
        height: 100%;
    }

    .editor-container :global(.cm-highlight) {
        background: var(--highlight);
    }

    .editor-container :global(.cm-comment) {
        color: var(--text-faint);
    }

    .editor-container :global(.cm-string) {
        color: var(--string-color);
    }
</style>
