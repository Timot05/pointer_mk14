import { writable } from 'svelte/store';

export interface ChangeMode {
    type: string;
}

export const changeMode = writable<ChangeMode | null>(null);

export function selectElement(element: SelectedElement | null) {
    selectedElement.set(element);
}

export function clearSelection() {
    selectedElement.set(null);
} 