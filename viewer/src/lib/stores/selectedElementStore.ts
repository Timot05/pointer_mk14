import { writable } from 'svelte/store';

export interface SelectedElement {
    type: string;
    data: any;
}

export const selectedElement = writable<SelectedElement | null>(null);

export function selectElement(element: SelectedElement | null) {
    selectedElement.set(element);
}

export function clearSelection() {
    selectedElement.set(null);
} 