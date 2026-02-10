import { writable } from 'svelte/store';

interface Transform {
    pos: [number, number, number];
    quat: [number, number, number, number];
}

interface TransformData {
    setting: string;
    transform: Transform;
}

// Create a store with initial values
export const transformData = writable<TransformData>({
    setting: '',
    transform: {
        pos: [0, 0, 0],
        quat: [0, 0, 0, 1]
    }
}); 