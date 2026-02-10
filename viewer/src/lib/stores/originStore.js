import { writable } from 'svelte/store';

export const isSettingOrigin = writable(false);
export const projectToSetOrigin = writable(null); 