/**
 * Force class-based dark mode so the UI stays dark regardless of OS setting.
 */
module.exports = {
  darkMode: 'class',
  content: [
    './index.html',
    './src/**/*.{svelte,ts,js,tsx,jsx}',
  ],
};


