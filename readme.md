# pointer_mk14: a constraint solver as a language

An experiment in CAD constraint solving, from the Dekal project. You don't place parts and then constrain them. You write chains of transforms with unknowns in them, say which chains must end at the same place, and the solver finds the unknowns. It is good at mechanisms: linkages, pistons, pulleys.

```
let left  = tx ! origin      // a translation along x by an unknown
let right = tx 1.0 origin    // a translation of 1 along x
collapse left right          // the two must be the same pose: the unknown becomes 1
```

The language is small, functional and stack-based:

- `tx`, `ty`, `tz`, `rx`, `ry`, `rz` move and turn a pose.
- `!` is a free variable.
- `pop` takes the last result.
- `collapse` closes a loop.

See `piston.dek` and `examples.dek` for mechanisms. The help page in the viewer lists every function.

## Layout

- `src/`: the parser, evaluator, constraint graph and solver (Rust)
- `viewer/`: the browser editor and 3D view (Svelte), running the solver as WebAssembly
- `vendor/fidget`: [Fidget](https://github.com/mkeeter/fidget), for meshing shapes

## Running it

```bash
git submodule update --init
cd viewer
npm install
npm run build:wasm    # needs wasm-pack
npm run dev
```

`cargo run --release` starts the server on port 2014. Build the viewer into `static/` first so the server has a page to serve. The `Dockerfile` does both.

## Status

This is a research prototype that is no longer developed. Later work moved on to implicit modelling ([pointer_mk18](https://github.com/Timot05/pointer_mk18)) and then to [MUTHUR-CAD](https://github.com/Timot05/MUTHUR-CAD).
