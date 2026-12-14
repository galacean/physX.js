# physX.js

physX (aka PhysX_4.1.1.27006925) compiled by Emscripten SDK.

## Requirement

1. *nix System
2. Cmake
3. [emsdk](https://emscripten.org) **(pass test on version 5.0.1)**

## Usage

Following the instruction to [install emsdk](https://emscripten.org/docs/getting_started/downloads.html) (the default
location is in $HOME)

The repo provides simple shell script to compile the wasm and glue Javascript files:

```shell
# Build release (standard + SIMD), outputs to wasm_build/
./build.sh

# Build release + debug (with PVD support)
BUILD_DEBUG=1 ./build.sh
```

Build outputs:
- `physx.release.{js,mjs,wasm}` — standard release build
- `physx.release.simd.{js,mjs,wasm}` — SIMD-optimized release build
- `physx.debug.{js,mjs,wasm}` — debug build with PVD support (requires `BUILD_DEBUG=1`)
- `physx.debug.simd.{js,mjs,wasm}` — SIMD debug build (requires `BUILD_DEBUG=1`)

For each variant, the classic `.js` loader and the `.mjs` default factory use the same `.wasm` file.

## Runtime contract

This build targets the Galacean PhysX backend. It replaces the previous Embind object API.
Deploy the loader, its matching WASM file and the Engine adapter together. Older CDN releases use a different API.
Each factory invocation creates an independent module. Only one live runtime may own a module at a time.

```js
import createPhysX from "./wasm_build/physx.release.mjs";

const px = await createPhysX();
if (px._pxInitV1() !== 0x50580001) throw new Error("PhysX initialization failed");
try {
  const scene = px._pxSceneCreate();
  if (!scene) throw new Error("PhysX scene creation failed");
  try {
    px._pxSceneStep(scene, 1 / 60);
  } finally {
    px._pxSceneDestroy(scene);
  }
} finally {
  px._pxDestroy();
}
```

Handles belong to the module that created them. Release controllers, joints, actors, shapes, meshes and materials
before destroying their scene or runtime. A zero result from a nullable factory indicates failure.
A scene owns its event buffers, query buffers, pose table and controller manager.

Consume small vector and pose results immediately. The next call to the same getter overwrites its storage.
Read the current HEAP view after each native call that may grow memory. The cast hit buffer contains eight
Float64 values per hit in the order shape ID, distance, position XYZ, normal XYZ.

## Development

The C exports in `physx/source/physxwebbindings/src/PxWebBindings.cpp` are the source of truth.
`generate-api.py` uses the emsdk Clang AST to generate type-only declarations. Bump the initialization
symbol and result for incompatible changes to signatures, enums or memory layouts.
Run `./build.sh` and copy the six release assets to the Engine package's `libs/` directory.
Copy `wasm_build/PhysXApi.ts` to `packages/physics-physx/src/` and run the Engine formatter there.
The version check protects the Engine-to-module contract. Keep classic and ESM glue paired with their own build.

## Debugging with PVD

Use a debug factory from a `BUILD_DEBUG=1` build. Pass an optional `pvdTransport` object to the factory.
Its synchronous methods are `connect(): boolean`, `disconnect(): void`, `isConnected(): boolean` and
`write(bytes: Uint8Array): boolean`. Each write receives an independent copy that may be queued.
Connect a binary WebSocket to a TCP relay for the PhysX Visual Debugger before initializing the module.
The host owns socket setup, buffering and shutdown. Release builds omit this transport.

## Acknowledgement

This repo based on the work being done over at [prestomation/PhysX](https://github.com/prestomation/PhysX) to create
emscripten bindings for [NVIDIAGameWorks/PhysX](https://github.com/NVIDIAGameWorks/PhysX).

