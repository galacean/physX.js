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

After loading a module, call `createPhysicsRuntime()` to initialize physics, cooking and extensions with the Galacean
defaults. Each module supports one live Foundation. The factory returns `null` if initialization fails.
The runtime owns the objects returned by `getPhysics()` and `getCooking()`. Release your scenes, actors and other
resources first, then call `runtime.delete()` to release the runtime and its dependencies.

Use the Release loaders and WASM paired with the Engine package version. The native cast buffer stores eight Float64
values per hit in order: collider ID, distance, hit position XYZ and hit normal XYZ. The native scene builder takes
`getDefaultSceneDesc(scale, events)` and uses a zero-worker dispatcher per scene.

## Development

PhysX source and its build system live under `physx/`, with shared foundation code under `pxshared/`. The Embind entry
point is `physx/source/physxwebbindings/src/PxWebBindings.cpp`, and individual API bindings live under
`physx/source/physxwebbindings/src/binding/`. After changing a binding, run `./build.sh` and verify the paired JS/WASM
outputs in `wasm_build/`.

## CDN

| Variant | JS | WASM |
|---------|-----|------|
| Standard | [physx.release.js](https://mdn.alipayobjects.com/rms/afts/file/A*80s2Ro7Jg2oAAAAAQ4AAAAgAehQnAQ/physx.release.js) | [physx.release.wasm](https://mdn.alipayobjects.com/rms/afts/file/A*ebCUTqDs0SAAAAAAgCAAAAgAehQnAQ/physx.release.wasm) |
| SIMD | [physx.release.simd.js](https://mdn.alipayobjects.com/rms/afts/file/A*jfJjQasaRPEAAAAAQ4AAAAgAehQnAQ/physx.release.simd.js) | [physx.release.simd.wasm](https://mdn.alipayobjects.com/rms/afts/file/A*qHrFS5xJ8-cAAAAAgDAAAAgAehQnAQ/physx.release.simd.wasm) |

## TypeScript Bindings

Galacean uses these bindings in [@galacean/engine-physics-physx](https://github.com/galacean/engine/tree/dev/2.0/packages/physics-physx).
The [physics interfaces](https://github.com/galacean/engine/tree/dev/2.0/packages/design/src/physics) describe the backend contract.

## Detailed explanation

You can ignore this part when you first use this repo and look at it when you need to modify the building system for
your own needs. And you can also use this information to build other C++ projects like bullet and box2d.

Emscripten SDK provide a lot of tools to compile C++ code into wasm. In this repo, we will mainly use Embind, emcmake
and emmake. The compiling process is separated into several steps:

1. Based on the Linux cmake, use  'emcmake cmake' to replace 'cmake' and generated Makefile, which you can find in
   physx/buildtools/cmake_generate_projects.py. If the location of emsdk is not in $HOME, you have to modify '
   -DCMAKE_TOOLCHAIN_FILE' to the Emscripten.cmake in you computer.
2. After generated the Makefile by using cmake, you can call 'emmake make' to compile the Physx source code into static
   libraries.
3. The most important steps is to write PxWebBindings.cpp, which will be compiled by using em++ and linked the static
   libraries. After that the wasm and JavaScript glue code will be generated according to the compile flag.(-O3 will
   compress the wasm binary and delete the blank in the glue files.)

### PxWebBindings

Writing PxWebBindings needs to comply with the requirements
of [Embind](https://emscripten.org/docs/porting/connecting_cpp_and_javascript/embind.html) . Here are a few more typical
usages：

```c++
constant("PX_PHYSICS_VERSION", PX_PHYSICS_VERSION);

function("PxCreateFoundation", &PxCreateFoundation, allow_raw_pointers());

class_<PxScene>("PxScene")
.function("setGravity", &PxScene::setGravity)
.function("getGravity", &PxScene::getGravity);

value_object<PxVec3>("PxVec3")
.field("x", &PxVec3::x)
.field("y", &PxVec3::y)
.field("z", &PxVec3::z);

enum_<PxQueryHitType::Enum>("PxQueryHitType")
.value("eNONE", PxQueryHitType::Enum::eNONE)
.value("eBLOCK", PxQueryHitType::Enum::eBLOCK)
.value("eTOUCH", PxQueryHitType::Enum::eTOUCH);
```

Special note:

1. When the function has raw pointer, it should be marked by allow_raw_pointers().
2. In some class, the member function will have const and non-const version, the single & notation can't decide which
   version is choose. you must use the static_cast<Return(Class::*)(Parameter...)>(&Class::Function) to determine the
   function signature.

The size of wasm files is depended on the binding APIs, you can only bind the API you need to reduce its size. And the
size of glue file will not change dramatically when you add more binding APIs.

### Equivalent JavaScript Target

Starting from version 1.38, the default compile target of Emscripten is WebAssembly. You can add ```-s SINGLE_FILE=1 -s WASM=0``` in
PhysXWebBindings.cmake to generate the equivalent single JS instead. As mentioned in
[the official documentation](https://emscripten.org/docs/getting_started/FAQ.html):
> output should run exactly the same as a WebAssembly build,
> but may be larger, start up slower, and run slower,
> so it’s better to ship WebAssembly whenever you can.

## Debug

[NVIDIA PhysX Visual Debugger(PVD)](https://gameworksdocs.nvidia.com/PhysX/4.1/documentation/physxguide/Manual/VisualDebugger.html)
can be used to debug the physical scene. For minimizing the size of WASM binary, release target don't provide pvd
related APIs. The manual initialization and split simulation bindings in the examples below are also reserved for
PVD-enabled builds. To connect to PVD, **use Debug, Profile or Checked**. The last but not least,
PVD can only be installed on Windows.

There are three steps to use PVD:

1. [Downloads](https://developer.nvidia.com/physx-visual-debugger) and install PVD. You can compile PhysX on Windows and
   run Snippets to test whether it works well.
2. Install Node on Windows(not in Windows Subsystem Linux) and
   clone [websockify-js](https://github.com/novnc/websockify-js/tree/8c0d3e990ca794d078d08d9db29043f56560a18b). Run
   websockify-js by using

```shell
npm install
node .\websockify.js SOURCE_ADDR:PORT 127.0.0.1:5425
```

SOURCE_ADDR:PORT will be used in your WebSocket program. On the other side, 127.0.0.1:5425 is the default TARGET_ADDR:
PORT for PVD.

3. Create WebSocket in your code and use it to create the instance of PxPVDTransport.

```JavaScript
const pvdTransport = PhysX.PxPvdTransport.implement({
    connect: function () {
        socket = new WebSocket('ws://SOURCE_ADDR:PORT', ['binary'])
        socket.onopen = () => {
            console.log('Connected to PhysX Debugger');
            queue.forEach(data => socket.send(data));
            queue = []
        }
        socket.onclose = () => {
        }
        return true
    },
    disconnect: function () {
        console.log("Socket disconnect")
    },
    isConnected: function () {
    },
    write: function (inBytes, inLength) {
        const data = PhysX.HEAPU8.slice(inBytes, inBytes + inLength)
        if (socket.readyState === WebSocket.OPEN) {
            if (queue.length) {
                queue.forEach(data => socket.send(data));
                queue.length = 0;
            }
            socket.send(data);
        } else {
            queue.push(data);
        }
        return true;
    }
})

const gPvd = PhysX.PxCreatePvd(foundation);
gPvd.connect(pvdTransport, new PhysX.PxPvdInstrumentationFlags(PhysX.PxPvdInstrumentationFlag.eALL.value));

physics = PhysX.PxCreatePhysics(
    version,
    foundation,
    new PhysX.PxTolerancesScale(),
    true,
    gPvd
)
```

## Acknowledgement

This repo based on the work being done over at [prestomation/PhysX](https://github.com/prestomation/PhysX) to create
emscripten bindings for [NVIDIAGameWorks/PhysX](https://github.com/NVIDIAGameWorks/PhysX).

