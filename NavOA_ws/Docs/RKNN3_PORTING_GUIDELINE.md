# RKNN3 (RK3572) Porting & Build-Layout Guideline

This guide is for the NavOA RKNN backend work (rknpu2 on RK3588 → rknpu3 on
RK3572). It describes the layout and conventions to keep so the workspace stays
**portable, self-contained, and reviewable**. Follow it for any future RKNN /
third-party / build-related change.

---

## 1. Two things that must never be mixed up

Every RKNN build depends on two very different layers:

| Layer | What it is | Where it lives | Portable? |
|---|---|---|---|
| **User-space runtime** | `librknn3_api.so` (dlopen shim) + `librknn3_api_native.so` (+ `_rkcp.so`) | Vendored in `tools/thirdparty/rknn3/`; also installed in `/usr/lib` | ✅ Yes |
| **NPU kernel driver** | `/dev/rknpu3` device node | Built into the board's BSP/kernel | ❌ No — never put it in the repo |

Rule of thumb: **the repo carries everything above the kernel driver; the
kernel driver belongs to the board.** Do not try to vendor or copy
`/dev/rknpu3`, kernel modules, or DTB entries into the workspace.

---

## 2. Canonical directory arrangement

```
NavOA_ws/
├── src/
│   └── NavOA_ros/                       # the ROS package
│       ├── CMakeLists.txt               # RKNN_BACKEND switch + vendored paths
│       ├── src/
│       │   └── dune/
│       │       ├── dune_model.hpp       # shared interface (both backends)
│       │       ├── dune_model.cpp       # rknpu2 (RKNN2 API) backend
│       │       └── dune_model_rknn3.cpp # rknpu3 (RKNN3 API) backend
│       └── example/gazebo_limo/
│           └── pretrain_limo/           # models + weights live IN the tree
│               ├── model_5000_quant.rknn                # rknpu2 model
│               └── model_5000_obs_point_net_rk3572_v104_fp16.rknn
│                   └── ..._fp16.weight                  # rknpu3 model + weight
└── tools/
    └── thirdparty/                      # ALL vendored third-party, nothing external
        ├── osqp/                        # headers + libosqpstatic.a
        ├── rknn3/                       # rknn3_api.h + librknn3_api*.so (SDK v1.0.4)
        ├── rknn/                        # rknn_api.h (rknpu2 header only)
        └── dep_overlay/                 # prebuilt cartographer_ros_msgs (portable config)
```

Invariants:

- **Backend selection is a single CMake variable** (`RKNN_BACKEND`), never an
  `#ifdef` sprinkled through code, and never two divergent copies of the same file.
- **One interface, two implementations.** `dune_model.hpp` is byte-identical for
  both backends; `dune_model.cpp` and `dune_model_rknn3.cpp` implement it.
- **Models and weights are committed in the tree**, not referenced from another
  workspace or an artifacts folder.

---

## 3. Third-party vendoring rules

1. Anything the build needs that is **not** a ROS/apt system package goes under
   `tools/thirdparty/<name>/`. Never reference an external workspace's
   `third_party/` folder, and never a `/home/...` or `/userdata/...` path.
2. Keep the SDK's own layout when it has one (`rknn3/include/`, `rknn3/Linux/aarch64/`).
3. A prebuilt ROS message package (e.g. `cartographer_ros_msgs`) goes under
   `tools/thirdparty/dep_overlay/` as a small install prefix
   (`include/`, `share/<pkg>/cmake/`, `package.xml`). Its `*Config.cmake` **must
   resolve its include dir relatively** (see below), never with a baked absolute path.
4. Check the architecture of any vendored `.a`/`.so` before committing
   (`file libosqpstatic.a`, or `readelf -h` on a `.o` inside it). A stray x86_64
   library is a silent linker failure on the ARM target.

### Portable dep_overlay config

The generated catkin config normally hardcodes the build machine's paths. When
you vendor it, make the include dir **relative** so it resolves from the config's
own location:

```cmake
# BAD  (breaks the moment the workspace is copied anywhere else)
set(_include_dirs "/userdata/someone/ws/tools/thirdparty/dep_overlay/include")

# GOOD (resolves to <prefix>/include, wherever the tree lives)
set(_include_dirs "include")
```

The catkin template already contains the relative fallback
(`get_filename_component(include "${cartographer_ros_msgs_DIR}/../../../include" ...)`),
so `"include"` is all you need.

---

## 4. CMake conventions

Use the pattern below for every backend or third-party path. Key points:

- `RKNN_BACKEND` is a **cache** variable with a constrained set of values.
- Every third-party path is a `CACHE PATH`/`FILEPATH` whose **default** points at
  `tools/thirdparty` **relative to the package source dir**, so it can still be
  overridden on the command line without editing the file.
- Existence checks give a clear `FATAL_ERROR` instead of an opaque compile error.

```cmake
set(NAV_THIRDPARTY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/thirdparty")
set(NAV_OSQP_INCLUDE "${NAV_THIRDPARTY_ROOT}/osqp/include/osqp" CACHE PATH "osqp.h dir")
set(NAV_OSQP_STATIC "${NAV_THIRDPARTY_ROOT}/osqp/lib/libosqpstatic.a" CACHE FILEPATH "libosqpstatic.a")

set(RKNN_BACKEND "rknpu3" CACHE STRING "rknpu2 (RK3588) or rknpu3 (RK3572)")
set_property(CACHE RKNN_BACKEND PROPERTY STRINGS rknpu2 rknpu3)
if(RKNN_BACKEND STREQUAL "rknpu3")
  set(NAV_DUNE_SOURCE src/dune/dune_model_rknn3.cpp)
  set(NAV_RKNN_INCLUDE "${NAV_THIRDPARTY_ROOT}/rknn3/include" CACHE PATH "rknn3_api.h")
  set(NAV_RKNN_LIBRARY "${NAV_THIRDPARTY_ROOT}/rknn3/Linux/aarch64/librknn3_api.so" CACHE FILEPATH "librknn3_api.so")
  set(NAV_RKNN_HEADER "rknn3_api.h")
elseif(RKNN_BACKEND STREQUAL "rknpu2")
  set(NAV_DUNE_SOURCE src/dune/dune_model.cpp)
  set(NAV_RKNN_INCLUDE "${NAV_THIRDPARTY_ROOT}/rknn" CACHE PATH "rknn_api.h")
  set(NAV_RKNN_LIBRARY "/usr/lib/librknnrt.so" CACHE FILEPATH "librknnrt.so")
  set(NAV_RKNN_HEADER "rknn_api.h")
else()
  message(FATAL_ERROR "RKNN_BACKEND must be rknpu2 or rknpu3, got '${RKNN_BACKEND}'")
endif()

if(NOT EXISTS "${NAV_RKNN_INCLUDE}/${NAV_RKNN_HEADER}")
  message(FATAL_ERROR "NavOA_ros: ${NAV_RKNN_HEADER} not found under '${NAV_RKNN_INCLUDE}'")
endif()

add_library(dune_model STATIC ${NAV_DUNE_SOURCE})
```

If the package also ships a standalone `CMakeLists.txt` (e.g. `src/dune/` for the
`dune_baseline` test), **keep the same `RKNN_BACKEND` switch in both places** so
they can't drift out of sync.

---

## 5. Model & weight handling

- Commit the `.rknn` **and** the sibling `.weight` in the tree
  (`example/gazebo_limo/pretrain_limo/`). The RKNN3 loader derives the weight
  path by swapping `.rknn` → `.weight`, so they must always sit next to each other.
- Install them with `install(FILES ...)` — do not `install()` from an external
  absolute artifacts path.
- The launch file defaults to the model, but allows an environment override:

```xml
<arg name="dune_rknn" default='$(optenv NAV_RKNN_MODEL $(find NavOA_ros)/example/gazebo_limo/pretrain_limo/model_5000_obs_point_net_rk3572_v104_fp16.rknn)'/>
<arg name="rknn_target" default="rk3572"/>
```

---

## 6. Definition of done (self-check before you hand over)

- [ ] `grep -rn "/userdata/\|/home/"` over CMakeLists/launch/param/config returns **nothing**.
- [ ] Building with only `catkin_make -DRKNN_BACKEND=rknpu3 -DCMAKE_BUILD_TYPE=Release` works after a clean clone to a **different** directory.
- [ ] `RKNN_BACKEND=rknpu2` still configures (even if the runtime isn't on the dev box).
- [ ] All vendored libs pass `file <lib>` as `ARM aarch64`.
- [ ] `tools/thirdparty/` contains every non-system dependency the build touches.
- [ ] Model + weight are committed and installed from the tree.

---

## 7. Anti-patterns that made the old workspace messy

Avoid these (each one is something to not repeat):

1. **Hardcoded absolute paths** in `CMakeLists.txt`
   (e.g. `set(NAV_OSQP_INCLUDE "/userdata/Robit_SlamNav/backup_.../osqp-install/include/osqp")`).
   → Use `CACHE` vars with relative defaults.
2. **Vendored config with baked machine paths**
   (e.g. `dep_overlay/.../cartographer_ros_msgsConfig.cmake` containing `/home/ubuntu/...`).
   → Make include dirs relative.
3. **Referencing another workspace's `third_party/`** instead of vendoring into `tools/thirdparty/`.
4. **Installing the model from an external absolute artifacts path** instead of the in-tree copy.
5. **Two divergent copies of backend code** instead of one shared header + one `.cpp` per backend selected by CMake.
6. **No existence checks / no overridable cache vars**, so a wrong path surfaces as a
   confusing compiler error deep in the build.
7. **Drifting `CMakeLists.txt` files** (package vs standalone) with different backend logic.

---

## 8. Build & verify (reference)

```bash
cd <workspace>
source /opt/ros/noetic/setup.bash
export CMAKE_PREFIX_PATH="<workspace>/tools/thirdparty/dep_overlay:${CMAKE_PREFIX_PATH:-/opt/ros/noetic}"

catkin_make -DCATKIN_WHITELIST_PACKAGES="NavOA_ros" \
            -DRKNN_BACKEND=rknpu3 \
            -DCMAKE_BUILD_TYPE=Release
```

Runtime sanity: launching should log
`NavOA rknn3 init ok core_mask=0x1 model=...rk3572_v104_fp16.rknn`, and the
user-space runtime (`librknn3_api*.so`) must be in `/usr/lib` (or `LD_LIBRARY_PATH`),
with `/dev/rknpu3` present and the run user in the `rknpu` group.
