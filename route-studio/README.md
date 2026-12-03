# 4610J Route Studio (source)

Published at https://claude.ai/artifact/M1t9Lio4czKuw54yXSX17Q

- `index.html` is the page, `app.js` holds everything else.
- The STEP converter's `occt-import-js.wasm` (7.7 MB) is published beside them but not kept here:
  it is `dist/occt-import-js.wasm` from the npm package `occt-import-js@0.0.22`.
- Generated code calls `field::` functions from `4610J_RW/custom/include/field.h`,
  including `field::angleTo()` for swing-to-point.
