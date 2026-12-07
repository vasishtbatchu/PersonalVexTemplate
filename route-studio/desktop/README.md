# Route Studio desktop app (Electron)

`main.js` serves the bundled page from 127.0.0.1:47610 and opens it in a window, so it runs offline.
To rebuild: put the page in `app/` (index.html with local `lib/` script paths, app.js, the model
`.json`/`.b64.txt` files, occt-import-js.wasm, and lib/ with three.js r147, its OrbitControls/STLLoader/
GLTFLoader, meshopt_decoder.js and occt-import-js.js), then:

    npm install --save-dev electron@33.2.1 electron-builder@25.1.8
    npx electron-builder --win      # dist/4610J-Route-Studio-Windows.zip
    npx electron-builder --mac      # dist/4610J-Route-Studio-Mac-arm64.zip and -x64.zip (unsigned)
