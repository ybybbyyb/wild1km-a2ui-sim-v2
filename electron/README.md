# Local macOS preview

Build the existing frontend with npm run build. On a Mac with a trusted unpacked Electron runtime, run the following from the repository root.

```bash
bash electron/pack-macos.sh /absolute/path/Electron.app /absolute/output/Kosmo.app
```

The shell uses the existing 1124 page, an application-only protocol, isolated sandboxed renderers and no web server. It copies the 1124 scene, the Go2 model and supporting local files. Other scenes and online tabs in a general-purpose build are outside the offline subset. Nothing in the launcher starts a bridge, model server or robot. The script ad-hoc signs its output for local testing. It does not notarize or distribute a binary.

An optional third argument pins the SHA-256 of a separately supplied local manifest for compatible renderers. The stock scene can run without that pack. The import menu accepts a matching directory for this session only. No renderer receives a filesystem path. Do not commit local app bundles or scene packages.

Run the standalone charging state simulation checks with `node charge-test.mjs` in a development installation with esbuild. These checks use synthetic signals only. They have no hardware transport.

## Desktop debugging

Use the bundled Agent v1 interface by default. See [the command guide](AGENT.md) and run `KOSMO_APP=/absolute/output/Kosmo.app node electron/check-kosmo.cjs` after packaging.
