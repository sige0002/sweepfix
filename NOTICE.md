# Assets and dependencies

The SweepFix code is distributed under the [MIT license](LICENSE).

## OpenArm example

[Enactic OpenArm description](https://github.com/enactic/openarm_description/tree/1717c4fa8948cb8156fb1eea48307f5634a269e2), revision `1717c4fa8948cb8156fb1eea48307f5634a269e2`, supplies the OpenArm v2.0 example under [Apache 2.0](examples/openarm/LICENSE.txt). The example data in `model.json` and `visuals.json`, and depictions derived from them, use this source. This is an independent project.

SweepFix converted the URDF to a 14-joint model with fixed fingers and omitted camera and sensor attachments. The collision shapes are capsule enclosures of the collision STL files. The colored, simplified DAE visuals are for display only. The example uses its own set of excluded link pairs, including nearby links in each chain. Review [the exact data](examples/openarm/model.json) and [the mesh checks](docs/mesh.md) before adapting it.

To regenerate the geometry, run `python tools/openarm.py /path/to/openarm_description` using a checkout at the revision above. This writes the two model files and a license copy. The asset conversion used Python 3.12 with trimesh, NumPy, SciPy, pycollada and fast-simplification. The generated challenge coordinates are supplied separately.

## Browser app

The HTML includes notices for Three.js, fast-xml-parser and their bundled dependencies under **Bundled source licenses**. [MediaPipe Tasks Vision](https://github.com/google-ai-edge/mediapipe) supplies the optional pose detector runtime. The app build copies its license and notice into `vision/LICENSE.txt` and `vision/NOTICE.txt`. No model weights or human footage are checked into this repository. See [the model source and local setup](docs/video.md#local-model) for the optional model download.
