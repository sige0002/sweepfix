# Load your own joint path

Choose **Load path** and select one CSV together with a URDF and its collision STL files. You can use a SweepFix model JSON in place of the URDF. A CSV alone uses the currently displayed model. Click **Scan path**, then review **Model, excluded pairs and limitations** before interpreting the result.

## Try a known crossing

Save these two files as `demo.csv` and `demo.urdf`. The spheres on `tip` and `target` are separated at both input times. At **2 seconds** their centers coincide, giving a **−50 mm surface gap**. With a 5 mm margin, maximum change 0.5, speed caps enabled and **Keep all knots**, the example adds one intermediate row.

```csv
t,slide,turn
0,0,0
4,0,3.141592653589793
```

```xml
<robot name="Two links">
  <link name="base"><collision><geometry><sphere radius="0.05"/></geometry></collision></link>
  <link name="tip"><collision><origin xyz="1 0 0"/><geometry><sphere radius="0.025"/></geometry></collision></link>
  <link name="target"><collision><origin xyz="0 1 0"/><geometry><sphere radius="0.025"/></geometry></collision></link>
  <joint name="turn" type="continuous">
    <parent link="base"/><child link="tip"/><axis xyz="0 0 1"/>
    <limit velocity="2" effort="1"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="base"/><child link="target"/><axis xyz="1 0 0"/>
    <limit lower="-0.5" upper="0.5" velocity="1" effort="1"/>
  </joint>
</robot>
```

## Input rules

- **CSV.** Start with `t` or `time` in seconds. Supply at least two rows with strictly increasing times and one column per moving joint in any order. Use unquoted fields and finite decimal numbers. Use radians for rotary joints and metres for prismatic joints. SweepFix interpolates the supplied values directly, including continuous joints. Unwrap angles first if the path crosses ±π.
- **Names.** Link and joint names use ASCII letters, digits or `_ / . : -`. Names must match exactly. Keep either `t` or `time` available for timestamps.
- **URDF.** Use one connected, expanded tree. Fixed, continuous, revolute and prismatic joints are supported. Provide lower and upper limits on revolute and prismatic joints only. An omitted axis defaults to +X. An explicit axis needs `xyz`. Origins take `xyz` and `rpy`. Mimic joints and unresolved macros are unsupported. Speed checks apply only to declared positive velocity limits.
- **Geometry.** Only `collision` elements contribute. Spheres, boxes, cylinders, capsules and STL meshes become capsule enclosures. Visual meshes have no effect. Each referenced STL must have a unique filename across distinct paths. Repeated use of the same path is fine. Paths are matched to local files by filename, with case preserved. Set `scale="0.001 0.001 0.001"` on the mesh for vertices in millimetres.
- **STL.** Use binary STL with the exact declared triangle count, or ASCII STL with one record per line, complete facet normals, three vertices per loop and matching solid labels when supplied. Check the file and its scale even after parsing succeeds.

Rigid groups and immediate neighbors are excluded during URDF import. Links without collision geometry cannot contribute contacts. Review the exported model JSON for the exact capsules and excluded pairs. A clear result covers only the tested joint interpolation and enabled capsule pairs. It does not assess obstacles, dynamics or controller behavior. Use the CSV for offline review.
