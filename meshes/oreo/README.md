# Oreo housing

Coconut's body is the housing of **Oreo**, an open-source four-legged desk robot by Sunil J and the Oreo contributors, remixed from the Sesame robot. Coconut uses these four printed parts of it; its legs are Sesame's (see [../README.md](../README.md)).

| File | Part |
| :--- | :--- |
| `middle_block.stl` | The middle block: holds the 4 hip servos |
| `bottom_cover.stl` | The bottom cover |
| `top_shell.stl` | The top shell |
| `neck_base.stl` | The neck base, on top |

- **Source Location:** [github.com/grim0000/oreo](https://github.com/grim0000/oreo), commit `44f46e98e2be`, `hardware/assembly_parts/`.
- **Not modified:** byte-identical to the files there (same git blob hashes). They are in **metres** and already placed as the assembled robot (feet on the ground at z = 0), so the URDF uses scale 1 and only lifts them to `base_link`.
- **License:** CERN Open Hardware Licence v2, Strongly Reciprocal (**CERN-OHL-S-2.0**), *not* the Apache-2.0 of the rest of this repo. See [LICENSE](LICENSE) and Oreo's [NOTICE](NOTICE), copied here unchanged as the licence asks (section 3.1). If you change these files, your changed files must stay under CERN-OHL-S-2.0.
