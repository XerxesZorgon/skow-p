# SKOW [P]: a plywood scow cruiser, designed with an AI

Files for the Wild Peaches article "SKOW [P] - a plywood cruiser" by John Peach. The calculations, drawings, and text of the design were made with Anthropic's Claude.

**Design study only. Do not build from these files.** Nothing here has been checked by a naval architect, tested, or simulated. Many loads and material strengths are assumptions. SKOW [P] is a nickname for our own hull, inspired by the Skaw A. We have no connection with its builder.

## Try it

    cd reader
    julia righting_moment.jl

You should see 113.7 kNm at 45 degrees of heel and self-righting from up to 114.1 degrees. No packages are needed. Tested with Julia 1.13.6.

## What is here

| Folder | Content |
|---|---|
| `reader/` | The Julia program of the article and its table of hull slices |
| `hull/` | `scow_39ft_ply_v8.fef`, the hull for FREE!ship |
| `model/` | Five FreeCAD files: keels down, keels raised, and the mast in three positions |
| `plans/` | Plywood cutting plan and unrolled hull panels (DXF) |
| `docs/` | Design summary with sizes, loads, strength margins, and open questions |
| `code/` | The Python programs of each round, and what they printed |

The Python programs are the working files of the project. They build on each other, contain paths of the machine they ran on, and were not cleaned up. Later rounds correct earlier ones, so trust the highest number.

## License

MIT, see `LICENSE`. It covers the programs, the hull, the model, and the drawings. It gives no warranty, and it doesn't make the boat safe to build.
