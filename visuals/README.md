# visuals/

| folder | content | how it is made |
|---|---|---|
| `schematics/` | skeleton (3-D), CoM shift of movements, LIPM push response, J_max vs CoM height, control architecture, gait timelines, leg singularity | `python robot_spec.py`, `python lipm_theory.py`, `python make_visuals.py --schematics` (no MuJoCo needed) |
| `gifs/` | `stand.gif`, `walk.gif`, `run.gif`, `show.gif`, `hero.gif` (2×2) | `python run_all.py --videos` then `python make_visuals.py` |
| `montages/` | six-frame strips of every behaviour | same |
| `videos/` | mp4 copies (large: keep them out of git, attach them to a GitHub Release) | same |

The GIFs animate inside the PowerPoint (`SH22_presentation.pptx`) in *Slide Show* mode.
