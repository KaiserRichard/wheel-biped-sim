# WBR CAD model (MuJoCo)

![WBR CAD model in MuJoCo](wbr_cad_hero.png)

The wheel-biped's own SOLIDWORKS design, exported as 11 body-frame STL meshes (metres) and assembled in MuJoCo: floating base, four motor hinges, four knee hinges, two wheel hinges and two closed five-bar legs (equality `connect` at the axles).

| File | Contents |
| --- | --- |
| `wbr_full.xml` | CAD masses from the SOLIDWORKS mass-property export: 3.724 kg |
| `wbr_full_team_mass.xml` | Same mechanism plus one assumed 1.469 kg chassis lump (electronics, battery): 5.193 kg |
| `meshes/*.stl` | Chassis, four upper and four lower links, two wheels |

```bash
python -m mujoco.viewer --mjcf models/wbr_cad/wbr_full.xml
```

Simulation and visualization only. The assumed lump is an estimate, not a measured mass. Design by the repository author, released under this repository's MIT licence.
