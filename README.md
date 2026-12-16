# Robotic Manipulator Kinematics and Trajectory Generation
A practical robotics project focused on modeling, trajectory planning, and numerical simulation for a 6-DOF **Stäubli TX-60l** industrial robotic arm using Python and PyBullet.
---
### Project Overview
The objective of this lab is to control the end-effector (tool) of a 6-axis manipulator robot so that it moves smoothly along a predefined Cartesian trajectory between two points ($A$ and $B$) under precise kinematic constraints.
The project translates task-space instructions (positions, velocities, accelerations) into joint-space commands executed at a fixed sample period ($T_e \in [1, 10]\text{ ms}$).

## Authors

- [Corbieres Aurore](https://www.github.com/BobbyTheII)
- [Ghouilem Abdelahfidh](https://github.com/hafidhghm24)
- [Raharitsifa Ny Aina](https://github.com/Ny-Aina-RAHARITSIFA)
- [Lamau Maya](https://github.com/Maya-Lamau)

## Documentation

Files content :
- `src/ConfigConvert.py` : fonctions pour passer du q model au q robot et inversement.

- `src/MDD.ipynb` : fonctions de calcul pour le MDD - MDI 

- `src/MGD.ipynb` : fonction de calcul pour le MGD

- `src/MGI.py` : fonctions de verification et calcul du MGI

- `src/Traj.ipynb` : fonctions de calcul de trajectoires

- `src/main.py` : programme pincipal

- `tools/*` : fichiers donnés par le prof

- `docs/*` : documents de spécifications du projet

#TODO
- mettre les auteurs ds les fichiers
- expliquer le contenu des fichiers 
- ORGANISER LES FICHIERS 
## Deployment

To deploy this project run

```bash
    source /opt/venv/bin/activate
    cd src ; python main.py
```

