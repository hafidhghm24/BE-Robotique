# 🎮 Mémo Simulation PyBullet (`thread_simulation.py`)

> 🎯 **En bref :** PyBullet calcule la physique (gravité, moteurs, collisions) en continu dans un **thread en arrière-plan**, pendant que ton programme principal lui envoie les ordres via une variable partagée **`current_var`** et lit le résultat.

---

## ⚡ 1. Démarrer en 30 secondes

- **🏫 En salle de TP (VMware) :** active l'environnement avec `source /opt/venv/bin/activate`
- **💻 Sur PC perso (Conda) :** sélectionne l'interpréteur `base` dans VS Code (`Ctrl+Shift+P` $\to$ `Python: Select Interpreter`)
- **▶️ Lancer la simulation** *(toujours depuis le dossier `tools/` avec le dossier `staubli/` à l'intérieur)* :
  ```bash
  cd tools
  python thread_simulation.py
  ```

---

## 🗺️ 2. Comment tout s'enchaîne (Vue visuelle)

```mermaid
flowchart TD
    subgraph P1["1️⃣ DÉMARRAGE (Une seule fois au début)"]
        S1["p.connect(p.GUI)\nOuvre la fenêtre 3D"] --> S2["p.setGravity() + p.setPhysicsEngineParameter()\nRègle la gravité et le pas de temps dt"]
        S2 --> S3["p.loadURDF('...tx60l.urdf', useFixedBase=True)\nCharge le robot fixé au sol"]
        S3 --> S4["Repères : moteurs = [0,1,2,3,4,5] | outil (ee_index) = 6"]
    end

    subgraph P2["2️⃣ EN PARALLÈLE (Pendant toute la simulation)"]
        direction LR
        subgraph Main["🧠 TON CODE (Thread Principal)"]
            M1["1. Calcule la cible\n(MGI / Trajectoire / Config test)"] --> M2["2. Convertit les angles\nq_modèle → q_robot"]
            M2 -->|"Écrit avec 'with lock:'"| CV["📦 current_var\n(Cible des 6 moteurs)"]
        end
        subgraph Thread["⚙️ ARRIÈRE-PLAN (240 fois / seconde)"]
            T1["1. Lit current_var\n(avec 'with lock:')"] --> T2["2. p.setJointMotorControlArray()\nEnvoie l'ordre aux 6 moteurs"]
            T2 --> T3["3. p.stepSimulation()\nFait avancer le temps de dt"]
            T3 --> T1
        end
        CV -.-> T1
    end

    subgraph P3["3️⃣ LECTURE & VÉRIFICATION (À tout moment ou à la fin)"]
        L1["p.getLinkState(robot, 6)\nLit position [x,y,z] + quaternion de l'outil"] --> L2["p.getEulerFromQuaternion() / getMatrixFromQuaternion()\nCompare avec ton MGD"]
    end

    subgraph P4["4️⃣ ARRÊT PROPRE"]
        E1["running = False  →  sim_thread.join()  →  p.disconnect()"]
    end

    P1 --> P2 --> P3 --> P4
```

### 🔑 Les 3 mots-clés du script à retenir :
- **`current_var`** : La "boîte aux lettres" contenant les 6 valeurs envoyées aux moteurs (positions $q$ ou vitesses $\dot{q}$).
- **`lock`** (`with lock:`) : Le verrou qui empêche ton code d'écrire dans `current_var` au même instant où le thread le lit.
- **`control_joints = [0..5]` / `ee_index = 6`** : Les 6 moteurs commandables ont les indices `0` à `5`, et l'outil (repère $R_e$) a l'indice `6`.

---

## 🧰 3. Les Fonctions Essentielles (Paramètres & Rôle)

### 🏗️ A. Démarrer, avancer et fermer PyBullet
| Fonction | Paramètres utiles | Ce qu'elle fait |
| :--- | :--- | :--- |
| **`p.connect(...)`** | `p.GUI` *(avec vue 3D)* ou `p.DIRECT` *(sans fenêtre, rapide)* | Lance le simulateur. |
| **`p.setGravity(...)`** | `(0, 0, -9.81)` *(gravité $x, y, z$ en $\text{m/s}^2$)* | Active la gravité vers le bas. |
| **`p.setPhysicsEngineParameter(...)`** | `fixedTimeStep=dt, numSubSteps=1` | Définit le pas de temps physique $\Delta t$ (ex: `0.001` s). |
| **`p.loadURDF(...)`** | `urdf_path`, `[0,0,0]`, `[0,0,0,1]`, `useFixedBase=True` | Charge un fichier `.urdf` à une position/orientation. `useFixedBase=True` visse le socle au sol. |
| **`p.stepSimulation()`** | *(aucun)* | Calcule **1 pas de physique** ($\Delta t$) : commandes $\to$ collisions $\to$ mouvement. |
| **`p.disconnect()`** | *(aucun)* | Ferme proprement le simulateur et la fenêtre 3D. |

---

### 🎮 B. Envoyer des ordres aux moteurs
| Fonction | Paramètres importants | Ce qu'elle fait |
| :--- | :--- | :--- |
| **`p.setJointMotorControlArray(...)`** | `robot`, `control_joints` (`[0..5]`)<br>`controlMode` :<br>• `p.POSITION_CONTROL` + **`targetPositions=q`**<br>• `p.VELOCITY_CONTROL` + **`targetVelocities=qp`** + `forces`<br>• `p.TORQUE_CONTROL` + **`forces=tau`**<br>`positionGains=[kp]*6`, `velocityGains=[kv]*6` | **La fonction principale de commande.** Pilote les 6 moteurs en **angle**, en **vitesse** ou en **couple**. `kp` règle la force de rappel, `kv` amortit les oscillations. |
| **`control.setJointPosition(...)`** *(dans `control.py`)* | `robId`, `position`, `controllable_joints`, `kp=1.1`, `kv=1.0` | Raccourci sans thread : envoie une position cible et fait tourner `stepSimulation()` pendant 240 pas. |

---

### 📡 C. Lire l'état réel du robot et de l'outil
| Fonction | Paramètres utiles | Ce qu'elle renvoie / Ce qu'elle fait |
| :--- | :--- | :--- |
| **`p.getLinkState(...)`** | `robot`, `ee_index` (`6`), `computeLinkVelocity=1` | Renvoie `state` (un tuple) :<br>• `state[0]` = **position** `[x, y, z]` en mètres<br>• `state[1]` = **orientation** en Quaternion `[qx, qy, qz, qw]`<br>• `state[6]` = **vitesse linéaire** `[vx, vy, vz]` |
| **`control.get_ee_state(...)`** *(dans `control.py`)* | `robotId`, `ee_index` | Raccourci qui renvoie directement `(pos, vel)` de l'outil. |
| **`control.getJointStates(...)`** *(dans `control.py`)* | `robId`, `controllable_joints` | Renvoie 3 listes sur les 6 moteurs : `positions` ($q$), `velocities` ($\dot{q}$) et `torques` ($\tau$). |

---

### 🧮 D. Conversions d'angles, Modèles PyBullet & Affichage 3D
| Fonction | Paramètres utiles | Ce qu'elle fait |
| :--- | :--- | :--- |
| **`p.getEulerFromQuaternion(...)`** | `quat` (`[qx, qy, qz, qw]`) | Transforme un quaternion PyBullet en **3 angles d'Euler** `[roll, pitch, yaw]` (en rad). |
| **`p.getQuaternionFromEuler(...)`** | `[roll, pitch, yaw]` (en rad) | Inverse : transforme 3 angles d'Euler en **quaternion** pour PyBullet. |
| **`p.getMatrixFromQuaternion(...)`** | `quat` | Renvoie la **matrice de rotation $3 \times 3$** (à mettre en forme avec `.reshape(3, 3)` pour comparer au MGD). |
| **`p.calculateInverseKinematics(...)`** | `robot`, `6`, `targetPosition`, `targetOrientation` (quat) | **MGI de PyBullet** : calcule et renvoie les 6 angles $q$ pour atteindre la cible. |
| **`p.calculateJacobian(...)`** | `robot`, `6`, `[0,0,0]`, `q`, `[0]*6`, `[0]*6` | **Jacobienne de PyBullet** : renvoie `(J_lin, J_ang)` ($3\times 6$ chacun) pour comparer avec votre MDD. |
| **`affiche.draw_coordinate_frame(...)`** | `pos`, `orn` (quat), `length=0.25` | Dessine les 3 axes colorés (Rouge=X, Vert=Y, Bleu=Z) dans la vue 3D. |

---

## ⚠️ 3 Règles d'Or pour éviter les bugs
1. **Dossier `staubli/` :** Il doit être dans `tools/` (`tools/staubli/staubli_tx60_support/urdf/tx60l.urdf`).
2. **Thread sécurisé :** Toujours entourer la modification de `current_var` avec `with lock:`.
3. **Bug du squelette `thread_simulation.py` (ligne 122) :** Remplacer `affiche.create_coordinate_frame()` *(inexistant)* par `affiche.draw_coordinate_frame([0,0,0], [0,0,0,1], length=1.0)`.
