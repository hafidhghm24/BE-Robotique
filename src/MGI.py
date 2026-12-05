import json
import os
import numpy as np
import pybullet as p
import ConfigConvert

SRC_DIR = os.path.dirname(os.path.abspath(__file__))
URDF_PATH = os.path.join(SRC_DIR, "..", "tools", "staubli", "staubli_tx60_support", "urdf", "tx60l.urdf")


def _charger_mgd():
    """Charge uniquement la fonction MGD depuis MGD.ipynb sans exécuter ses cellules PyBullet."""
    with open(os.path.join(SRC_DIR, "MGD.ipynb"), encoding="utf-8") as f:
        cells = json.load(f)["cells"]
    ns = {"np": np, "pi2": np.pi / 2, "pi": np.pi}
    for cell in cells:
        code = "".join(cell["source"])
        if "def MGD(" in code:
            exec(code, ns)
            return ns["MGD"]
    raise RuntimeError("Fonction MGD introuvable dans MGD.ipynb")


MGD = _charger_mgd()


def T06_to_x(T06):
    pos = T06[:3, 3]
    R = T06[:3, :3]
    roll = np.arctan2(R[2, 1], R[2, 2])
    pitch = np.arctan2(-R[2, 0], np.sqrt(R[0, 0]**2 + R[1, 0]**2))
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return np.concatenate((pos, [roll, pitch, yaw]))


def MGI(robot, x_cible):
    pos = x_cible[:3]
    quat = p.getQuaternionFromEuler(x_cible[3:])
    q_urdf = list(p.calculateInverseKinematics(
        robot, 6, pos, quat,
        maxNumIterations=500,
        residualThreshold=1e-7
    ))
    q_mod = ConfigConvert.config_convert(q_urdf, "qrob2qmod")
    return q_mod, q_urdf


if __name__ == "__main__":
    p.connect(p.DIRECT)  # Remplace par p.GUI si tu veux voir le robot en 3D
    robot = p.loadURDF(URDF_PATH, useFixedBase=True)

    # 1. On part d'une config connue pour obtenir une cible x atteignable
    q_test = [0.3, -1.0, 0.8, 0.2, 0.5, -0.2]
    _, T06, _, _ = MGD(q_test)
    
    x_cible = T06_to_x(T06)

    # résoudre le MGI depuis x_cible
    q_sol, q_sol_urdf = MGI(robot, x_cible)
 

    #pybulet
    for i in range(6):
        p.resetJointState(robot, i, q_sol_urdf[i])

    _, T06_verif, _, _ = MGD(q_sol)
    x_verif = T06_to_x(T06_verif)

    #resultats
    print("q_test:", np.round(q_test, 4))
    print("q_sol:", np.round(q_sol, 4))
    print("x_cible:", np.round(x_cible, 4))
    print("x_verif:", np.round(x_verif, 4))
    print("Erreur:", np.max(np.abs(x_cible - x_verif)))

    # Si tu passes en p.GUI, décommente la ligne ci-dessous pour garder la fenêtre ouverte :
    # input("Appuie sur Entrée pour fermer...")
    if p.isConnected():
        p.disconnect()
