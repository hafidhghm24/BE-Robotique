import os
import subprocess
import numpy as np
import pybullet as p
import matplotlib.pyplot as plt
import ConfigConvert
import sys
import time
SRC_DIR = os.path.dirname(os.path.abspath(__file__))
URDF_PATH = os.path.join(SRC_DIR, "..", "tools", "staubli", "staubli_tx60_support", "urdf", "tx60l.urdf")
sys.path.append(os.path.join(SRC_DIR, "..", "tools"))
import control
import affiche

pi2 = np.pi / 2
pi = np.pi

'''
nja=nj-3
control_joints = list(range(0, nja))

frame_ee = []
'''
def MGD(q):
    q1, q2, q3, q4, q5, q6 = q[0], q[1], q[2], q[3], q[4], q[5]
    theta = np.array([q1, q2, q3, q4, q5, q6])
    alpha = np.array([0, -pi2, 0, pi2, -pi2, pi2])
    r = np.array([0.375, 0, 0.02, 0.45, 0, 0.07])
    a = np.array([0, 0, 0.4, 0, 0, 0])
    transform = []
    Zi = []
    OOtemp = []
    T06 = np.eye(4)
    for i in range(len(q)):
        T = np.array([
            [np.cos(theta[i]), -np.sin(theta[i]), 0.0, a[i]],
            [np.sin(theta[i]) * np.cos(alpha[i]), np.cos(theta[i]) * np.cos(alpha[i]), -np.sin(alpha[i]), -np.sin(alpha[i]) * r[i]],
            [np.sin(theta[i]) * np.sin(alpha[i]), np.cos(theta[i]) * np.sin(alpha[i]), np.cos(alpha[i]), np.cos(alpha[i]) * r[i]],
            [0, 0, 0, 1]
        ])
        transform.append(T)
        T06 = np.dot(T06, T)
        Zi.append(T06[:3, 2])
        OOtemp.append(T06[:3, 3])

    return transform, T06, Zi, OOtemp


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
    print(f"quat = {quat}")
    q_urdf = list(p.calculateInverseKinematics(
        robot, 6, pos, quat,
        maxNumIterations=500,
        residualThreshold=1e-7
    ))
    q_mod = ConfigConvert.config_convert(q_urdf, "qrob2qmod")
    return q_mod, q_urdf


def jacobienne(Zi, OOtemp):
    n = len(Zi)
    J = np.zeros((6, n))
    colonneI = np.zeros(6)
    OOfinal = np.zeros((n, 3))

    o0o6 = OOtemp[-1]
    OOfinal[0] = o0o6 - OOtemp[0]
    OOfinal[1] = o0o6 - OOtemp[1]
    OOfinal[2] = o0o6 - OOtemp[2]
    OOfinal[3] = o0o6 - OOtemp[3]
    OOfinal[4] = o0o6 - OOtemp[4]
    OOfinal[5] = o0o6 - OOtemp[5]

    for i in range(n):
        colonneI = np.append(np.cross(Zi[i], OOfinal[i]), Zi[i])
        J[:, i] = colonneI

    return J


def MDD(q, q_point):
    T, T06, Zi, OOtemp = MGD(q)
    J = jacobienne(Zi, OOtemp)
    print("J =\n", np.round(J, 3))
    det_J = np.linalg.det(J)
    print(f"det de J = {det_J}")
    x_point = J @ q_point
    return x_point


def MDI(J, Xd):
    return np.dot(np.linalg.pinv(J), Xd)


def traj(A, B, V_A, V_B, K_A, K_B, T):
    M = np.array([
        [1, 0, 0, 0, 0, 0],
        [1, T, T**2, T**3, T**4, T**5],
        [0, 1, 0, 0, 0, 0],
        [0, 1, 2*T, 3*(T**2), 4*(T**3), 5*(T**4)],
        [0, 0, 2, 0, 0, 0],
        [0, 0, 2, 6*T, 12*(T**2), 20*(T**3)]
    ])

    a = np.array([A[0], B[0], V_A[0], V_B[0], K_A[0], K_B[0]])
    x_t = np.dot(np.linalg.inv(M), a)
    b = np.array([A[2], B[2], V_A[2], V_B[2], K_A[2], K_B[2]])
    z_t = np.dot(np.linalg.inv(M), b)
    y_t = np.array([A[1], 0, 0, 0, 0, 0])

    dtx_t = np.array([x_t[1], 2*x_t[2], 3*x_t[3], 4*x_t[4], 5*x_t[5]])
    dty_t = np.array([0, 0, 0, 0, 0])
    dtz_t = np.array([z_t[1], 2*z_t[2], 3*z_t[3], 4*z_t[4], 5*z_t[5]])

    ndx = (np.linalg.norm(dtx_t))**0.5
    ndy = (np.linalg.norm(dty_t))**0.5
    ndz = (np.linalg.norm(dtz_t))**0.5

    ddtx_t = np.array([2*x_t[2], 6*x_t[3], 12*x_t[4], 20*x_t[5]])
    ddty_t = np.array([0, 0, 0, 0])
    ddtz_t = np.array([2*z_t[2], 6*z_t[3], 12*z_t[4], 20*z_t[5]])

    nddx = (np.linalg.norm(ddtx_t))**0.5
    nddy = (np.linalg.norm(ddty_t))**0.5
    nddz = (np.linalg.norm(ddtz_t))**0.5

    X = np.array([x_t, y_t, z_t])
    dtX = np.array([dtx_t, dty_t, dtz_t])
    ddtX = np.array([ddtx_t, ddty_t, ddtz_t])

    ndtX = (np.linalg.norm(np.array([ndx, ndy, ndz])))**0.5
    nddtX = (np.linalg.norm(np.array([nddx, nddy, nddz])))**0.5

    return X, dtX, ddtX, ndtX, nddtX


def fct(X, t):
    coord = [X[0][0], X[1][0], X[2][0]]
    for i in range(1, len(X[0])):
        coord[0] += X[0][i] * (t**i)
        coord[1] += X[1][i] * (t**i)
        coord[2] += X[2][i] * (t**i)
    return coord


def TrajCompAff(robot, pos, ori, control_joints, frame_ee):
    xbut = pos
    qinv = list(p.calculateInverseKinematics(robot, 6, xbut, ori))
    yield qinv


def menu():
    subprocess.run(["echo", "-e", "\033[1;35m-----"])
    print("veuillez svp introduire A : ")
    A = list(map(float, (input("A : ").split())))
    print(f"A = {A}")
    print("veuillez svp introduire B : ")
    B = list(map(float, input("B : ").split()))
    print(f"B = {B}")
    print("veuillez svp introduire VA : ")
    VA = list(map(float, (input("VA : ").split())))
    print(f"V_A = {VA}")
    print("veuillez svp introduire VB : ")
    VB = list(map(float, input("VB : ").split()))
    print(f"V_B = {VB}")
    print("veuillez svp introduire KA : ")
    KA = list(map(float, (input("KA : ").split())))
    print(f"KA = {KA}")
    print("veuillez svp introduire KB : ")
    KB = list(map(float, input("KB : ").split()))
    print(f"KB = {KB}")
    print("veuillez svp introduire T : ")
    T = float(input("T : "))
    print(f"T = {T}")
    print("veuillez svp introduire Te : ")
    Te = float(input("Te : "))
    print(f"Te = {Te}")

    X, dtX, ddtX, Xd, Xdd = traj(A, B, VA, VB, KA, KB, T)

    plage = np.arange(0, T, Te)
    pos = []
    vit = []
    acc = []

    for i in range(len(plage)):
        pos.append(fct(X, plage[i]))
        vit.append(fct(dtX, plage[i]))
        acc.append(fct(ddtX, plage[i]))

    print("Courbes de positions : x(t),y(t),z(t)")
    plt.title("Courbe de Position")
    plt.xlabel("t")
    plt.plot(pos, label=["x", "y", "z"])
    plt.legend()
    plt.show()
    plt.close()

    print("Courbes de vitesses : ẋ(t),ẏ(t),ż(t)")
    plt.title("Courbe de Vitesse")
    plt.xlabel("t")
    plt.plot(vit, label=["ẋ", "ẏ", "ż"])
    plt.legend()
    plt.show()
    plt.close()

    print("Courbes d'accélerations :  x¨(t),y¨(t),z¨(t)")
    plt.title("Courbe d'Accéleration")
    plt.xlabel("t")
    plt.plot(acc, label=["ẍ", "ÿ", "z̈"])
    plt.legend()
    plt.show()
    plt.close()

    print("Courbe de vitesse")
    VitesseNorme = [(x[0]**2 + x[1]**2 + x[2]**2)**0.5 for x in vit]

    print("Courbes de vitesse de Ẋ(t)")
    plt.title("Courbe de Vitesse ")
    plt.xlabel("t")
    plt.plot(VitesseNorme)
    plt.show()
    plt.close()

    PositionNorme = [(x[0]**2 + x[1]**2 + x[2]**2)**0.5 for x in pos]

    print("Courbes de X(t)")
    plt.title("Courbe de position ")
    plt.xlabel("t")
    plt.plot(PositionNorme)
    plt.show()
    plt.close()

    if not p.isConnected():
        p.connect(p.GUI)
        p.setGravity(0,0,-9.81)
        p.setTimeStep(Te)

    ori = [0, 0, 0, 1]
    robot = p.loadURDF(URDF_PATH, [0, 0, 0], [0, 0, 0, 1], flags=p.URDF_USE_INERTIA_FROM_FILE, useFixedBase=True)
    q = [list(p.calculateInverseKinematics(robot, 6, x, ori,maxNumIterations = 200)) for x in pos]

    print("Courbes de q(t)")
    plt.title("Courbe des liaisons q(t) ")
    plt.xlabel("t")
    plt.plot(q, label=["q1", "q2", "q3", "q4", "q5", "q6"])
    plt.legend()
    plt.show()
    plt.close()

    print("Choisir un qfig : \n"
          "1 - qfig = [0.3, -0.6, 0.8, 0.4, 0.5, 0.2] \n"
          "2 - qfig = [0, 0, pi2, 0, 0, 0] \n"
          "3 - qfig = [0, 0, 0, pi2, 0, 0]")
    choice = int(input())
    if choice == 2:
        qfig = [0, 0, pi2, 0, 0, 0]
    elif choice == 3:
        qfig = [0, 0, 0, pi2, 0, 0]
    else:
        qfig = [0.3, -0.6, 0.8, 0.4, 0.5, 0.2]

    T_msat, T06, Zi, OOtemp = MGD(qfig)
    J = jacobienne(Zi, OOtemp)
    qd = [MDI(J, x + [0, 0, 0]) for x in vit]

    print("Courbes de q̇(t)")
    plt.title("Courbe des liaisons q̇(t) ")
    plt.xlabel("t")
    plt.plot(qd, label=["q̇1", "q̇2", "q̇3", "q̇4", "q̇5", "q̇6"])
    plt.legend()
    plt.show()
    plt.close()

    #Simulation

    print("Déplacement du robot du point A vers le point B")
    '''
    for val in pos:
        qinv = TrajCompAff(robot, val, [0,0,0,1], control_joints, frame_ee)
        control.PositionAffiche(robot, control_joints, qinv, frame_ee)
    '''

    id_x, id_y, id_z = affiche.creation_repere(robot, 6)
    for j in range(6):
        p.resetJointState(robot, j, q[0][j])
    for qi in q:
        p.setJointMotorControlArray(robot, range(6), p.POSITION_CONTROL, targetPositions=qi)
        p.stepSimulation()
        affiche.update_repere_outil(robot, 6, id_x, id_y, id_z)
        time.sleep(Te)
    pos_ee, vel_ee = control.get_ee_state(robot, 6)
    print("Position finale PyBullet :", np.round(pos_ee, 4))

    if p.isConnected():
        p.disconnect()


if __name__ == "__main__":
    menu()


#(done) A = 0.25 0.02 0.85 | B = 0.55 0.02 0.85 | VA=VB=KA=KB = 0 0 0 | T = 2 | Te = 0.01
#(done) A = 0.30 0.02 0.95 | B = 0.50 0.02 0.75 | VA = 0.15 0 0 | VB = 0 0 -0.15 | KA = 0.3 0 0 | KB = 0 0 0.3 | T = 2 | Te = 0.01