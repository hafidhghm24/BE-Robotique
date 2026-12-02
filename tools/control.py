#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Wed May 13 14:12:09 2026

@author: taix
"""

import pybullet as p
import pybullet_data
import numpy as np
import time

# --- Configuration des paramètres ---
START_POS = np.array([.4, 0.2, 0.5])  # [x, y, z]
END_POS = np.array([.6, 0.2, 0.5])
V_MAX = .10   # m/s
A_MAX = .10   # m/s^2
TARGET_FORCE = -10.0  # Force vers le bas en Newtons
DT = 1./240.

######################################################
# Fonction pour récupèrer la position et la vitesse actuelle de l'OT (ee: end effector)
#
def get_ee_state(robotId, ee_index):
    state = p.getLinkState(robotId, ee_index, computeLinkVelocity=1)
    pos = np.array(state[0])
    vel = np.array(state[6])
    return pos, vel
######################################################
#  Fonction pour récupèrer la configuration q, sa vitesse da/dt ainsi que les couples articulaires
#
def getJointStates(robId, controllable_joints):
    joint_states = p.getJointStates(robId, controllable_joints)
    joint_positions = [state[0] for state in joint_states]
    joint_velocities = [state[1] for state in joint_states]
    joint_torques = [state[3] for state in joint_states]
    return joint_positions, joint_velocities, joint_torques
######################################################################
#  Fonction pour faire un contrôle articulaire (joint) en position
def setJointPosition(robId, position, controllable_joints,kp=1.1, kv=1.0):
#    print('Joint position controller',controllable_joints )
    zero_vec = [0.0] * len(controllable_joints)
    p.setJointMotorControlArray(robId,
                                controllable_joints,
                                p.POSITION_CONTROL,
                                targetPositions=position,
                                targetVelocities=zero_vec,
                                positionGains=[kp] * len(controllable_joints),
                                velocityGains=[kv] * len(controllable_joints))
    for _ in range(240): # to settle the robot to its position
        p.stepSimulation()
        time.sleep(0.001)
#####################################################################
# Fonction pour comparer deux configurations angulaires (en radians).
#
# Retourne True si toutes les articulations sont égales à 'eps' près,
#           False sinon
#
def check_joint_equality(q1, q2, eps):

    q1_arr = np.array(q1)
    q2_arr = np.array(q2)
    
    diff = (q1_arr - q2_arr + np.pi) % (2 * np.pi) - np.pi
    return np.all(np.abs(diff) < eps)
######################################################################
def Position(robId, position, controllable_joints):
    print('Position controller')
    EPSILON = 0.001 # erreur <0.06 deg par axe
    KP_JOINT= [0.1,0.8,0.1,0.1,0.1,0.1]
    KD_JOINT= [1,1,1,1,1,1]
    p.setJointMotorControlArray(robId,
                                controllable_joints,
                                p.POSITION_CONTROL,
                                targetPositions=position,
                                positionGains=KP_JOINT,
                                velocityGains=KD_JOINT)
    # Sous-boucle dynamique : on attend que le robot atteigne la cible
    i=1
    current_q = getJointStates(robId)
    tfin = check_joint_equality(current_q[0], position, EPSILON)
    print("Tfin=",tfin)
    while i<100 and not tfin:
        p.stepSimulation()
        i=i+1
        print("i=",i)
        # Récupération de la position articulaire actuelle
        current_q = getJointStates(robId)
        tfin = check_joint_equality(current_q[0], position, EPSILON)
        time.sleep(1./1000)
        
#####################################################################
# Fonction pour calculer le MGD avec Pybullet (à comparer avec vote MGD)
#
def solveForwardPositonKinematics(robId, joint_pos,end_eff_index):
    # get end-effector link state
    eeState = p.getLinkState(robId, end_eff_index)
    link_trn, link_rot, com_trn, com_rot, frame_pos, frame_rot = eeState
    eePose = list(link_trn) + list(p.getEulerFromQuaternion(link_rot))
    print('End-effector pose:', eePose)
    return eePose        

