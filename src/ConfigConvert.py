import numpy as np

def config_convert(q, mode="qmod2qrob"):
    '''! @brief convertire le q pour avoir la meme config avec la simulation
    @param q configuration
    @param mode 'qmod2qrob' ou 'qrob2qmod'
    @return q_new la nouvelle configuration
    '''
    
    pi2 = np.pi / 2
    q_new = list(q)
    
    if mode == "qmod2qrob":
        print("conversion (q modéle => q robot)")
        q_new[1] = q_new[1] + pi2
        q_new[2] = q_new[2] - pi2
    
    elif mode == "qrob2qmod":
        print("conversion (q robot => q modéle)")
        q_new[1] = q_new[1] - pi2
        q_new[2] = q_new[2] + pi2
    
    else: print("erreur mode = 'qmod2qrob' ou 'qrob2qmod'")
    
    return q_new
