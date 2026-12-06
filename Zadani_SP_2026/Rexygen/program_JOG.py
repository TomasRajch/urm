# ****************************************************
# Pro spusteni jako SCRIPT v Pythonu
# ****************************************************
import sys
import traceback
from pathlib import Path
try:
    from PyRexExt import REX  # pylint: disable=import-error

    def eprint(msg):
        REX.TraceError(msg)
except:
    def eprint(*args, **kwargs):
        print(*args, file=sys.stderr, **kwargs)

    class Item:
        def __init__(self):
            self.v = None

    class REX:
        """
        Objekt REX, ktery nahrazuje objekt co se pridava standardne pokud se skript vola v bloku PYTHON
        Jedna se pouze o pseudo tridu aby se mohlo pouzivat standardni volani funkci pro REXYGEN
        """
        RexDataPath = ''
        @staticmethod
        def Trace(msg):
            print(msg)

        @staticmethod
        def TraceInfo(msg):
            print(msg)

        @staticmethod
        def TraceWarning(msg):
            eprint(msg)

        @staticmethod
        def TraceError(msg):
            eprint(msg)

        # Zadefinovani prazdnych vstupu, vystupu a parametru
        u0 = Item(); u1 = Item(); u2 = Item(); u3 = Item()
        u4 = Item();u5 = Item(); u6 = Item(); u7 = Item()
        u8 = Item(); u9 = Item(); u10 = Item(); u11 = Item()
        u12 = Item(); u13 = Item(); u14 = Item(); u15 = Item()

        y0 = Item(); y1 = Item(); y2 = Item(); y3 = Item()
        y4 = Item();y5 = Item(); y6 = Item(); y7 = Item()
        y8 = Item(); y9 = Item(); y10 = Item(); y11 = Item()
        y12 = Item(); y13 = Item(); y14 = Item(); y15 = Item()

        p0 = Item(); p1 = Item(); p2 = Item(); p3 = Item()
        p4 = Item();p5 = Item(); p6 = Item(); p7 = Item()
        p8 = Item(); p9 = Item(); p10 = Item(); p11 = Item()
        p12 = Item(); p13 = Item(); p14 = Item(); p15 = Item()
# ****************************************************
# ****************************************************


import numpy

# Deklarace globálních proměnných s výchoyí hodnotou None
global DHpar, baseComp, endEffComp, jointType, numOfJoints, jointLimit, T0b, TeN, singularityStop, SM_min, endEffPos_interp, output1_last, output2_last, DoFlock, MouseDoFlockMode, MoveTargetPointMCS_prev, MoveTargetPointMCS_rising, posErrorAxis_trans_base_prev, posErrorAxis_orient_base_prev, ML_run,ML_TargetPoint_posErrorTrans_threshold,ML_TargetPoint_posErrorOrient_threshold

# the init procedure is executed once when the REXLANG function block initializes
def init():
    REX.Trace("PYTHON INIT")

    # Globalni promenne se musi pro kazdou funkci deklarovat znova pomoci slova `global`
    global DHpar, baseComp, endEffComp, jointType, numOfJoints, jointLimit, T0b, TeN, TmN, singularityStop, SM_min, endEffPos_interp, output1_last, output2_last, DoFlock, MouseDoFlockMode, MoveTargetPointMCS_prev, MoveTargetPointMCS_rising, posErrorAxis_trans_base_prev, posErrorAxis_orient_base_prev, ML_run,ML_TargetPoint_posErrorTrans_threshold,ML_TargetPoint_posErrorOrient_threshold

    robotModel = REX.p0.v # DHpar: d_i[m], theta_i[rad], a_i[m], alpha_i[rad], jointType (0 = R, 1 = P), jointMinPos, jointMaxPos

    # DH parametry robotu
    REX.Trace("RexDataPath = " + REX.RexDataPath)
    DHpar_data = numpy.genfromtxt(REX.RexDataPath + robotModel + "_DHpar.txt", comments="#", delimiter=",")
    DHpar = DHpar_data[:,0:4:1]
    jointType = DHpar_data[:,4]
    jointLimit = DHpar_data[:,5:7:1]
    REX.Trace("DHpar = " + str(DHpar))
    REX.Trace("jointType = " + str(jointType))
    REX.Trace("jointLimit = " + str(jointLimit))

    numOfJoints = numpy.shape(jointType)[0]
    REX.Trace("numOfJoints = " + str(numOfJoints))

    # inicializace 
    singularityStop = False
    output1_last = 0
    output2_last = 0
    MoveTargetPointMCS_prev = False
    MoveTargetPointMCS_rising = False
    ML_run = False

    # inicializace vystupu
    REX.y0.v = numpy.zeros([numOfJoints,1])# dQ_deg
    REX.y1.v = 0 # singularityStop
    REX.y2.v = 1 # factor*factor_posLim_final*factor_singLimit
    REX.y3.v = 0 # limitingJoint.item(0)+1
    REX.y4.v = numpy.zeros([6,1]) # X
    REX.y5.v = numpy.identity(3) # X_rotMatrix
    REX.y6.v = numpy.zeros([6,1]) # dX
    REX.y7.v = numpy.zeros([4,1]) # Quat
    REX.y8.v = numpy.zeros([7,1]) #[XYZ;Quat]
    return


# the main procedure is executed repeatedly (once in each sampling period)
def main():
    # Globalni promenne se musi pro kazdou funkci deklarovat znova
    global DHpar, baseComp, endEffComp, jointType, numOfJoints, jointLimit, T0b, TeN, TmN, singularityStop, SM_min, endEffPos_interp, output1_last, output2_last, DoFlock, MouseDoFlockMode, MoveTargetPointMCS_prev, MoveTargetPointMCS_rising, posErrorAxis_trans_base_prev, posErrorAxis_orient_base_prev, ML_run,ML_TargetPoint_posErrorTrans_threshold,ML_TargetPoint_posErrorOrient_threshold
    
    # kompenzace zakladny a koncoveho efektoru a mysi (orientace ZYX Eulerovy uhly) - nacita se vzdy v pripade zmeny kompenzaci za behu
    baseEndEffComp = REX.u4.v
    baseComp = baseEndEffComp[0,:]
    endEffComp = baseEndEffComp[1,:]
    T0b = numpy.r_[numpy.c_[ZYXEA2rotMatrix(baseComp[3:6:1]),baseComp[0:3:1].transpose()],numpy.array([[0,0,0,1]])]
    TeN = numpy.r_[numpy.c_[ZYXEA2rotMatrix(endEffComp[3:6:1]),endEffComp[0:3:1].transpose()],numpy.array([[0,0,0,1]])]
    mouseEndEffComp = REX.u6.v
    TmN = numpy.r_[numpy.c_[ZYXEA2rotMatrix(mouseEndEffComp[0,3:6:1]),mouseEndEffComp[0,0:3:1].transpose()],numpy.array([[0,0,0,1]])]
    DoFlock = REX.u10.v
    MouseDoFlockMode = REX.u11.v
    dQ_bodyShaping = REX.u12.v

    # REX.Trace("T0b = " + str(T0b))
    # REX.Trace("TeN = " + str(TeN))

    # dalsi parametry
    optimize = REX.p1.v
    maxJointVel = numpy.absolute(REX.p2.v)/180*numpy.pi # [deg/s]
    SM_min = numpy.absolute(REX.p3.v) # singularity measure SM = norm_dX/norm_dQ = 1/norm(J^-1*(dX/norm_dX))
    checkJointLimit = REX.p4.v
    checkSingularity = REX.p5.v
    endEffPos_interp = REX.p6.v # typ zobecnenych souradnic orientace: 0 = ZYX Euler uhly, 1 = rotation vector
    ML_par = numpy.array([REX.p7.v,REX.p8.v,REX.p9.v,REX.p10.v,REX.p11.v,REX.p12.v]) # [maxVelTrans[mm/s],maxAccelTrans[mm/s2],maxVelOrient[deg/s],maxAccelOrient[deg/s2],gainPos,gainOrient]
    TargetPoint_ACS_MCS = REX.p13.v # souradnice ciloveho bodu pro linearni pohyb (MoveTargetPoint): 0 = ACS, 1 = MCS 
    ML_TargetPoint_posErrorTrans_threshold = REX.p14.v/1000 # Maximalni polohova chyba v transalci pro zastaveni MoveLinear [mm]
    ML_TargetPoint_posErrorOrient_threshold = REX.p15.v/180*numpy.pi # Maximalni polohova chyba v orientaci pro zastaveni MoveLinear [deg]

    # perioda tasku
    sampleTime = REX.u14.v

    # akt. kloubove souradnice robotu
    Q = REX.u0.v/180*numpy.pi
    dQ = REX.u1.v/180*numpy.pi
    # REX.Trace("Q = " + str(Q))

    # REX.Trace("dX = " + str(dX))
    # REX.Trace("Q = " + str(Q))
    
    # velocityFactor
    velocityFactor = REX.u9.v 
    
    onlyDGMcomp = REX.u5.v
    if onlyDGMcomp: # Vypocet POUZE DGM + POKU (rychlosti)- vse ostatni nefunguje
        dQ_new_noLim,dQ_opt_new_noLim,X,X_rotMatrix,X_Quat,posError,dX_demand_ML,Jeb = jointVelComp(numpy.zeros([6,1]),numpy.nan,Q,0,False,ML_par,sampleTime,DoFlock,dQ_bodyShaping)

        REX.y0.v = dQ_new_noLim # dQ_deg
        REX.y1.v = 0 # singularityStop
        REX.y2.v = 0 # factor*factor_posLim_final*factor_singLimit
        REX.y4.v = X
        REX.y5.v = X_rotMatrix
        REX.y6.v = numpy.matmul(Jeb,dQ) 
        REX.y7.v = X_Quat
        REX.y8.v = numpy.r_[X[0:3:1,0:1:1],X_Quat]

        # rlim RESET
        output1_last = 0
        output2_last = 0
    else: # Vypocet VSE

        # vypocet kloubovych rychlosti - bez limitace
        
        if REX.u8.v: # MoveTargetPointMCS = True (MoveLinear na targetPointMCS)
            # REX.Trace("MoveLinear to target point " + str(REX.u7.v) + "[XYZ[mm],ZYXEulerAngles[deg]]")
            
            # detekce nabezne hrany aktivace MoveTargetPointMCS
            if MoveTargetPointMCS_prev == False:
                MoveTargetPointMCS_prev = True
                MoveTargetPointMCS_rising = True
                
                REX.Trace("MoveTargetPointMCS_rising = " + str(MoveTargetPointMCS_rising))
            else:
                MoveTargetPointMCS_rising = False
            
            jogMode = 0 # pohyb v BASE

            dX = numpy.zeros([6,1])
            norm_dX = numpy.linalg.norm(dX)
            
            target_coords = REX.u7.v # MCS: [XYZ,ZYXEulerAngles] [m, rad]; ACS: Q [deg]
            if TargetPoint_ACS_MCS:                
                X_target = numpy.r_[target_coords[0:1:1,0:3:1].transpose(),rotMat2Quat(ZYXEA2rotMatrix(target_coords[0,3:6:1]))] # [XYZ[m];Quat]
            else:
                TargetPoint_homMatrices = DGM(target_coords[0,:]/180*numpy.pi,T0b,TeN)
                X_target = numpy.r_[TargetPoint_homMatrices[numOfJoints+1,0:3:1,3:4:1],rotMat2Quat(TargetPoint_homMatrices[numOfJoints+1,0:3:1,0:3:1])] # [XYZ[m];Quat]
        else:
            MoveTargetPointMCS_prev = False

            jogMode = REX.u3.v # dle vstupu
            
            # pozadovany JOG
            dX = numpy.matmul(numpy.diag([1/1000,1/1000,1/1000,numpy.pi/180,numpy.pi/180,numpy.pi/180]),REX.u2.v)
            norm_dX = numpy.linalg.norm(dX)
            
            X_target = numpy.nan

            # rlim RESET
            output1_last = 0
            output2_last = 0

        dQ_new_noLim,dQ_opt_new_noLim,X,X_rotMatrix,X_Quat,posError,dX_demand_ML,Jeb = jointVelComp(dX,X_target,Q,jogMode,optimize,ML_par,sampleTime,DoFlock,dQ_bodyShaping)
        norm_dQ_new_noLim = numpy.linalg.norm(dQ_new_noLim)

        dQ_new_all_noLim = dQ_new_noLim + dQ_opt_new_noLim # dQ clen z dX + dQ clen z optimalizace

        # REX.Trace("dQ_new_noLim = " + str(dQ_new_noLim))
        # REX.Trace("dQ_opt_new_noLim = " + str(dQ_opt_new_noLim))

        # limitace rychlosti - dle max. povolene rychlosti kloubu => factor
        dQmax = numpy.amax(numpy.absolute(dQ_new_all_noLim))
        if  dQmax > maxJointVel:
            factor = maxJointVel/dQmax
        else:
            factor = 1
        
        dQ_new = factor*dQ_new_all_noLim

        # kontrola polohove limity aktuatoru: checkJointLimit
        factor_posLim_final = 1
        if checkJointLimit:
            # brzdeni pred limitem ve vzd. deltaq
            deltaq = 5/180*numpy.pi # pasmo brzdeni pred limitem
            factor_posLimit_min = 0.1;  # rozjezd ven z limitu

            factor_posLimit = numpy.zeros([numOfJoints])
            for i in range(numOfJoints):
                if Q[i,0] <= jointLimit[i,0]:
                    if dQ_new[i] > 0:
                        factor_posLimit[i] = factor_posLimit_min
                    else:
                        factor_posLimit[i] = 0
                elif Q[i,0] >= jointLimit[i,1]:
                    if dQ_new[i] < 0:
                        factor_posLimit[i] = factor_posLimit_min
                    else:
                        factor_posLimit[i] = 0
                elif numpy.logical_and((Q[i,0] > jointLimit[i,0]), (Q[i,0] < jointLimit[i,0] + deltaq)):
                    factor_posLimit[i] = numpy.sqrt((1 - (factor_posLimit_min*factor_posLimit_min - 1) / deltaq * (Q[i,0] - jointLimit[i,0] - deltaq)))
                elif numpy.logical_and((Q[i,0] < jointLimit[i,1]), (Q[i,0] > jointLimit[i,1] - deltaq)):
                    factor_posLimit[i] = numpy.sqrt((1 + (factor_posLimit_min*factor_posLimit_min - 1) / deltaq * (Q[i,0] - jointLimit[i,1] + deltaq)))
                else:
                    factor_posLimit[i] = 1
            # REX.Trace("factor_posLimit = " + str(factor_posLimit))

            limitingJoint = numpy.argmin(factor_posLimit)
            factor_posLim_final = factor_posLimit[limitingJoint]

            # REX.Trace("limitingJoint = " + str(limitingJoint))
            # REX.Trace("factor_posLim_final = " + str(factor_posLim_final))
            
            if factor_posLim_final < 1:
                REX.y3.v = limitingJoint.item(0)+1
            else:
                REX.y3.v = 0

            dQ_new = factor_posLim_final*dQ_new

        # kontrola singularit: checkSingularity
        factor_singLimit = 1
        norm_dX = norm_dX + numpy.linalg.norm(dX_demand_ML) # zahrnuti MoveLinear na targetPointMCS do singularit
        if numpy.logical_and(checkSingularity, norm_dX > 0):
            SM = norm_dX/norm_dQ_new_noLim # pouze z generovaneho pohybu dQ z dX (bez prispevku optimalizace)
            
            # brzdeni pred singularitou ve vzd. SM = SM_min + delta_SM_min*SM_min
            delta_SM_min = 0.5*SM_min # pasmo brzdeni pred singularitou SM_min (pasmo brzdeni SM = <SM_min + delta_SM_min; SM_min>) (analogicky k polohovym limitum, ale linearne)
            factor_singLimit_min = 0.1
            
            if SM > SM_min + delta_SM_min:
                factor_singLimit = 1
            elif SM < SM_min:
                factor_singLimit = factor_singLimit_min
            else:
                factor_singLimit = ((-SM + SM_min + delta_SM_min)*factor_singLimit_min + SM - SM_min)/delta_SM_min
            # REX.Trace("factor_singLimit = " + str(factor_singLimit))

            dQ_new = factor_singLimit*dQ_new

            if singularityStop:
                # predikce
                Q_new_pred = integrate(Q,dQ,dQ_new,sampleTime)
                dQ_new_pred_noLim,dQ_opt_new_pred_noLim,X_new_pred,X_rotMatrix_pred,X_Quat_pred,posError_pred,dX_demand_ML_pred,Jeb = jointVelComp(dX,X_target,Q_new_pred,jogMode,optimize,ML_par,sampleTime,DoFlock,dQ_bodyShaping) # predikce pouze z generovaneho pohybu dQ z dX (bez prispevku optimalizace)
                norm_dQ_new_pred_noLim = numpy.linalg.norm(dQ_new_pred_noLim)
                SM_pred = norm_dX/norm_dQ_new_pred_noLim

                # REX.Trace("in singularityStop: SM = " + str(SM) + ", SM_pred = " + str(SM_pred))

                if numpy.logical_or(SM_pred > SM, SM > SM_min):   
                    if SM > SM_min:
                        singularityStop = False
                        # REX.Trace("singularityStop = False, SM = " +str(SM))
                else:
                    dQ_new = numpy.zeros([numOfJoints,1])
            else:
                if SM < SM_min:
                    # REX.Trace("--> singularityStop = true: SM = " + str(SM))
                    singularityStop = True 
                    dQ_new = numpy.zeros([numOfJoints,1])
                else:
                    singularityStop  = False
                    # REX.Trace("--> singularityStop = False: SM_min = " + str(SM_min))

        # aktualizace dat a prepocet na stupne 
        dQ = dQ_new
        dQ_deg = dQ*180/numpy.pi
        dX_red = factor*factor_posLim_final*factor_singLimit*(dX+dX_demand_ML) # posError - pozadovana koordinovana rychlost pochazejici z chyboveho clenu rizeni na polohu (napr. v modu MoveTargetPointMCS)

        REX.y0.v = velocityFactor*dQ_deg
        REX.y1.v = singularityStop
        REX.y2.v = factor*factor_posLim_final*factor_singLimit # bez velocityFactor
        REX.y4.v = X
        REX.y5.v = X_rotMatrix
        REX.y6.v = velocityFactor*dX_red # skutecna rychlost koncoveho efektoru s omezenimi
        REX.y7.v = X_Quat 
        REX.y8.v = numpy.r_[X[0:3:1,0:1:1],X_Quat]
        REX.y9.v = numpy.r_[posError,numpy.array([[numpy.linalg.norm(posError[0:3:1,0])],[numpy.linalg.norm(posError[3:6:1,0])]])]

    return

# the exit procedure is executed once when the task is correctly terminated
# (system shutdown, downloading new control algorithm, etc.)
def exit():
    REX.Trace("PYTHON EXIT")
    return



# *********************************
# ********** FUNCTIONS **********
# *********************************

# integrace - lichobeznik
def integrate(Q,dQ,dQ_new,sampleTime):
    Q_new = Q + (dQ_new + dQ)/2*sampleTime
    return Q_new

# DGM - primy geometricky model (bez kompenzaci)
def DGM(Q,T0b,TeN):
    
    # homegenni transformace 
    homMatrices = numpy.zeros([numOfJoints+2,4,4]) #T00, T10, T20, T30, ...,TN0, Teb
    homMatrices[0,:,:] = numpy.eye(4)
    for i in range(numOfJoints):
        if jointType[i] == 1:
            DHpar[i,0] = Q[i,0]
        else:
            DHpar[i,1] = Q[i,0]

        homMatrices[i+1,:,:] = numpy.matmul(homMatrices[i,:,:],DH(DHpar[i,:]))

    homMatrices[numOfJoints+1,:,:] = numpy.matmul(T0b,numpy.matmul(homMatrices[numOfJoints,:,:],TeN)) # = Teb (kompenzace polohy zaklady a konc. efektoru)
    return homMatrices

# kinematicky Jakobian J_e_b
def jacobian(homMatrices,T0b,TeN):
    # vypocet J_N_0
    J_N_0 = numpy.zeros([6,numOfJoints])
    for j in range(numOfJoints):
        z__j_1 = homMatrices[j,0:3:1,2]
        r__j_1__N = homMatrices[numOfJoints,0:3:1,3] - homMatrices[j,0:3:1,3]

        if jointType[j] == 1:
            jP_j = z__j_1
            jO_j = numpy.zeros([3,1]) 
        else:
            jP_j = numpy.cross(z__j_1,r__j_1__N)    
            jO_j = z__j_1
        J_N_0[:,j] = numpy.r_[jP_j,jO_j]

    
    # vypocet Jcomp (kompenzace)
    RR1 = numpy.matmul(-T0b[0:3:1,0:3:1],homMatrices[numOfJoints,0:3:1,0:3:1])
    RR2 = numpy.matmul(scew(TeN[0:3:1,3]),homMatrices[numOfJoints,0:3:1,0:3:1].transpose())
    RR3 = numpy.matmul(RR1,RR2)

    # REX.Trace("scew(TeN[0:3:1,3]) = " + str(scew(TeN[0:3:1,3])))    

    J_comp = numpy.r_[numpy.c_[T0b[0:3:1,0:3:1],RR3],numpy.c_[numpy.zeros([3,3]),T0b[0:3:1,0:3:1]]]

    return numpy.matmul(J_comp,J_N_0) # Jeb

# homogenni transformace
def DH(DH_par):
    return numpy.array([[numpy.cos(DH_par[1]), -numpy.sin(DH_par[1])*numpy.cos(DH_par[3]), numpy.sin(DH_par[1])*numpy.sin(DH_par[3]),numpy.cos(DH_par[1])*DH_par[2]],[numpy.sin(DH_par[1]), numpy.cos(DH_par[1])*numpy.cos(DH_par[3]), -numpy.cos(DH_par[1])*numpy.sin(DH_par[3]),numpy.sin(DH_par[1])*DH_par[2]],[0, numpy.sin(DH_par[3]),numpy.cos(DH_par[3]),DH_par[0]],[0, 0, 0, 1]])

# ZYX Euler angles to rotMatrix
def ZYXEA2rotMatrix(EA):
    return numpy.array([[numpy.cos(EA[0]) * numpy.cos(EA[1]), -numpy.sin(EA[0]) * numpy.cos(EA[2]) + numpy.cos(EA[0]) * numpy.sin(EA[1]) * numpy.sin(EA[2]), numpy.sin(EA[0]) * numpy.sin(EA[2]) + numpy.cos(EA[0]) * numpy.sin(EA[1]) * numpy.cos(EA[2])],[ numpy.sin(EA[0]) * numpy.cos(EA[1]), numpy.cos(EA[0]) * numpy.cos(EA[2]) + numpy.sin(EA[0]) * numpy.sin(EA[1]) * numpy.sin(EA[2]), -numpy.cos(EA[0]) * numpy.sin(EA[2]) + numpy.sin(EA[0]) * numpy.sin(EA[1]) * numpy.cos(EA[2])],[ -numpy.sin(EA[1]), numpy.cos(EA[1]) * numpy.sin(EA[2]), numpy.cos(EA[1]) * numpy.cos(EA[2])]])

# rotMatrix to quaternions
def rotMat2Quat(R):
    # https://www.euclideanspace.com/maths/geometry/rotations/conversions/matrixToQuaternion/index.htm
    
    tr = R[0,0] + R[1,1] + R[2,2]
    if tr > 0: 
        S = numpy.sqrt(tr+1.0) * 2; # % S=4*qw 
        qw = 0.25 * S
        qx = (R[2,1] - R[1,2]) / S
        qy = (R[0,2] - R[2,0]) / S 
        qz = (R[1,0] - R[0,1]) / S 
    elif ((R[0,0] > R[1,1])&(R[0,0] > R[2,2])):
        S = numpy.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2 # S=4*qx 
        qw = (R[2,1] - R[1,2]) / S
        qx = 0.25 * S
        qy = (R[0,1] + R[1,0]) / S 
        qz = (R[0,2] + R[2,0]) / S
    elif (R[1,1] > R[2,2]):
        S = numpy.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2 # S=4*qy
        qw = (R[0,2] - R[2,0]) / S
        qx = (R[0,1] + R[1,0]) / S 
        qy = 0.25 * S
        qz = (R[1,2] + R[2,1]) / S 
    else:
        S = numpy.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2 # S=4*qz
        qw = (R[1,0] - R[0,1]) / S
        qx = (R[0,2] + R[2,0]) / S
        qy = (R[1,2] + R[2,1]) / S
        qz = 0.25 * S
    
    Quat = numpy.array([[qw],[qx],[qy],[qz]])

    return Quat

# nasobeni kvaternionu
def quatMult(Q1,Q2):
    Q1Q2 = numpy.zeros([4,1])

    # Q1Q2 = Q1 x Q2 (kvaternionovy soucin - ekvivalentni s nasobenim rotacnich matic)
    Q1Q2[0,0] = Q2[0,0]*Q1[0,0] - Q2[1,0]*Q1[1,0] - Q2[2,0]*Q1[2,0] - Q2[3,0]*Q1[3,0]
    Q1Q2[1,0] = Q2[0,0]*Q1[1,0] + Q2[1,0]*Q1[0,0] - Q2[2,0]*Q1[3,0] + Q2[3,0]*Q1[2,0]
    Q1Q2[2,0] = Q2[0,0]*Q1[2,0] + Q2[1,0]*Q1[3,0] + Q2[2,0]*Q1[0,0] - Q2[3,0]*Q1[1,0]
    Q1Q2[3,0] = Q2[0,0]*Q1[3,0] - Q2[1,0]*Q1[2,0] + Q2[2,0]*Q1[1,0] + Q2[3,0]*Q1[0,0]
    
    return Q1Q2

# inverze kvaternionu
def quatInv(Q):
    Qinv = numpy.zeros([4,1])
    Qinv[0,0] = Q[0,0]
    Qinv[1:4:1,0]  = -Q[1:4:1,0]

    return Qinv

# scew symmetric matrix
def scew(vector):
    return numpy.array([[0, -vector[2], vector[1]], [vector[2], 0, -vector[0]], [-vector[1], vector[0], 0]])

# 2-kanalovy rate limiter
def rlim(input1,input2,timeConst1,timeConst2,sampleTime):
    global output1_last, output2_last
    t1_r = timeConst1[0] # rising
    t1_f = timeConst1[1] # falling

    t2_r = timeConst2[0] # rising
    t2_f = timeConst2[1] # falling

    # kanal 1
    if ((t1_r > 0) and (input1 - output1_last)/sampleTime > 1/t1_r):
        output1 = output1_last + 1/t1_r*sampleTime
    elif ((t1_f > 0) and (input1 - output1_last)/sampleTime < -1/t1_f):
        output1 = output1_last - 1/t1_f*sampleTime
    else:
        output1 = input1
    
    output1_last = output1

    # kanal 2
    if ((t2_r > 0) and (input2 - output2_last)/sampleTime > 1/t2_r):
        output2 = output2_last + 1/t2_r*sampleTime
    elif ((t2_f > 0) and (input2 - output2_last)/sampleTime < -1/t2_f):
        output2 = output2_last - 1/t2_f*sampleTime
    else:
        output2 = input2
    
    output2_last = output2

    return output1, output2
    


def jointVelComp(dX_full,X_target,Q,jogMode,optimize,ML_par,sampleTime,DoFlock,dQ_bodyShaping):
    global posErrorDist_trans_max, posErrorAngle_orient_max, posErrorAxis_trans_base_max, posErrorAxis_orient_base_max, posErrorAxis_trans_base_prev, posErrorAxis_orient_base_prev, k_trans, k_orient, ML_run, ML_TargetPoint_posErrorTrans_threshold,ML_TargetPoint_posErrorOrient_threshold

    X = numpy.zeros([6])
    ZYXEAangles = numpy.zeros([3])

    homMatrices = DGM(Q,T0b,TeN) #T00, T10, T20, T30, ...,TN0, Teb

    if jogMode == 0: # JOG world    
        Jeb = jacobian(homMatrices,T0b,TeN)
        P = numpy.eye(6)
        invJeb = numpy.linalg.pinv(Jeb)
        dX = numpy.matmul(P,numpy.matmul(numpy.diag(numpy.reshape(DoFlock,6)),dX_full))
    
    elif jogMode == 1: # JOG tool
        Jeb = jacobian(homMatrices,T0b,TeN)
        Teb = homMatrices[numOfJoints+1,:,:]
        P = numpy.r_[numpy.c_[Teb[0:3:1,0:3:1],numpy.zeros([3,3])],numpy.c_[numpy.zeros([3,3]),Teb[0:3:1,0:3:1]]]
        invJeb = numpy.linalg.pinv(Jeb)
        dX = numpy.matmul(P,numpy.matmul(numpy.diag(numpy.reshape(DoFlock,6)),dX_full))

    elif jogMode == 2: # MOUSE tool (ovladani mysi pripevnene na koncovy efektor)
        Jeb = jacobian(homMatrices,T0b,TeN)
        TNb = numpy.matmul(T0b,homMatrices[numOfJoints,:,:]) #TNb = T0b*TN0
        Teb = numpy.matmul(TNb,TeN)

        invJeb = numpy.linalg.pinv(Jeb)

        Rmb = numpy.matmul(TNb[0:3:1,0:3:1],TmN[0:3:1,0:3:1])
        
        if MouseDoFlockMode:
            # blokovani DoF v s.s. Fe
            P = numpy.r_[numpy.c_[Teb[0:3:1,0:3:1],numpy.zeros([3,3])],numpy.c_[numpy.zeros([3,3]),Teb[0:3:1,0:3:1]]]
            D_hat = numpy.matmul(P,numpy.matmul(numpy.diag(numpy.reshape(DoFlock,6)),P.transpose()))

            OMEGAeb = numpy.matmul(Rmb,dX_full[3:6:1])
            OMEGAeb = numpy.matmul(D_hat[3:6:1,3:6:1],OMEGAeb)
            
            dOeb = numpy.matmul(Rmb,dX_full[0:3:1]) + numpy.cross(OMEGAeb.reshape(3),numpy.matmul(TNb[0:3:1,0:3:1],TeN[0:3:1,3] - TmN[0:3:1,3])).reshape(3,1)
            dOeb = numpy.matmul(D_hat[0:3:1,0:3:1],dOeb)

            dX = numpy.r_[dOeb,OMEGAeb]
        else:
            # blokovani DoF v s.s. Fb
            OMEGAeb = numpy.matmul(Rmb,dX_full[3:6:1])
            OMEGAeb = numpy.matmul(numpy.diag(numpy.reshape(DoFlock[3:6:1,0],3)),OMEGAeb)
            
            dOeb = numpy.matmul(Rmb,dX_full[0:3:1]) + numpy.cross(OMEGAeb.reshape(3),numpy.matmul(TNb[0:3:1,0:3:1],TeN[0:3:1,3] - TmN[0:3:1,3])).reshape(3,1)
            dOeb = numpy.matmul(numpy.diag(numpy.reshape(DoFlock[0:3:1,0],3)),dOeb)

            dX = numpy.r_[dOeb,OMEGAeb]
    else:
        REX.TraceError('Unknown jogMode')

    # Vypocet kvaternionu
    X_Quat = rotMat2Quat(homMatrices[numOfJoints+1,0:3:1,0:3:1])

    if numpy.isnan(X_target).any():
        posError = numpy.zeros([6,1])
        dX_demand_ML = numpy.zeros([6,1])
    else: # pokud je aktivovan MoveTargetPointMCS
        # parametry
        maxTransVel = ML_par[0]/1000 # [m/s]
        maxTransAccel = ML_par[1]/1000 # [m/s2]
        maxOrientVel = ML_par[2]/180*numpy.pi # [rad/s]
        maxOrientAccel = ML_par[3]/180*numpy.pi # [rad/s2]
        posRegTransGain = ML_par[4] 
        posRegOrientGain = ML_par[5]

        Xd = X_target # [XYZ[m];Quat]

        # translace
        posErrorDist_trans = numpy.linalg.norm(Xd[0:3:1,0:1:1] - homMatrices[numOfJoints+1,0:3:1,3:4:1]) # [m]
        if numpy.abs(posErrorDist_trans) < 1e-6:
            posErrorDist_trans = 0
            posErrorAxis_trans_base = numpy.zeros([3,1])
        else:
            posErrorAxis_trans_base = (Xd[0:3:1,0:1:1] - homMatrices[numOfJoints+1,0:3:1,3:4:1])/posErrorDist_trans
        
        # orientace - uhel a vektor: 
        dQuat = quatMult(quatInv(X_Quat),Xd[3:7:1,0:1:1])
        if abs(dQuat[0,0]) > 1: # osetreni numericke chyby, kdy dQuat[0,0] muze byt 1.000000...0001
            dQuat[0,0] = 1
        posErrorAngle_orient = 2*numpy.arccos(dQuat[0,0]) # [rad]
        if numpy.abs(posErrorAngle_orient) < 1e-6:
            posErrorAngle_orient = 0
            posErrorAxis_orient_base = numpy.zeros([3,1])
        else:
            posErrorAxis_orient = dQuat[1:4:1]/numpy.sin(posErrorAngle_orient/2) # vyjadren v s.s X_Quat (tedy vuci aktualni orientaci), ale mi ho chceme v BASE
            posErrorAxis_orient_base = numpy.matmul(homMatrices[numOfJoints+1,0:3:1,0:3:1],posErrorAxis_orient) # vyjadren v s.s BASE
        
        if posErrorAngle_orient > numpy.pi: # otoceni po kratsi vzdalenosti;
            posErrorAngle_orient = posErrorAngle_orient - 2*numpy.pi
        elif posErrorAngle_orient < -numpy.pi:
            posErrorAngle_orient = posErrorAngle_orient + 2*numpy.pi

        posError_trans = posErrorDist_trans*posErrorAxis_trans_base # posError_trans odpovida primo velikosti rychlosti v translaci (nebot dX = 0)
        posError_orient = posErrorAngle_orient*posErrorAxis_orient_base # posError_orient odpovida primo velikosti rychlosti v translaci (nebot dX = 0)
        posError = numpy.r_[posError_trans,posError_orient].reshape([6,1])

        if not(posRegTransGain < 0 and posRegOrientGain  < 0):
            # reseni prostrednictvim  uzavreni ZV pres polohový P-regulator (s omezenimi na max. rychlost a zrychleni - saturace + rateLimiter v otevrene smycce): 
            # VYHODY:
            #   =>  lze menit za behu cilovy bod (X_target) => "linear tracking"
            #   => jednoducha implementace
            # NEVYHODY:
            #   => asymptoticky dobeh! (trva dlouho)
            #   => nesynchronizuje translaci a orientaci (kazda muze dobehnout jinak)
            #   => muze snadno zkolabovat pri spatnem nastavení omezeni na vmax a amax (napr. nedojede do cile)
            if MoveTargetPointMCS_rising:
                ML_run = True

            dX_demand_abs_trans = posRegTransGain*posErrorDist_trans # zesileni v translaci - Preg
            dX_demand_abs_orient = posRegOrientGain*posErrorAngle_orient # zesileni v orientaci - Preg
            
            if dX_demand_abs_trans > maxTransVel: # limitace rychlosti v translaci
                dX_demand_abs_trans = maxTransVel

            dX_demand_abs_orient_abs = numpy.abs(dX_demand_abs_orient)
            dX_demand_abs_orient_sign = numpy.sign(dX_demand_abs_orient)
            if  dX_demand_abs_orient_abs > maxOrientVel: # limitace rychlosti v orientaci
                dX_demand_abs_orient_abs = maxOrientVel
            
            # rate limiter - protoze v orientaci se muze skove menit dX_demand_abs_orient z+ na -  (a odpovidajici zpusobem posErrorAxis_orient_base na opacny vektor) - je nutno delat rlim v orientaci v abs() sign() priat az po rlim
            dX_demand_abs_trans,dX_demand_abs_orient_abs = rlim(dX_demand_abs_trans,dX_demand_abs_orient_abs,numpy.array([1/maxTransAccel,1/maxTransAccel]),numpy.array([1/maxOrientAccel,0]),sampleTime)
            dX_demand_abs_orient = dX_demand_abs_orient_sign*dX_demand_abs_orient_abs

            if (posErrorDist_trans < ML_TargetPoint_posErrorTrans_threshold) and (numpy.abs(posErrorAngle_orient) < ML_TargetPoint_posErrorOrient_threshold):
                ML_run = False
                REX.Trace("posErrorDist_trans = " + str(posErrorDist_trans))
                REX.Trace("posErrorAngle_orient = " + str(posErrorAngle_orient))

            REX.y10.v = not(ML_run)

            dX_demand_ML = numpy.r_[dX_demand_abs_trans*posErrorAxis_trans_base,dX_demand_abs_orient*posErrorAxis_orient_base].reshape([6,1]) # vystup P-reg pro MoveLinear (MoveTargetPointMCS)
        else:
            # reseni prostrednictvim  uzavreni ZV pres polohovou PVA funkci (vypocet pozadovane rychlosti v aktualni ujete vzdalenosti): 
            # VYHODY:
            #   => klasicky lichobeznikovy/trojuhelnikovy profil rychlosti
            #   => vzdy bude fungovat pro libovolne nastaveni vmax, amax
            #   => synchronizovany dobehy pro translaci a rotaci 
            # NEVYHODY:
            #   => z principu neumi dojet presne do ciloveho bodu diky periode vzorkovani (nedojeti x prestrel)
            #   => vyreseno zapnutim P-regulatoru (jako vyse) na konci v okamziku "nedobehu" => v okamziku, kdy by se menil smer pohybu na v podstate zpet (tzn. prestre), krok se jiz neaplikuje a zapne se polohovy P-reg

            posRegTransGain = -posRegTransGain
            posRegOrientGain = -posRegOrientGain
            # REX.Trace("MoveTargetPointMCS_rising = " + str(MoveTargetPointMCS_rising))
            # REX.Trace("posErrorDist_trans = " + str(posErrorDist_trans))
            if MoveTargetPointMCS_rising:
                posErrorDist_trans_max = posErrorDist_trans
                posErrorAxis_trans_base_max = posErrorAxis_trans_base
                posErrorAngle_orient_max = posErrorAngle_orient # posErrorAngle_orient muze byt i zaporna (rotace okolo osy)
                posErrorAxis_orient_base_max = posErrorAxis_orient_base # i zde se muze menit vektor na vektor opacny, coz koresponduje se zmenou znaminka posErrorAngle_orient 
                posErrorAxis_trans_base_prev = numpy.nan
                posErrorAxis_orient_base_prev = numpy.nan
                ML_run = True

                # REX.Trace("posErrorDist_trans_max = " + str(posErrorDist_trans_max))
                # REX.Trace("posErrorAngle_orient_max = " + str(posErrorAngle_orient_max))

                T_trans, vmaxamax_red_trans = pva(posErrorDist_trans_max, maxTransVel, maxTransAccel, sampleTime) # vypocet casovych okamziku prepnuti zrychleni
                T_end_trans = T_trans[2] # finalni cas potrebny pro translaci
                # REX.Trace("T_end_trans = " + str(T_end_trans)) 

                T_orient, vmaxamax_red_orient = pva(numpy.abs(posErrorAngle_orient_max), maxOrientVel, maxOrientAccel, sampleTime) # vypocet casovych okamziku prepnuti zrychleni
                T_end_orient = T_orient[2] #  finalni cas potrebny pro rotaci
                # REX.Trace("T_end_orient = " + str(T_end_orient)) 

                # dodrzeni omezeni na v_max,a_max - rozhoduje pohyb (trans-rot) s delsim casem - druhy se preskaluje konst. (k_trans-k_orient)
                if T_end_trans > T_end_orient:
                    k_orient = T_end_orient/T_end_trans
                    k_trans = 1
                    T_end = T_end_trans
                else:
                    k_orient = 1
                    k_trans = T_end_trans/T_end_orient
                    T_end = T_end_orient
                REX.Trace("k_trans = " + str(k_trans)) 
                REX.Trace("k_orient = " + str(k_orient)) 

            # algoritmus vypoctu pozadovane rychlosti JOGu
            s_trans = numpy.abs(posErrorDist_trans_max - posErrorDist_trans)
            v_trans, a_trans = pva_calculate_next_step(s_trans,posErrorDist_trans_max,k_trans * maxTransVel,k_trans**2 *maxTransAccel,sampleTime)
            # REX.Trace("v_trans = " + str(v_trans))

            # osetreni moznosti zmeny znamenka chyb v orientaci => posErrorAngle_orient,posErrorAxis_orient_base <=> -posErrorAngle_orient,-posErrorAxis_orient_base
            if posErrorAngle_orient_max*posErrorAngle_orient < 0: # zmenilo se znamenko posErrorAngle_orient, tedy zmenil i smer posErrorAxis_orient_base na opacny
                posErrorAngle_orient = -posErrorAngle_orient
                posErrorAxis_orient_base = -posErrorAxis_orient_base

            s_orient = posErrorAngle_orient_max - posErrorAngle_orient
            v_orient_abs, a_orient_abs = pva_calculate_next_step(numpy.abs(s_orient),numpy.abs(posErrorAngle_orient_max),k_orient * maxOrientVel,k_orient**2 * maxOrientAccel,sampleTime)
            v_orient = numpy.sign(posErrorAngle_orient)*v_orient_abs
            # REX.Trace("v_orient_abs = " + str(v_orient_abs)) 

            # REX.Trace("posErrorDist_trans = " + str(posErrorDist_trans))
            # REX.Trace("posErrorAngle_orient = " + str(posErrorAngle_orient))

            # zastavovaci podminka pro translaci
            if numpy.isnan(posErrorAxis_trans_base_prev).any():
                posErrorAxis_trans_base_prev = posErrorAxis_trans_base

            dotProd_posErrorAxis_trans_base = numpy.dot(posErrorAxis_trans_base_prev[0:3:1,0],posErrorAxis_trans_base[0:3:1,0])
            # REX.Trace("dotProd_posErrorAxis_trans_base = " + str(dotProd_posErrorAxis_trans_base))

            if (dotProd_posErrorAxis_trans_base > numpy.cos(45/180*numpy.pi)) and (posErrorDist_trans > 2*ML_TargetPoint_posErrorTrans_threshold) and (k_trans > 0.05): # vektory sviraji uhel mensi nez 45deg (v podstate jsem diky vzorkovani prestrelil koncovy bod) a zaroven abs. chyba je vetsi 2 nasobek ML_TargetPoint_posErrorTrans_threshold
                posErrorAxis_trans_base_prev = posErrorAxis_trans_base
            else:
                v_trans = posRegTransGain * posErrorDist_trans
                REX.Trace("Trans: P-reg mode ON: posErrorDist_trans = " + str(posErrorDist_trans))

            # zastavovaci podminka pro orientaci
            if numpy.isnan(posErrorAxis_orient_base_prev).any():
                posErrorAxis_orient_base_prev = posErrorAxis_orient_base

            dotProd_posErrorAxis_orient_base = numpy.dot(posErrorAxis_orient_base_prev[0:3:1,0],posErrorAxis_orient_base[0:3:1,0])
            # REX.Trace("dotProd_posErrorAxis_orient_base = " + str(dotProd_posErrorAxis_orient_base))
            
            if ((dotProd_posErrorAxis_orient_base > numpy.cos(45/180*numpy.pi)) and (numpy.abs(posErrorAngle_orient) > 2*ML_TargetPoint_posErrorOrient_threshold)) and (k_orient > 0.05): # vektory sviraji uhel mensi nez 45deg (v podstate jsem diky vzorkovani prestrelil koncovy bod) a zaroven abs. chyba je vetsi 2 nasobek ML_TargetPoint_posErrorOrient_threshold            
                posErrorAxis_orient_base_prev = posErrorAxis_orient_base
            else:
                v_orient = posRegOrientGain * posErrorAngle_orient
                REX.Trace("Orient: P-reg mode ON: numpy.abs(posErrorAngle_orient) = " + str(numpy.abs(posErrorAngle_orient)))
            
            if (posErrorDist_trans < ML_TargetPoint_posErrorTrans_threshold) and (numpy.abs(posErrorAngle_orient) < ML_TargetPoint_posErrorOrient_threshold):
                ML_run = False
                REX.Trace("posErrorDist_trans = " + str(posErrorDist_trans))
                REX.Trace("posErrorAngle_orient = " + str(posErrorAngle_orient))

            if not(ML_run):
                v_trans = 0
                v_orient = 0

            REX.y10.v = not(ML_run)

            dX_demand_ML = numpy.r_[v_trans*posErrorAxis_trans_base,v_orient*posErrorAxis_orient_base].reshape([6,1])
            
    if optimize > 0: # joint limit optimization
        weights = numpy.ones([1,numOfJoints]) # change if necessary
        # weights[0,0] = 0.2
        # weights[0,2] = 0.2
        # weights[0,4] = 0.2
        # weights[0,6] = 0.2

        Qbar = numpy.zeros([numOfJoints,1])
        QmaxQmin = numpy.zeros([numOfJoints,1])

        QmaxQmin[:,0] = jointLimit[:,1]-jointLimit[:,0]
        Qbar[:,0] = jointLimit[:,0] + 0.5*QmaxQmin[:,0]

        w = -optimize*1/(2*numOfJoints)*numpy.matmul(weights,numpy.power(numpy.divide((Q-Qbar),QmaxQmin),2))
        dw_dQ = -optimize*1/numOfJoints*numpy.multiply(numpy.transpose(weights),numpy.divide(Q-Qbar,numpy.power(QmaxQmin,2)))

        # REX.Trace("w = "+str(w))
        # REX.Trace("dw_dQ = "+str(dw_dQ))

        dQ = numpy.matmul(invJeb,dX+dX_demand_ML)
        dQ_opt = numpy.matmul(numpy.eye(numOfJoints) - numpy.matmul(invJeb,Jeb),dw_dQ)
    else:
        dQ = numpy.matmul(invJeb,dX+dX_demand_ML)
        dQ_opt = numpy.matmul(numpy.eye(numOfJoints) - numpy.matmul(invJeb,Jeb),dQ_bodyShaping)
    
    # REX.Trace("dQ =" + str(dQ))
    
    # vypocet polohy efektoru
    if endEffPos_interp == 0: # [XYZ + ZYX Euler uhly], beta = [-pi/2;pi/2] 
        ZYXEAangles = numpy.zeros([3,1])
        ZYXEAangles[1,0] = numpy.arctan2(-homMatrices[numOfJoints+1,2,0],numpy.sqrt(numpy.power(homMatrices[numOfJoints+1,2,1],2)+numpy.power(homMatrices[numOfJoints+1,2,2],2)))
        ZYXEAangles[0,0] = numpy.arctan2(homMatrices[numOfJoints+1,1,0],homMatrices[numOfJoints+1,0,0])
        ZYXEAangles[2,0] = numpy.arctan2(homMatrices[numOfJoints+1,2,1],homMatrices[numOfJoints+1,2,2])

        X = numpy.r_[homMatrices[numOfJoints+1,0:3:1,3:4:1],ZYXEAangles]

    else: # rotation vector: rotVect = theta*dirVect, ||dirVect|| = 1, theta = uhel rotace okolo dirVect v radianech
        theta = 2*numpy.arccos(X_Quat[0])
        dirVect = X_Quat[1:4:1]/numpy.sin(theta/2)

        X = numpy.r_[homMatrices[numOfJoints+1,0:3:1,3:4:1],theta*dirVect]

    X_rotMatrix = homMatrices[numOfJoints+1,0:3:1,0:3:1]

    return dQ,dQ_opt,X,X_rotMatrix,X_Quat,posError,dX_demand_ML,Jeb # dQ ... rychlost generovana dX, dQ_opt ... rychlost generovana optimalizaci kriteria, X ... poloha konc. eff.

# Casove optimalni planovani trajektorie s omezenim rychlosti a zrychleni - funkce [T,A,V] = fce(S,smax,vmax,amax))
def s2tav(S, smax, vmax, amax):
    """
    Tato funkce je primym prekladem MATLAB funkce S2TAV. Vypocita cas (T),
    zrychleni (A) a rychlost (V) v danem bode trajektorie (S).

    Args:
        S (float): Ujeta vzdalenost na trajektorii.
        smax (float): Celkova delka trajektorie.
        vmax (float): Maximalni povolena rychlost.
        amax (float): Maximalni povolene zrychleni.

    Returns:
        tuple[float, float, float]: Vraci trojici (T, A, V), kde:
            T je cas,
            A je zrychleni,
            V je rychlost.
    """
    
    # Rozhodnuti, zda je profil rychlosti lichobeznikovy (trapezoidal) nebo
    # trojuhelnikovy (triangular). To zavisi na tom, zda trajektorie
    # dosahne maximalni rychlosti vmax.
    if (vmax / amax) < numpy.sqrt(smax / amax):
        # LICHOBEZNIKOVY PROFIL (dosahne se vmax)
        # Faze zrychleni, konstantni rychlosti a zpomaleni.
        S1 = 0.5 * vmax**2 / amax
        S2 = smax - 0.5 * vmax**2 / amax
        S3 = smax
        
        if S <= S1:
            # Faze zrychlovani
            T = numpy.sqrt(2 * amax * S) / amax
            V = amax * T
            A = amax
        elif S1 < S <= S2:
            # Faze konstantni rychlosti
            T = 0.5 * (vmax**2 + 2 * amax * S) / (amax * vmax)
            V = vmax
            A = 0
        elif S < S3:
            # Faze zpomalovani
            term_under_sqrt = 2 * vmax**2 * smax * amax - 2 * S * amax * vmax**2
            T = (vmax**2 + smax * amax - numpy.sqrt(numpy.abs(term_under_sqrt))) / (vmax * amax)
            V = -amax * T + amax * (vmax / amax + smax / vmax)
            A = -amax
        else:  # S >= S3 (konec trajektorie)
            S = S3
            V = 0
            A = 0
            # Vypocet celkoveho casu trajektorie
            term_under_sqrt = 2 * vmax**2 * smax * amax - 2 * S * amax * vmax**2
            T = (vmax**2 + smax * amax - numpy.sqrt(numpy.abs(term_under_sqrt))) / (vmax * amax)
    
    else:
        # TROJUHELNIKOVY PROFIL (nedosahne se vmax)
        # Faze zrychleni a nasledneho zpomaleni.
        S1 = 0.5 * smax
        S3 = smax
        
        if S <= S1:
            # Faze zrychlovani
            # print(S)  # Puvodni MATLAB kod zde tiskl hodnotu S
            T = numpy.sqrt(2 * amax * S) / amax
            V = amax * T
            A = amax
        elif S < S3:
            # Faze zpomalovani
            term_under_sqrt = 2 * smax * amax - 2 * amax * S
            T = -(-2 * amax * numpy.sqrt(smax / amax) + numpy.sqrt(numpy.abs(term_under_sqrt))) / amax
            V = -amax * T + 2 * amax * numpy.sqrt(smax / amax)
            A = -amax
        else:  # S >= S3 (konec trajektorie)
            S = S3
            V = 0
            A = 0
            # Vypocet celkoveho casu trajektorie
            term_under_sqrt = 2 * smax * amax - 2 * amax * S
            T = -(-2 * amax * numpy.sqrt(smax / amax) + numpy.sqrt(numpy.abs(term_under_sqrt))) / amax
            
    return T, A, V

# Generator casovych okamziku prepnuti zrychleni a upravenych limitu.
def pva(s, vmax, amax, sampleTime):
    """
    Tato funkce je prekladem MATLAB funkce PVA. Vypocitava casove
    okamziky (t1, t2, t3), kdy se meni zrychleni, a upravuje (snižuje)
    limity vmax a amax tak, aby tyto okamziky byly delitelne
    vzorkovacim casem (sampleTime).

    Args:
        s (float): Celkova draha (vzdalenost).
        vmax (float): Puvodni maximalni rychlost.
        amax (float): Puvodni maximalni zrychleni.
        sampleTime (float): Vzorkovaci perioda.

    Returns:
        tuple[numpy.ndarray, list[float]]: Vraci dvojici:
            - T: NumPy pole obsahujici [t1, t2, t3, s].
            - params: Seznam s upravenymi hodnotami [vmax, amax].
    """
    if s == 0:
        # Vytvoreni vystupnich promennych
        T = numpy.array([0, 0, 0, s])
        reduced_params = [vmax, amax]
    else:
        s = numpy.abs(s)

        # Rozhodnuti, zda je profil rychlosti lichobeznikovy nebo trojuhelnikovy
        if (vmax / amax) < numpy.sqrt(s / amax):
            # LICHOBEZNIKOVY PROFIL (dosahne se puvodni vmax)

            # Snizi vmax a amax tak, aby t1, t2, t3 byly delitelne sampleTime
            t2 = s / vmax
            # dt2 > 1, korekcni faktor pro zaokrouhleni nahoru na nasobek sampleTime
            dt2 = (numpy.ceil(t2 / sampleTime) * sampleTime) / t2
            vmax = vmax / dt2
            t2 = s / vmax

            t1 = vmax / amax
            # dt1 > 1, korekcni faktor
            dt1 = (numpy.ceil(t1 / sampleTime) * sampleTime) / t1
            amax = amax / dt1
            t1 = vmax / amax

            t3 = vmax / amax + s / vmax

        else:
            # TROJUHELNIKOVY PROFIL (nedosahne se puvodni vmax)

            # Snizi amax tak, aby t1, t2, t3 byly delitelne sampleTime
            t1 = numpy.sqrt(s / amax)
            # dt1 > 1, korekcni faktor
            dt1 = (numpy.ceil(t1 / sampleTime) * sampleTime) / t1
            amax = amax / dt1**2
            t1 = numpy.sqrt(s / amax)

            t2 = t1
            t3 = 2 * t1

        # Vytvoreni vystupnich promennych
        T = numpy.array([t1, t2, t3, s])
        reduced_params = [vmax, amax]

    return T, reduced_params

# Vypocita rychlost a zrychleni pro nasledujici casovy krok (PVA)
def pva_calculate_next_step(s, smax, vmax, amax, sampleTime):
    """
    Args:
        s (float): Aktualni pozice (ujeta draha).
        smax (float): Celkova draha trajektorie.
        vmax (float): Maximalni rychlost.
        amax (float): Maximalni zrychleni.
        sampleTime (float): Vzorkovaci perioda.
    Returns:
        tuple[float, float]: Dvojice (v, a), kde 'v' je vypocitana rychlost a 'a' je zrychleni pro dany krok.
"""
    if s == 0:
        # Specialni pripad: prvni krok ze startovni pozice
        v = amax * sampleTime
        a = amax
    elif s <= smax:
        # Behem pohybu po trajektorii
        # Z funkce s2tav potrebujeme jen zrychleni a rychlost.
        # Prvni navratovou hodnotu (cas) ignorujeme pomoci podtrzitka "_".
        _, a, v = s2tav(s, smax, vmax, amax)

        # Ochrana proti prestreleni cile:
        # Pokud by nasledujici krok s vypocitanou rychlosti v prekrocil
        # cilovou pozici smax, rychlost se snizi tak, aby pohyb
        # skoncil presne na smax.
        if v * sampleTime + s > smax:
            v = (smax - s) / sampleTime
    else:
        # Konec pohybu: pozice je jiz za cilem
        v = 0
        a = 0

    return v, a

# ****************************************************
# Pro spusteni jako SCRIPT v Pythonu
# ****************************************************
# Tato fukce se vola, pokud se skript spusti z prikazove radky nebo z VS Code (inicializace vstupu a parametru + volani funkci init() a main())
if __name__ == "__main__":
    try:
        # Q [deg]
        # REX.u0.v = numpy.array([[-305.31],[-23.1654],[-48.6057],[84.5693],[55.2363],[52.8779],[25.6363]])
        REX.u0.v = numpy.array([[-125],[-44],[-100],[48],[50],[64],[17]])

        # dQ [deg/s]
        REX.u1.v = numpy.array([[0],[0],[0],[0],[0],[0],[0]])

        # dX dXYZ [mm/s], omega [deg/s]
        REX.u2.v = 0*numpy.array([[5],[6],[7],[2],[2],[2]])

        # jogMode
        REX.u3.v = 2

        # baseEndEffComp [m, rad] ZYX EA angles
        REX.u4.v = numpy.array([[0,0,0,0,0,0],[0,0,0,0,0,0]])

        # RUN_ONLY_DGMcomp
        REX.u5.v = False
        
        # mouseEndEffComp
        REX.u6.v = numpy.array([[0,0,0,0,0,0],[0,0,0,0,0,0]])

        # targetPointMCS [XYZ,ZYXEulerAngles] [m,rad]
        REX.u7.v = numpy.array([[-0.105132,0.330334,0.548682,-0.972396,0.391814,1.25224]])
        # REX.u7.v = numpy.array([[-167.4910/1000,230.4950/1000,550.8850/1000,-115.0018/180*numpy.pi,0.9333/180*numpy.pi,73.4738/180*numpy.pi]])

        # MoveTargetPointMCS
        REX.u8.v = True

        # velocityFactor
        REX.u9.v = 1

        # DoFlock
        REX.u10.v = numpy.array([[1],[0],[1],[0],[1],[1]])
        
        # MouseDoFLockMode
        REX.u11.v = True
        
        # Body shaping [deg/s]
        REX.u12.v = numpy.array([20,0,0,0,0,0,0]).reshape(7,1)
        
        # sampleTime
        REX.u14.v = 0.03


        # robotModel 
        REX.p0.v = "c:/Users/MartinSvejda/GIT_ROBOTS/aron-7.1/REX/01_elementar/IMI2_NDT_UJV_calib_2023_04_06_kalibrace_1"

        # optimize
        REX.p1.v = True

        # jointVelMax
        REX.p2.v = 10

        # SM_min
        REX.p3.v = 0.05

        # checkJointLimit
        REX.p4.v = False
        
        # checkSingularityLimit
        REX.p5.v = False

        # endEffPos_interpretation
        REX.p6.v = 1

        # MoveTargetPointMCS: maxVel_trans [mm/s]
        REX.p7.v = 40

        # MoveTargetPointMCS: maxAccel_trans [mm/s2]
        REX.p8.v = 100

        # MoveTargetPointMCS: maxVel_orient [deg/s]
        REX.p9.v = 20

        # MoveTargetPointMCS: maxAccel_orient [deg2/s]
        REX.p10.v = 100

        # MoveTargetPointMCS: Gain of the P-reg for translation
        REX.p11.v = 0

        # MoveTargetPointMCS: Gain of the P-reg for orientation
        REX.p12.v = 0
        
        # souradnice ciloveho bodu pro linearni pohyb (MoveTargetPoint): 0 = ACS, 1 = MCS 
        REX.p13.v = True

        # ML_TargetPoint_posErrorTrans_threshold: Maximalni polohova chyba v transalci pro zastaveni MoveLinear [mm]
        REX.p14.v = 1e-3

        # ML_TargetPoint_posErrorOrient_threshold: Maximalni polohova chyba v orientaci pro zastaveni MoveLinear [deg]
        REX.p15.v = 1e-3

        # Zavolej samostatne funkci init
        init()

        # Zavolej samostatne funkci main
        main()

    except Exception as e:
        # Vypis chybovy log do konzole
        REX.TraceWarning(traceback.format_exc())
    pass
# ****************************************************
# ****************************************************