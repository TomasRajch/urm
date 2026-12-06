# ****************************************************
# Pro spusteni jako SCRIPT v Pythonu
# ****************************************************
import sys
import traceback
from pathlib import Path
from PyRexExt import REX  # pylint: disable=import-error
import numpy
import json

class NumpyEncoder(json.JSONEncoder):
    """
    Extension for serializing numpy arrays to JSON. 
    Based on https://stackoverflow.com/a/47626762
    
    # Serialization
    a = numpy.array([[1, 2, 3], [4, 5, 6]])   
    json_dump = json.dumps({'a': a}, cls=NumpyEncoder)

    # Deserialization
    json_load = json.loads(json_dump)
    a_restored = numpy.asarray(json_load["a"])
    """ 
    def default(self, obj):
        if isinstance(obj, numpy.ndarray):
            return obj.tolist()
        if isinstance(obj, numpy.float32) or isinstance(obj, numpy.float64): 
            return float(obj)
        return json.JSONEncoder.default(self, obj)

# the init procedure is executed once when the REXLANG function block initializes
def init():
    global numOfJoints, CSteachConfigPath, CSteachSettings_loaded

    numOfJoints = REX.p0.v
    
    # soubor json pro ulozeni nauceneho s.s.
    CSteachConfigPath = Path(REX.RexDataPath,'CSteachCFG.json')
    load_CSsettings()
    
    return

# the main procedure is executed repeatedly (once in each sampling period)
def main():
    global numOfJoints, baseComp, CSteachConfigPath, CSteachSettings_loaded
    done = False

    if REX.u1.v:
        points = REX.u0.v
        baseComp_old = REX.u2.v # aktualni kompenzace zakladny, ve ktere ucime body
        O0b_old = baseComp_old[0,0:3:1].reshape(3,1)
        R0b_old = ZYXEA2rotMatrix(baseComp_old[0,3:6:1])
        T0b_old = numpy.r_[numpy.c_[R0b_old,O0b_old],numpy.array([[0,0,0,1]])]
        
        # v s.s. Fb
        P1b = points[0,3+numOfJoints:3+numOfJoints+3]
        P2b = points[1,3+numOfJoints:3+numOfJoints+3]
        P3b = points[2,3+numOfJoints:3+numOfJoints+3]

        REX.TraceInfo(f"P1b = {P1b}")
        REX.TraceInfo(f"P2b = {P2b}")
        REX.TraceInfo(f"P3b = {P3b}")

        # v s.s. F0 - pro identifikaci transformace T0b
        P10 = numpy.matmul(numpy.linalg.inv(T0b_old),numpy.r_[P1b,1])
        P10 = P10[0:3:1]
        P20 = numpy.matmul(numpy.linalg.inv(T0b_old),numpy.r_[P2b,1])
        P20 = P20[0:3:1]
        P30 = numpy.matmul(numpy.linalg.inv(T0b_old),numpy.r_[P3b,1])
        P30 = P30[0:3:1]

        REX.TraceInfo(f"P10 = {P10}")
        REX.TraceInfo(f"P20 = {P20}")
        REX.TraceInfo(f"P30 = {P30}")

        Oc0 = P10
        xc0 = P20-P10
        xc0 = xc0/numpy.linalg.norm(xc0)
        yc0 = (P30-Oc0) - numpy.dot((P30-Oc0),xc0)*xc0
        yc0 = yc0/numpy.linalg.norm(yc0)
        zc0 = numpy.cross(xc0,yc0)
        Rc0 = numpy.c_[xc0,yc0,zc0]

        # baseComp (T0b=?) Fb (normalne se rovma F0) musime posunout do Fc => T0b*Te0 = Teb == Tec => T0b = Tc0^-1
        Rc0_inv = Rc0.transpose()
        OcO_inv = -numpy.matmul(Rc0_inv,Oc0)

        ZYXEA_inv = rotMat2ZYXeulerAngles(Rc0_inv)

        baseComp = numpy.c_[OcO_inv.reshape(1,3),ZYXEA_inv.reshape(1,3)]
        
        if numpy.isnan(baseComp).any():
            REX.TraceInfo(f"CSteach: Estimation failed: baseComp set to zero")
            baseComp = numpy.zeros([1,6])
            done = False
        else:
            REX.TraceInfo(f"CSteach: Estimation done: baseComp = {baseComp}")
            done  = True
        
        save_CSsettings()

    REX.y0.v = baseComp

    REX.y1.v = done
    return


# the exit procedure is executed once when the task is correctly terminated
# (system shutdown, downloading new control algorithm, etc.)
def exit():
    # PUT YOUR CODE HERE
    return

# ******************
# FUCNTIONS
# ******************

def rotMat2ZYXeulerAngles(R):
    global alpha_prev
    epsilon = 1e-5
    if numpy.abs(R[2,0] + 1) < epsilon: # singularita
        beta = numpy.pi/2
        alpha = alpha_prev
        gamma = alpha_prev - numpy.arctan2(R[0,1],R[0,2])
    elif numpy.abs(R[2,0] - 1) < epsilon:
        beta = -numpy.pi/2
        alpha = alpha_prev
        gamma = numpy.arctan2(-R[0,1],-R[0,2])-alpha_prev
    else:
        sol = 1; # sol = -1 ... beta = [pi/2;3/2pi], sol = 1 ... beta = [-pi/2;pi/2] 
        beta = numpy.arctan2(-R[2,0],sol*numpy.sqrt(R[2,1]*R[2,1]+R[2,2]*R[2,2]))
        gamma = numpy.arctan2(sol*R[1,0],sol*R[0,0])
        alpha = numpy.arctan2(sol*R[2,1],sol*R[2,2])
    
    EA = numpy.array([gamma,beta,alpha])
    alpha_prev = alpha	
    
    return EA

# ZYX Euler angles to rotMatrix
def ZYXEA2rotMatrix(EA):
    return numpy.array([[numpy.cos(EA[0]) * numpy.cos(EA[1]), -numpy.sin(EA[0]) * numpy.cos(EA[2]) + numpy.cos(EA[0]) * numpy.sin(EA[1]) * numpy.sin(EA[2]), numpy.sin(EA[0]) * numpy.sin(EA[2]) + numpy.cos(EA[0]) * numpy.sin(EA[1]) * numpy.cos(EA[2])],[ numpy.sin(EA[0]) * numpy.cos(EA[1]), numpy.cos(EA[0]) * numpy.cos(EA[2]) + numpy.sin(EA[0]) * numpy.sin(EA[1]) * numpy.sin(EA[2]), -numpy.cos(EA[0]) * numpy.sin(EA[2]) + numpy.sin(EA[0]) * numpy.sin(EA[1]) * numpy.cos(EA[2])],[ -numpy.sin(EA[1]), numpy.cos(EA[1]) * numpy.sin(EA[2]), numpy.cos(EA[1]) * numpy.cos(EA[2])]])


# nacteni referencovani z JSON
def load_CSsettings():
    global baseComp, CSteachConfigPath, CSteachSettings_loaded

    try:
        with open(CSteachConfigPath, 'r') as f:
            ref = json.load(f)
            baseComp = numpy.asarray(ref["baseComp"])
            CSteachSettings_loaded = True
            REX.TraceInfo(f'CSteach: baseComp loaded from file {CSteachConfigPath}')
    except Exception as e:
        # print(traceback.format_exc())
        REX.TraceWarning(f'CSteach: Loading baseComp from {CSteachConfigPath} failed (baseComp is set to zero)')
        baseComp = numpy.zeros([1,6])
        save_CSsettings()
        CSteachSettings_loaded = False

# ulozeni referencovani do JSON
def save_CSsettings():
    global baseComp, CSteachConfigPath
    try:
        with open(CSteachConfigPath, 'w') as f:
            f.write(json.dumps({
                'baseComp': baseComp}, cls=NumpyEncoder)
            )
            REX.TraceInfo(f'CSteach: baseComp saved to file {CSteachConfigPath}')
    except Exception as e:
        print(e)
        REX.TraceWarning(f'CSteach: Writing baseComp to {CSteachConfigPath} failed')

# ****************************************************
# Pro spusteni jako SCRIPT v Pythonu
# ****************************************************
# Tato fukce se vola, pokud se skript spusti z prikazove radky nebo z VS Code (inicializace vstupu a parametru + volani funkci init() a main())
if __name__ == "__main__":
    try:
        # points - prvni tri body jsou pro identifikaci SS
        REX.u0.v = numpy.zeros([3,20]) #numpy.zeros([3,20]) #numpy.random.rand(3,20)

        #Run
        REX.u1.v = True

        # baseComp - aktualni
        REX.u2.v = numpy.array([[1,2,3,0,3.1459,0]])
        
        # numOfJoints
        REX.p0.v = 7

        # Zavolej samostatne funkci init
        init()

        # Zavolej samostatne funkci mainˇ
        main()

    except Exception as e:
        # Vypis chybovy log do konzole
        REX.TraceWarning(traceback.format_exc())
    pass
# ****************************************************
# ****************************************************
