import numpy
from PyRexExt import REX

# the init procedure is executed once when the REXLANG function block initializes
def init():
	# inicilaizace vystupu
	REX.y0.v = numpy.zeros([6,1]).tolist()
	return

# **********************************
# Aoto zarovnani vybrane osy xe0,ye0, ze0 (dle vstupu alignAxis_index) do osy xpcs0,ypcs0,zpcs0 ke ktere ma nejblize
# **********************************

# the main procedure is executed repeatedly (once in each sampling period)
def main():
	delta_alpha = 2 # [deg] rozjezd/brzdeni, v int <0+delta_alpha,alpha-delta_alpha> s konst rychlosti
	Reb = numpy.array(REX.u0.v) # orientace konc. eff v Fb
	EA_pcs_b = numpy.array(REX.u1.v)
	alignAxis_index = REX.u2.v # =0 zarovnani xeb, =1 zarovnani yeb, =2 zarovnani zeb
	rotVel = REX.p0.v # rychlost rotace

	if alignAxis_index == 0:
		axis = Reb[:,0]
	elif alignAxis_index == 1:
		axis = Reb[:,1]
	else:
		axis = Reb[:,2]

	# REX.Trace("EAz = " + str(EA_pcs_b.item(0)))
	# REX.Trace("EAy = " + str(EA_pcs_b.item(1)))
	# REX.Trace("EAx = " + str(EA_pcs_b.item(2)))
	# REX.Trace("axis to be aligned = " + str(axis))

	xpcs0 = numpy.array([numpy.cos(EA_pcs_b.item(0)) * numpy.cos(EA_pcs_b.item(1)), numpy.sin(EA_pcs_b.item(0)) * numpy.cos(EA_pcs_b.item(1)), -numpy.sin(EA_pcs_b.item(1))])
	ypcs0 = numpy.array([-numpy.sin(EA_pcs_b.item(0)) * numpy.cos(EA_pcs_b.item(2)) + numpy.cos(EA_pcs_b.item(0)) * numpy.sin(EA_pcs_b.item(1)) * numpy.sin(EA_pcs_b.item(2)), numpy.cos(EA_pcs_b.item(0)) * numpy.cos(EA_pcs_b.item(2)) + numpy.sin(EA_pcs_b.item(0)) * numpy.sin(EA_pcs_b.item(1)) * numpy.sin(EA_pcs_b.item(2)), numpy.cos(EA_pcs_b.item(1)) * numpy.sin(EA_pcs_b.item(2))])
	zpcs0 = numpy.array([numpy.sin(EA_pcs_b.item(0)) * numpy.sin(EA_pcs_b.item(2)) + numpy.cos(EA_pcs_b.item(0)) * numpy.sin(EA_pcs_b.item(1)) * numpy.cos(EA_pcs_b.item(2)), -numpy.cos(EA_pcs_b.item(0)) * numpy.sin(EA_pcs_b.item(2)) + numpy.sin(EA_pcs_b.item(0)) * numpy.sin(EA_pcs_b.item(1)) * numpy.cos(EA_pcs_b.item(2)), numpy.cos(EA_pcs_b.item(1)) * numpy.cos(EA_pcs_b.item(2))])

	# REX.Trace("xpcs0 = " + str(xpcs0))
	# REX.Trace("ypcs0 = " + str(ypcs0))
	# REX.Trace("zpcs0 = " + str(zpcs0))

	omega_x = numpy.cross(axis,xpcs0)
	omega_x_dir = numpy.sign(numpy.dot(axis,xpcs0))
	omega_x_norm = numpy.linalg.norm(omega_x)

	omega_y = numpy.cross(axis,ypcs0)
	omega_y_dir = numpy.sign(numpy.dot(axis,ypcs0))
	omega_y_norm = numpy.linalg.norm(omega_y)

	omega_z = numpy.cross(axis,zpcs0)
	omega_z_dir = numpy.sign(numpy.dot(axis,zpcs0))
	omega_z_norm = numpy.linalg.norm(omega_z)

	omega_norm_vect = numpy.array([omega_x_norm,omega_y_norm,omega_z_norm])
	index = numpy.argmin(omega_norm_vect)

	# REX.Trace("index " + str(index))

	omega_gain = 100
	if index == 0:
		omega = omega_x
		omega_dir = omega_x_dir
		omega_norm = omega_x_norm
	elif index == 1:
		omega = omega_y
		omega_dir = omega_y_dir
		omega_norm = omega_y_norm
	else:
		omega = omega_z
		omega_dir = omega_z_dir
		omega_norm = omega_z_norm
	
	omega_norm_gain = omega_gain*omega_norm
	if  omega_norm_gain > rotVel:
		omega = omega/omega_norm*rotVel*omega_dir
	else:
		omega = omega_gain*omega*omega_dir
			
	REX.y0.v = numpy.array([omega.item(0),omega.item(1),omega.item(2)]).tolist()

	return


# the exit procedure is executed once when the task is correctly terminated
# (system shutdown, downloading new control algorithm, etc.)
def exit():
	# PUT YOUR CODE HERE
	return
