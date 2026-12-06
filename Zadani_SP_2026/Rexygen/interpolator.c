//assigning inputs to variables, these variables are READ-ONLY
bool input(0) clock; //hodiny
double input(1) POS_1__3; //poloha
double input(2) POS_2__3;
double input(3) POS_3__3;
double input(4) POS_4__3;
double input(5) POS_5__3;
double input(6) POS_6__3;
//add inputs as needed

//assigning parameters to variables, these variables are READ-ONLY
double parameter(0) SampleTime_fast; 
double parameter(1) SampleTime_slow; 
//double parameter(1) secondparameter; //parameter p1
//add parameters as needed

//assigning variables to outputs, these variables are WRITE-ONLY
double output(0) POS_1_interp; //value to send to y0 output
double output(1) POS_2_interp;
double output(2) POS_3_interp;
double output(3) POS_4_interp;
double output(4) POS_5_interp;
double output(5) POS_6_interp;

//double POS_1_interp, POS_2_interp, POS_3_interp, POS_4_interp, POS_5_interp, POS_6_interp;

//add output signals as needed

double a_1, b_1, POS_1_T0, POS_1_T1, a_2, b_2, POS_2_T0, POS_2_T1, a_3, b_3, POS_3_T0, POS_3_T1, a_4, b_4, POS_4_T0, POS_4_T1, a_5, b_5, POS_5_T0, POS_5_T1, a_6, b_6, POS_6_T0, POS_6_T1, clock_prev, T; 
double POS_1__1, POS_2__1, POS_3__1, POS_4__1, POS_5__1, POS_6__1; 
double POS_1__2, POS_2__2, POS_3__2, POS_4__2, POS_5__2, POS_6__2; 


//the init procedure is executed once when the REXLANG function block initializes
long init(void)
{	
	// inicilaizace
	POS_1_T0 = 0;
	POS_1_T1 = 0;
	POS_2_T0 = 0;
	POS_2_T1 = 0;
	POS_3_T0 = 0;
	POS_3_T1 = 0;
	POS_4_T0 = 0;
	POS_4_T1 = 0;
	POS_5_T0 = 0;
	POS_5_T1 = 0;
	POS_6_T0 = 0;
	POS_6_T1 = 0;

	clock_prev = 0;
	T = 0;

	POS_1__1 = 0;
	POS_2__1 = 0;
	POS_3__1 = 0;
	POS_4__1 = 0;
	POS_5__1 = 0;
	POS_6__1 = 0;

	POS_1__2 = 0;
	POS_2__2 = 0;
	POS_3__2 = 0;
	POS_4__2 = 0;
	POS_5__2 = 0;
	POS_6__2 = 0;

	// inicializace parametru polynomu
	a_1 = 0;
	b_1 = 0;
	a_2 = 0;
	b_2 = 0;
	a_3 = 0;
	b_3 = 0;
	a_4 = 0;
	b_4 = 0;
	a_5 = 0;
	b_5 = 0;
	a_6 = 0;
	b_6 = 0;

	return 0;
}

//the main procedure is executed repeatedly (once in each sampling period)
long main(void)
{	
	if (T < SampleTime_slow) {
		T = T + SampleTime_fast;
	} else {
		POS_1_T1 = POS_1__1;
		POS_2_T1 = POS_2__1;
		POS_3_T1 = POS_3__1;
		POS_4_T1 = POS_4__1;
		POS_5_T1 = POS_5__1;
		POS_6_T1 = POS_6__1;

		// interpolacni parametry
		a_1 = (POS_1_T1-POS_1_T0)/SampleTime_slow;
		b_1 = POS_1_T1 - a_1*SampleTime_slow;
		a_2 = (POS_2_T1-POS_2_T0)/SampleTime_slow;
		b_2 = POS_2_T1 - a_2*SampleTime_slow;
		a_3 = (POS_3_T1-POS_3_T0)/SampleTime_slow;
		b_3 = POS_3_T1 - a_3*SampleTime_slow;
		a_4 = (POS_4_T1-POS_4_T0)/SampleTime_slow;
		b_4 = POS_4_T1 - a_4*SampleTime_slow;
		a_5 = (POS_5_T1-POS_5_T0)/SampleTime_slow;
		b_5 = POS_5_T1 - a_5*SampleTime_slow;
		a_6 = (POS_6_T1-POS_6_T0)/SampleTime_slow;
		b_6 = POS_6_T1 - a_6*SampleTime_slow;
		
		POS_1_T0 = POS_1_T1;
		POS_2_T0 = POS_2_T1;
		POS_3_T0 = POS_3_T1;
		POS_4_T0 = POS_4_T1;
		POS_5_T0 = POS_5_T1;
		POS_6_T0 = POS_6_T1;

		T = SampleTime_fast;

	}

	POS_1_interp = a_1*T + b_1;
	POS_2_interp = a_2*T + b_2;
	POS_3_interp = a_3*T + b_3;
	POS_4_interp = a_4*T + b_4;
	POS_5_interp = a_5*T + b_5;
	POS_6_interp = a_6*T + b_6;


	if (clock != clock_prev) {	
		POS_1__1 = POS_1__2;
		POS_2__1 = POS_2__2;
		POS_3__1 = POS_3__2;
		POS_4__1 = POS_4__2;
		POS_5__1 = POS_5__2;
		POS_6__1 = POS_6__2;	

		POS_1__2 = POS_1__3;
		POS_2__2 = POS_2__3;
		POS_3__2 = POS_3__3;
		POS_4__2 = POS_4__3;
		POS_5__2 = POS_5__3;
		POS_6__2 = POS_6__3;	

		clock_prev = clock;
	}

	return 0;
}

//the exit procedure is executed once when the task is correctly terminated
// (system shutdown, downloading new control algorithm, etc.)
long exit(void)
{
	/* PUT YOUR CODE HERE */
	return 0;
} 