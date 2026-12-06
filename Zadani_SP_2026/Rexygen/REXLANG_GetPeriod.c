//assigning inputs to variables, these variables are READ-ONLY
//double input(0) firstinput; //value from u0 input
//double input(1) secondinput; //value from u1 input
//add inputs as needed

//assigning parameters to variables, these variables are READ-ONLY
//double parameter(0) firstparameter; //parameter p0
//double parameter(1) secondparameter; //parameter p1
//add parameters as needed

//assigning variables to outputs, these variables are WRITE-ONLY
double output(0) samplePeriod; //value to send to y0 output
//double output(1) secondoutput; //value to send to y1 output
//add output signals as needed

//the init procedure is executed once when the REXLANG function block initializes
long init(void)
{
	/* PUT YOUR CODE HERE */
	return 0;
}

//the main procedure is executed repeatedly (once in each sampling period)
long main(void)
{
	/* PUT YOUR CODE HERE */
	//firstoutput = firstinput + secondinput;
	//secondoutput = firstparameter + secondparameter;
	samplePeriod = GetPeriod();
	return 0;
}

//the exit procedure is executed once when the task is correctly terminated
// (system shutdown, downloading new control algorithm, etc.)
long exit(void)
{
	/* PUT YOUR CODE HERE */
	return 0;
}
